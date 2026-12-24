// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import { Worker } from "worker_threads";
import type { WorkerRequest, WorkerResponse } from "./install-ros-worker";

/** Serializes installer operations and persists diagnostics before returning to the caller. */
export class RosInstallWorker {
  private readonly worker: Worker;
  private readonly startupTimer: NodeJS.Timeout;
  private ready = false;
  private failure: Error | undefined;
  private logs: Promise<void> = Promise.resolve();
  private lastActivity = "starting worker";
  private pending: {
    request: WorkerRequest;
    resolve: (response: WorkerResponse) => void;
    reject: (error: Error) => void;
    timer?: NodeJS.Timeout;
  } | undefined;

  constructor(workerPath: string, private readonly onLog: (text: string) => void | Promise<void>) {
    this.log(`Starting worker: ${workerPath}`);
    // Extension-host --inspect-brk flags would pause this worker before it can report readiness.
    this.worker = new Worker(workerPath, { execArgv: [] });
    this.startupTimer = setTimeout(() => {
      this.fail(new Error(`Pixi worker readiness timed out after 15000ms; last activity: ${this.lastActivity}`));
      this.worker.terminate().catch(error => this.log(`Worker termination failed: ${error.message}`));
    }, 15000);
    this.worker.on("online", () => this.log("Worker online; waiting for ready"));
    this.worker.on("error", error => {
      this.log(`Worker error: ${error.message}`);
      this.fail(error);
    });
    this.worker.on("messageerror", error => {
      this.log(`Worker message deserialization failed: ${error.message}`);
      this.fail(error);
    });
    this.worker.on("exit", code => {
      this.log(`Worker exited (code ${code})`);
      this.fail(new Error(`Pixi worker exited (code ${code})`));
    });
    this.worker.on("message", (message: WorkerResponse) => {
      if (message.type === "log") {
        this.log(message.text);
      } else if (message.type === "ready") {
        if (this.ready) {
          this.fail(new Error("Pixi worker sent ready more than once"));
          return;
        }
        this.log(`Worker ready: ${message.runtime}`);
        clearTimeout(this.startupTimer);
        this.ready = true;
        this.dispatch();
      } else if (message.type === "error") {
        this.log(`Worker request failed: ${message.message}`);
        this.fail(new Error(message.message));
      } else if (this.pending) {
        const pending = this.pending;
        const expected = pending.request.type === "check_pixi" ? "pixi_available" : "complete";
        this.log(`Received ${message.type} response for ${pending.request.type}`);
        if (message.type !== expected) {
          this.fail(new Error(`Unexpected Pixi worker response: ${message.type}; expected ${expected}`));
          return;
        }
        clearTimeout(pending.timer);
        this.pending = undefined;
        pending.resolve(message);
      }
    });
  }

  async checkPixi(): Promise<string | undefined> {
    const response = await this.request({ type: "check_pixi" });
    if (response.type !== "pixi_available") {
      throw new Error(`Unexpected Pixi detection response: ${response.type}`);
    }
    return response.executable;
  }

  async installPixi(platform: string): Promise<void> {
    await this.request({ type: "install_pixi", platform });
  }

  async terminate(): Promise<void> {
    this.fail(new Error("Pixi worker was terminated"));
    await this.worker.terminate();
    await this.logs;
  }

  private log(text: string): void {
    this.lastActivity = text;
    this.logs = this.logs.then(() => this.onLog(`[install-ros-worker] ${text}${text.endsWith("\n") ? "" : "\n"}`));
    this.logs.catch(error => this.fail(error instanceof Error ? error : new Error(String(error))));
  }

  private fail(error: Error): void {
    this.failure = this.failure ?? error;
    clearTimeout(this.startupTimer);
    if (this.pending) {
      clearTimeout(this.pending.timer);
      this.pending.reject(this.failure);
      this.pending = undefined;
    }
  }

  private dispatch(): void {
    if (!this.ready || !this.pending || this.failure) {
      return;
    }
    const request = this.pending.request;
    const timeout = request.type === "check_pixi" ? 120000 : 15 * 60 * 1000;
    this.pending.timer = setTimeout(() => {
      this.fail(new Error(`Pixi ${request.type} timed out after ${timeout}ms; last activity: ${this.lastActivity}`));
      this.worker.terminate().catch(error => this.log(`Worker termination failed: ${error.message}`));
    }, timeout);
    this.log(`Sending ${request.type} request`);
    try {
      this.worker.postMessage(request);
    } catch (error) {
      this.fail(error instanceof Error ? error : new Error(String(error)));
    }
  }

  private async request(request: WorkerRequest): Promise<WorkerResponse> {
    if (this.failure) {
      throw this.failure;
    }
    if (this.pending) {
      throw new Error("A Pixi worker operation is already in progress");
    }
    try {
      return await new Promise<WorkerResponse>((resolve, reject) => {
        this.pending = { request, resolve, reject };
        this.dispatch();
      });
    } finally {
      await this.logs;
    }
  }
}
