// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import * as childProcess from "child_process";
import * as path from "path";
import { TextDecoder } from "util";

import * as extension from "../../extension";
import { resolveRosPython } from "../python";
import { TopicMessage } from "./topic-types";

const maxMetadataLength = 1024 * 1024;
const maxPayloadLength = 32 * 1024 * 1024;
const frameMagic = Buffer.from("RDE2", "ascii");

function isRecord(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === "object" && !Array.isArray(value);
}

/** Replace binary blob descriptors with a short preview so the webview never
 * materializes a hundred-thousand-element array. */
export function presentMessage(value: unknown): unknown {
  if (Array.isArray(value)) {
    return value.map(presentMessage);
  }
  if (!isRecord(value)) {
    return value;
  }
  if (typeof value.$blob === "number" && typeof value.count === "number") {
    const encoding = typeof value.encoding === "string" ? value.encoding : "num";
    const bytes = typeof value.bytes === "number" ? value.bytes : 0;
    return `<${value.count} ${encoding} values, ${bytes} bytes>`;
  }
  const result: Record<string, unknown> = {};
  for (const key of Object.keys(value)) {
    result[key] = presentMessage(value[key]);
  }
  return result;
}

/** RDE2 + uint32 LE metadata/payload lengths, JSON metadata, then raw bytes.
 * Length prefixes are the framing, so a payload that contains "---" cannot
 * split a message. Each incoming byte is copied once. */
export class GenericFrameDecoder {
  private readonly header = Buffer.alloc(12);
  private readonly utf8 = new TextDecoder("utf-8", { fatal: true });
  private stage: "header" | "metadata" | "payload" = "header";
  private target: Buffer = this.header;
  private offset = 0;
  private payloadLength = 0;
  private metadata?: Record<string, unknown>;
  private failed = false;

  public push(chunk: Buffer, onFrame: (metadata: Record<string, unknown>) => void): void {
    try {
      if (this.failed || !Buffer.isBuffer(chunk)) {
        throw new Error("Invalid binary stream");
      }
      let start = 0;
      while (start < chunk.length) {
        const count = Math.min(chunk.length - start, this.target.length - this.offset);
        chunk.copy(this.target, this.offset, start, start + count);
        start += count;
        this.offset += count;
        if (this.offset < this.target.length) {
          return;
        }
        this.offset = 0;
        if (this.stage === "header") {
          const metadataLength = this.header.readUInt32LE(4);
          this.payloadLength = this.header.readUInt32LE(8);
          if (!this.header.subarray(0, 4).equals(frameMagic) || metadataLength === 0 ||
              metadataLength > maxMetadataLength || this.payloadLength > maxPayloadLength) {
            throw new Error("Invalid frame header");
          }
          this.target = Buffer.allocUnsafe(metadataLength);
          this.stage = "metadata";
          continue;
        }
        if (this.stage === "metadata") {
          const metadata: unknown = JSON.parse(this.utf8.decode(this.target));
          if (!isRecord(metadata) || typeof metadata.op !== "string") {
            throw new Error("Invalid frame metadata");
          }
          this.metadata = metadata;
          this.target = Buffer.allocUnsafe(this.payloadLength);
          this.stage = "payload";
          if (this.payloadLength > 0) {
            continue;
          }
        }
        this.emit(onFrame);
      }
    } catch {
      this.failed = true;
      this.target = this.header;
      this.metadata = undefined;
      this.offset = 0;
      throw new Error("Invalid or oversized generic subscriber frame");
    }
  }

  private emit(onFrame: (metadata: Record<string, unknown>) => void): void {
    const metadata = this.metadata;
    this.metadata = undefined;
    this.target = this.header;
    this.stage = "header";
    if (metadata) {
      onFrame(metadata);
    }
  }
}

interface GenericSession {
  topic: string;
  type: string;
  rateHz: number;
  onMessage: (message: TopicMessage) => void;
  onFallback: (reason: string) => void;
}

export function clampGenericRate(rate: number | undefined, fallback = 10): number {
  return typeof rate === "number" && Number.isFinite(rate)
    ? Math.min(30, Math.max(1, rate))
    : fallback;
}

/** One Python child for every generic topic. Falls back per topic when the
 * helper cannot start or a subscription is rejected. */
export class GenericSubscriptionManager {
  private process?: childProcess.ChildProcess;
  private readonly sessions = new Map<string, GenericSession>();
  private readonly pending: string[] = [];
  private ready = false;
  private failed = false;
  private launching = false;
  private disposed = false;
  private generation = 0;

  public start(topic: string, type: string, onMessage: (message: TopicMessage) => void,
               rateHz: number | undefined, onFallback: (reason: string) => void): void {
    this.stop(topic);
    const session: GenericSession = {
      topic,
      type,
      rateHz: clampGenericRate(rateHz),
      onMessage,
      onFallback
    };
    if (this.failed) {
      onFallback("helper unavailable");
      return;
    }
    this.sessions.set(topic, session);
    this.send({ op: "subscribe", topic, type, rateHz: session.rateHz });
    this.ensure();
  }

  public setRate(topic: string, rateHz: number): void {
    const session = this.sessions.get(topic);
    if (!session) {
      return;
    }
    session.rateHz = clampGenericRate(rateHz, session.rateHz);
    this.send({ op: "setRate", topic, rateHz: session.rateHz });
  }

  public has(topic: string): boolean {
    return this.sessions.has(topic);
  }

  public stop(topic: string): void {
    if (!this.sessions.delete(topic)) {
      return;
    }
    this.send({ op: "unsubscribe", topic });
  }

  public dispose(): void {
    this.disposed = true;
    this.generation++;
    this.sessions.clear();
    this.pending.length = 0;
    this.ready = false;
    const child = this.process;
    this.process = undefined;
    child?.kill();
  }

  private ensure(): void {
    if (this.process || this.launching || this.failed || this.disposed) {
      return;
    }
    this.launching = true;
    const generation = this.generation;
    void this.launch(generation);
  }

  private async launch(generation: number): Promise<void> {
    try {
      const env = await extension.resolvedEnv();
      if (generation !== this.generation || this.disposed || this.failed) {
        return;
      }
      const python = await resolveRosPython(env);
      if (generation !== this.generation || this.disposed || this.failed) {
        return;
      }
      const child = childProcess.spawn(python, [
        "-u", path.join(extension.extPath, "assets", "scripts", "topic_subscriber.py")
      ], { env, stdio: ["pipe", "pipe", "pipe"], windowsHide: true });
      if (generation !== this.generation || this.disposed || this.failed) {
        child.kill();
        return;
      }
      this.process = child;
      this.launching = false;
      extension.outputChannel.appendLine(`Generic topic subscriber: ${python}`);
      const decoder = new GenericFrameDecoder();
      child.stdout?.on("data", (chunk: Buffer) => {
        if (this.process !== child) {
          return;
        }
        try {
          decoder.push(chunk, metadata => this.onFrame(metadata));
        } catch {
          extension.outputChannel.appendLine("Generic topic subscriber sent an invalid frame; falling back to ros2 topic echo.");
          this.fail(child, "invalid frame");
        }
      });
      child.stderr?.setEncoding("utf8");
      child.stderr?.on("data", (text: string) => {
        if (this.process === child && text.trim()) {
          extension.outputChannel.appendLine(`Topic subscriber: ${text.trim()}`);
        }
      });
      child.stdin?.on("error", () => this.fail(child, "control pipe failed"));
      child.on("error", error => this.fail(child, error.message));
      child.on("close", () => this.fail(child, this.ready ? "subscriber stopped" : "subscriber failed to start"));
      this.flush();
    } catch (error) {
      this.launching = false;
      if (generation !== this.generation || this.disposed) {
        return;
      }
      const message = error instanceof Error ? error.message : String(error);
      extension.outputChannel.appendLine(`Unable to start generic topic subscriber: ${message}`);
      this.fail(undefined, message);
    }
  }

  private onFrame(metadata: Record<string, unknown>): void {
    if (metadata.op === "ready") {
      this.ready = true;
      this.flush();
      return;
    }
    const topic = typeof metadata.topic === "string" ? metadata.topic : "";
    if (metadata.op === "subscribed") {
      extension.outputChannel.appendLine(`Topic ${topic} subscription QoS ${JSON.stringify(metadata.qos ?? {})}`);
      return;
    }
    if (metadata.op === "error") {
      const session = this.sessions.get(topic);
      if (!session) {
        return;
      }
      this.sessions.delete(topic);
      session.onFallback(typeof metadata.message === "string" ? metadata.message : "subscription failed");
      return;
    }
    if (metadata.op !== "message") {
      return;
    }
    const session = this.sessions.get(topic);
    if (!session) {
      return;
    }
    session.onMessage({ timestamp: Date.now(), data: presentMessage(metadata.data) });
  }

  private send(command: object): void {
    const line = JSON.stringify(command) + "\n";
    if (!this.ready || !this.process?.stdin?.writable) {
      this.pending.push(line);
      return;
    }
    this.writeLine(line);
  }

  private flush(): void {
    const lines = this.pending.splice(0);
    for (const line of lines) {
      this.writeLine(line);
    }
  }

  private writeLine(line: string): void {
    const input = this.process?.stdin;
    if (!input || input.destroyed || !input.writable) {
      this.pending.push(line);
      return;
    }
    input.write(line);
  }

  private fail(child: childProcess.ChildProcess | undefined, reason: string): void {
    if (child && this.process && this.process !== child) {
      return;
    }
    if (this.disposed) {
      return;
    }
    this.generation++;
    this.failed = true;
    this.ready = false;
    this.launching = false;
    this.pending.length = 0;
    if (this.process) {
      const current = this.process;
      this.process = undefined;
      current.kill();
    }
    const sessions = [...this.sessions.values()];
    this.sessions.clear();
    for (const session of sessions) {
      session.onFallback(reason);
    }
  }
}
