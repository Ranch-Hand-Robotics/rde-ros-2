// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

// Worker thread for ROS installation subprocess operations.
// Runs off the extension host main thread to avoid blocking VS Code.
// Communicates via postMessage with the main thread.

import { parentPort } from "worker_threads";
import { findPixi } from "./pixi";
import { runBootstrapProcess } from "./bootstrap-process";

// ---------------------------------------------------------------------------
// Shared message types (imported by install-ros.ts as well)
// ---------------------------------------------------------------------------

/** Messages sent FROM the main thread TO this worker. */
export type WorkerRequest =
  | { type: "check_pixi" }
  | { type: "install_pixi"; platform: string };

/** Messages sent FROM this worker TO the main thread. */
export type WorkerResponse =
  | { type: "ready"; runtime: string }
  | { type: "pixi_available"; available: boolean; executable?: string }
  | { type: "log"; text: string }
  | { type: "complete" }
  | { type: "error"; message: string };

// ---------------------------------------------------------------------------
// Guard: this file must only run as a worker thread
// ---------------------------------------------------------------------------

if (!parentPort) {
  throw new Error("install-ros-worker.ts must be run as a worker thread");
}

// ---------------------------------------------------------------------------
// Message dispatch
// ---------------------------------------------------------------------------

parentPort.on("message", async (msg: WorkerRequest) => {
  try {
    log(`Received ${msg.type} request`);
    switch (msg.type) {
      case "check_pixi":
        await handleCheckPixi();
        break;
      case "install_pixi":
        await handleInstallPixi(msg.platform);
        break;
      default:
        throw new Error(`Unknown worker request type: ${(msg as { type: string }).type}`);
    }
  } catch (error) {
    send({ type: "error", message: error instanceof Error ? error.message : String(error) });
  }
});

send({
  type: "ready",
  runtime: JSON.stringify({
    node: process.versions.node,
    electron: process.versions.electron,
    platform: process.platform,
    arch: process.arch,
    execPath: process.execPath,
    runAsNode: process.env.ELECTRON_RUN_AS_NODE,
  }),
});

function send(response: WorkerResponse): void {
  parentPort!.postMessage(response);
}

function log(text: string): void {
  send({ type: "log", text });
}

// ---------------------------------------------------------------------------
// Handlers
// ---------------------------------------------------------------------------

async function handleCheckPixi(): Promise<void> {
  const executable = await findPixi(process.platform, undefined, process.env, undefined, log);
  log(`Sending pixi_available response (available=${!!executable})`);
  send({ type: "pixi_available", available: !!executable, executable });
}

async function handleInstallPixi(platform: string): Promise<void> {
  let command: string;
  let args: string[];
  if (platform === "win32") {
    command = "winget.exe";
    args = ["install", "--id", "prefix-dev.pixi", "--exact", "--accept-source-agreements", "--accept-package-agreements", "--disable-interactivity"];
  } else if (platform === "darwin") {
    command = "/bin/bash";
    args = ["-o", "pipefail", "-c", "curl --connect-timeout 30 --max-time 300 -fsSL https://pixi.sh/install.sh | sh"];
  } else {
    throw new Error("Pixi installation is only supported on Windows and macOS");
  }

  await runBootstrapProcess(command, args, text => send({ type: "log", text }));
  send({ type: "complete" });
}
