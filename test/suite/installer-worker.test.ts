// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import * as assert from "assert";
import * as path from "path";
import { describe as suite, it as test } from "mocha";
import { RosInstallWorker } from "../../src/ros/installer/install-worker-client";

suite("Installer worker startup", () => {
  test("starts the bundled worker and completes detection, including under the extension host debugger", async function () {
    this.timeout(15000);
    const logs: string[] = [];
    const worker = new RosInstallWorker(
      path.resolve(__dirname, "../../../dist/install-ros-worker.js"),
      text => { logs.push(text); }
    );
    let timer: NodeJS.Timeout;
    try {
      const executable = await Promise.race([
        worker.checkPixi(),
        new Promise<never>((_resolve, reject) => {
          timer = setTimeout(() => reject(new Error(`Worker detection stalled:\n${logs.join("")}`)), 10000);
        }),
      ]);
      assert.ok(executable === undefined || path.isAbsolute(executable));
      assert.ok(logs.some(text => text.includes("Worker ready:")), "The bundled worker must finish startup");
      assert.ok(logs.some(text => text.includes("Received pixi_available response")), "Detection must receive a response, not bootstrap Pixi");
    } finally {
      clearTimeout(timer);
      await worker.terminate();
    }
  });
});
