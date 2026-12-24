const assert = require("node:assert/strict");
const { EventEmitter, once } = require("node:events");
const fs = require("node:fs/promises");
const os = require("node:os");
const path = require("node:path");
const { test } = require("node:test");
const workerThreads = require("node:worker_threads");
const { RosInstallWorker } = require("../out/src/ros/installer/install-worker-client");
const { findPixi } = require("../out/src/ros/installer/pixi");

const workerPath = path.resolve(__dirname, "../out/src/ros/installer/install-ros-worker.js");

function fixture(t) {
  let thread;
  const messages = [];
  const logs = [];
  class MockWorker extends EventEmitter {
    constructor() { super(); thread = this; }
    postMessage(message) { messages.push(message); }
    async terminate() { this.terminated = true; this.emit("exit", 0); return 0; }
  }
  t.mock.method(workerThreads, "Worker", function () { return new MockWorker(); });
  const client = new RosInstallWorker(workerPath, async text => { logs.push(text); });
  t.after(() => client.terminate());
  return { client, thread, messages, logs };
}

test("waits for worker readiness and persists logs through response delivery", async t => {
  const f = fixture(t);
  const result = f.client.checkPixi();
  f.thread.emit("online");
  assert.deepEqual(f.messages, []);
  f.thread.emit("message", { type: "ready", runtime: "test runtime" });
  assert.deepEqual(f.messages, [{ type: "check_pixi" }]);
  f.thread.emit("message", { type: "log", text: "Probe start: custom pixi" });
  f.thread.emit("message", { type: "pixi_available", available: true, executable: "custom pixi" });
  assert.equal(await result, "custom pixi");
  assert.match(f.logs.join(""), /Starting worker:.*\n.*Worker online.*\n.*Worker ready: test runtime/);
  assert.match(f.logs.join(""), /Probe start: custom pixi[\s\S]*Received pixi_available response/);
  const install = f.client.installPixi("win32");
  f.thread.emit("message", { type: "complete" });
  await install;
  assert.deepEqual(f.messages[1], { type: "install_pixi", platform: "win32" });
});

for (const stage of ["startup", "request"]) {
  for (const event of ["error", "messageerror", "exit"]) {
    test(`rejects ${stage} failures from ${event} immediately and remembers them`, async t => {
      const f = fixture(t);
      if (stage === "request") {
        f.thread.emit("message", { type: "ready", runtime: "test" });
      }
      const result = f.client.checkPixi();
      f.thread.emit(event, event === "exit" ? 7 : new Error("test worker failure"));
      await assert.rejects(result, event === "exit" ? /exited.*7/ : /test worker failure/);
      await assert.rejects(f.client.checkPixi(), event === "exit" ? /exited.*7/ : /test worker failure/);
    });
  }
}

test("readiness has its own short deadline, even when the thread is online", async t => {
  t.mock.timers.enable({ apis: ["setTimeout"] });
  const f = fixture(t);
  const result = f.client.checkPixi();
  const rejected = assert.rejects(result, /readiness timed out after 15000ms.*Worker online/);
  f.thread.emit("online");
  t.mock.timers.tick(15000);
  await rejected;
  assert.equal(f.thread.terminated, true);
  assert.deepEqual(f.messages, []);
});

test("detection timeout reports the last probe and prevents reuse of a stalled worker", async t => {
  t.mock.timers.enable({ apis: ["setTimeout"] });
  const f = fixture(t);
  f.thread.emit("message", { type: "ready", runtime: "test" });
  const result = f.client.checkPixi();
  const rejected = assert.rejects(result, /check_pixi timed out after 120000ms.*Probe start: stalled/);
  f.thread.emit("message", { type: "log", text: "Probe start: stalled" });
  t.mock.timers.tick(120000);
  await rejected;
  assert.equal(f.thread.terminated, true);
  await assert.rejects(f.client.checkPixi(), /check_pixi timed out/);
});

test("does not mistake an unrelated response or a postMessage failure for absent Pixi", async t => {
  const f = fixture(t);
  f.thread.emit("message", { type: "ready", runtime: "test" });
  const result = f.client.checkPixi();
  f.thread.emit("message", { type: "complete" });
  await assert.rejects(result, /Unexpected Pixi worker response/);
});

test("rejects synchronous message delivery errors", async t => {
  const f = fixture(t);
  f.thread.emit("message", { type: "ready", runtime: "test" });
  f.thread.postMessage = () => { throw new Error("message delivery failed"); };
  await assert.rejects(f.client.checkPixi(), /message delivery failed/);
});

test("propagates diagnostic write failures instead of reporting detection success", async t => {
  const f = fixture(t);
  await f.client.terminate();
  const failure = new Error("diagnostic disk write failed");
  const client = new RosInstallWorker(workerPath, async () => { throw failure; });
  try {
    await assert.rejects(client.checkPixi(), /diagnostic disk write failed/);
  } finally {
    await assert.rejects(client.terminate(), /diagnostic disk write failed/);
  }
});

test("discovery logs failed and successful probes while preserving discovery outside PATH", async () => {
  const directory = await fs.mkdtemp(path.join(os.tmpdir(), "pixi-worker-discovery-"));
  const logs = [];
  try {
    const executable = path.join(directory, process.platform === "win32" ? "pixi.exe" : "pixi");
    // Node is a real, portable executable supporting --version; no shell or Pixi install is needed.
    await fs.copyFile(process.execPath, executable);
    const found = await findPixi(process.platform, directory, {
      ...process.env, PATH: "", Path: "", PIXI_HOME: path.join(directory, "missing"), PIXI_BIN_DIR: "",
      LOCALAPPDATA: path.join(directory, "missing-local"),
    }, [executable], text => logs.push(text));
    assert.equal(found, executable);
    assert.match(logs.join("\n"), /Probe start:.*\nProbe failed \(\d+ms\)/);
    assert.match(logs.at(-1), /Probe succeeded \(\d+ms\)/);
  } finally {
    await fs.rm(directory, { recursive: true, force: true });
  }
});

test("worker reports asynchronous detection exceptions through its error response", { timeout: 10000 }, async () => {
  const worker = new workerThreads.Worker(`
    const { workerData } = require("node:worker_threads");
    require(workerData.pixi).findPixi = async () => { throw new Error("injected discovery failure"); };
    require(workerData.worker);
  `, { eval: true, workerData: { worker: workerPath, pixi: path.join(path.dirname(workerPath), "pixi.js") } });
  const logs = [];
  worker.on("message", message => { logs.push(message); });
  try {
    const [ready] = await once(worker, "message");
    assert.equal(ready.type, "ready");
    const response = new Promise((resolve, reject) => {
      worker.on("error", reject);
      worker.on("message", message => {
        if (message.type === "error") { resolve(message); }
      });
    });
    worker.postMessage({ type: "check_pixi" });
    assert.deepEqual(await response, { type: "error", message: "injected discovery failure" });
    assert.ok(logs.some(message => message.type === "log" && message.text.includes("Received check_pixi request")));
  } finally {
    await worker.terminate();
  }
});
