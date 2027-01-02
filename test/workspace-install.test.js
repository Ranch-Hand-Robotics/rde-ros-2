const assert = require("node:assert/strict");
const { readFileSync } = require("node:fs");
const fs = require("node:fs/promises");
const Module = require("node:module");
const os = require("node:os");
const path = require("node:path");
const { test } = require("node:test");
const { parse } = require("jsonc-parser");
const commonPaths = require("../node_modules/@ranchhandrobotics/rde-common/dist/utils/paths");

function load(filename, mocks, globals = {}) {
  const resolved = require.resolve(filename);
  const loaded = new Module(resolved, module);
  loaded.filename = resolved;
  loaded.paths = Module._nodeModulePaths(path.dirname(resolved));
  loaded.globals = globals;
  loaded.require = request => Object.hasOwn(mocks, request) ? mocks[request]
    : Module.prototype.require.call(loaded, request);
  loaded._compile((globals.setTimeout ? "const { setTimeout, clearTimeout } = module.globals;\n" : "")
    + readFileSync(resolved, "utf8"), resolved);
  return loaded.exports;
}

class Event {
  listeners = new Set();
  subscribe = listener => {
    this.listeners.add(listener);
    return { dispose: () => this.listeners.delete(listener) };
  };
  fire(value) { for (const listener of [...this.listeners]) { listener(value); } }
}

const flush = () => new Promise(resolve => setImmediate(resolve));

function watcherHarness(t, refresh = async () => {}) {
  const changes = new Event();
  const starts = new Event();
  const processes = new Event();
  const ends = new Event();
  const timers = new Set();
  const h = { watchers: [], errors: [], refreshes: 0 };
  const folders = [{ uri: { fsPath: path.resolve("fixture workspace") } }];
  const vscode = {
    Disposable: class { constructor(dispose) { this.dispose = dispose; } },
    RelativePattern: class {
      constructor(base, pattern) { this.base = base; this.pattern = pattern; }
    },
    workspace: {
      workspaceFolders: folders,
      onDidChangeWorkspaceFolders: changes.subscribe,
      createFileSystemWatcher: pattern => {
        const created = new Event();
        const changed = new Event();
        const deleted = new Event();
        const watcher = { pattern, created, changed, deleted, disposed: false,
          onDidCreate: created.subscribe, onDidChange: changed.subscribe, onDidDelete: deleted.subscribe,
          dispose() {
            this.disposed = true;
            for (const event of [created, changed, deleted]) { event.listeners.clear(); }
          },
        };
        h.watchers.push(watcher);
        return watcher;
      },
    },
    tasks: { onDidStartTask: starts.subscribe, onDidEndTaskProcess: processes.subscribe,
      onDidEndTask: ends.subscribe },
  };
  const watcher = load("../out/src/ros/workspace-install-watcher", {
    vscode, "../build-tool/build-tool": { isROSBuildTask: task => task.type === "colcon-build" },
  }, {
    setTimeout: callback => { timers.add(callback); return callback; },
    clearTimeout: callback => timers.delete(callback),
  }).watchWorkspaceInstall(async () => { h.refreshes++; await refresh(); }, error => h.errors.push(error));
  h.tick = async () => {
    for (const timer of [...timers]) { timers.delete(timer); timer(); }
    await flush();
  };
  h.file = (relative, kind = "changed", index = h.watchers.length - 1) =>
    h.watchers[index][kind].fire({ fsPath: path.join(folders[0].uri.fsPath, relative) });
  Object.assign(h, { starts, processes, ends, changes, folders, watcher });
  t.after(() => {
    watcher.dispose();
    assert.equal(timers.size, 0);
    assert.equal(starts.listeners.size + processes.listeners.size + ends.listeners.size + changes.listeners.size, 0);
    assert.ok(h.watchers.every(w => w.disposed));
  });
  return h;
}

test("terminal builds debounce first-install creation, new packages and generated interfaces", async t => {
  const h = watcherHarness(t);
  assert.equal(h.watchers[0].pattern.pattern, "{install,install/**}");
  h.file("build/other.txt");
  await h.tick();
  assert.equal(h.refreshes, 0);
  h.file("install", "created");
  h.file("install/setup.bash", "created");
  h.file("install/new_interfaces/share/new_interfaces/package.dsv", "created");
  h.file("install/new_interfaces/include/new_interfaces/msg/new.hpp");
  await h.tick();
  assert.equal(h.refreshes, 1);
  h.file("install/new_interfaces/share/new_interfaces/package.dsv", "deleted");
  await h.tick();
  assert.equal(h.refreshes, 2);
});

test("managed builds refresh only after success, not on failure or cancellation", async t => {
  const h = watcherHarness(t);
  for (const exitCode of [0, 1, undefined]) {
    const execution = { task: { type: "colcon-build" } };
    h.starts.fire({ execution });
    h.file("install/setup.bat");
    await h.tick();
    assert.equal(h.refreshes, exitCode === 0 ? 0 : 1);
    if (exitCode !== undefined) { h.processes.fire({ execution, exitCode }); }
    h.ends.fire({ execution });
    await h.tick();
    assert.equal(h.refreshes, 1);
  }
  h.processes.fire({ execution: { task: { type: "unrelated" } }, exitCode: 0 });
  await h.tick();
  assert.equal(h.refreshes, 1);
});

test("changes during sourcing are queued without concurrent refreshes", async t => {
  let release;
  const blocked = new Promise(resolve => { release = resolve; });
  let active = 0;
  let peak = 0;
  const h = watcherHarness(t, async () => {
    peak = Math.max(peak, ++active);
    await blocked;
    active--;
  });
  h.file("install/setup.bash");
  await h.tick();
  h.file("install/new_pkg/package.dsv");
  await h.tick();
  assert.equal(h.refreshes, 1);
  release();
  await flush();
  await h.tick();
  assert.equal(h.refreshes, 2);
  assert.equal(peak, 1);
});

test("watchers survive errors, follow workspace changes and cancel pending work on disposal", async t => {
  const h = watcherHarness(t, async () => { throw new Error("broken overlay"); });
  h.file("install/setup.bash");
  await h.tick();
  assert.match(h.errors[0].message, /broken overlay/);
  h.folders[0] = { uri: { fsPath: path.resolve("another fixture") } };
  h.changes.fire();
  assert.equal(h.watchers[0].disposed, true);
  h.file("install/setup.bash", "created");
  await h.tick();
  assert.equal(h.refreshes, 2);
  h.file("install/setup.bash");
  h.watcher.dispose();
  await h.tick();
  assert.equal(h.refreshes, 2);
});

test("resourced Python and C++ interfaces reach language settings without replacing user configuration", async t => {
  const workspace = await fs.mkdtemp(path.join(os.tmpdir(), "rde-install-paths-"));
  t.after(() => fs.rm(workspace, { recursive: true, force: true }));
  const filename = path.join(workspace, ".vscode", "c_cpp_properties.json");
  await fs.mkdir(path.dirname(filename));
  await fs.writeFile(filename, `{
    // User settings must survive
    "configurations": [
      { "name": "custom", "includePath": ["user/include"] },
      { "name": "ros2", "compilerPath": "user/compiler", "defines": ["USER"], "includePath": [] }
    ], "version": 4
  }`);
  const values = new Map([
    ["python.analysis.extraPaths", ["user/python"]],
    ["python.autoComplete.extraPaths", ["user/autocomplete"]],
  ]);
  const writes = [];
  const folder = { fsPath: workspace };
  const extension = { env: { PYTHONPATH: "" } };
  const vscode = {
    ConfigurationTarget: { WorkspaceFolder: 3 },
    workspace: {
      rootPath: workspace, workspaceFolders: [{ uri: folder }],
      getConfiguration: (_section, resource) => {
        if (resource) { assert.equal(resource, folder); }
        return {
          inspect: key => key === "python.analysis.extraPaths" ? { defaultValue: [] } : undefined,
          get: (key, fallback) => values.get(key) ?? fallback,
          update: async (key, value, target) => {
            assert.equal(key, "python.analysis.extraPaths", "Never write the removed Python autocomplete setting");
            assert.equal(target, 3);
            await flush();
            writes.push(key);
            values.set(key, value);
          },
        };
      },
    },
  };
  const prefixes = [];
  const utils = load("../out/src/ros/build-env-utils", {
    vscode, "../extension": extension, "../telemetry-helper": {},
    "@ranchhandrobotics/rde-common": commonPaths,
    "./ros": { rosApi: {
      getIncludeDirs: async () => prefixes.map(prefix => path.join(prefix, "include")),
      getWorkspaceIncludeDirs: async () => [],
    } },
  });
  await utils.createConfigFiles();
  assert.equal(writes.length, 0, "An absent overlay must not clear user Python paths");
  const underlay = path.join(os.tmpdir(), "ros", "python");
  const packagePrefix = path.join(workspace, "install", "new_interfaces");
  const python = path.join(packagePrefix, "lib", "python3.12", "site-packages");
  extension.env.PYTHONPATH = [underlay, python, ""].join(path.delimiter);
  prefixes.push(packagePrefix);
  await utils.createConfigFiles();
  assert.deepEqual(values.get("python.analysis.extraPaths"), ["user/python", underlay, path.relative(workspace, python)]);
  assert.deepEqual(values.get("python.autoComplete.extraPaths"), ["user/autocomplete"], "Leave legacy user settings untouched");
  assert.deepEqual(writes, ["python.analysis.extraPaths"]);
  await utils.createConfigFiles();
  assert.equal(writes.length, 1, "Repeated sourcing does not duplicate paths or rewrite settings");
  const content = await fs.readFile(filename, "utf8");
  const configurations = parse(content).configurations;
  assert.ok(content.includes("// User settings must survive"));
  assert.deepEqual(configurations[0], { name: "custom", includePath: ["user/include"] });
  assert.ok(configurations[1].includePath.includes("${workspaceFolder}/install/new_interfaces/include/**"));
  assert.equal(configurations[1].compilerPath, "user/compiler");
  assert.deepEqual(configurations[1].defines, ["USER"]);
});

for (const inspection of [undefined, { workspaceFolderValue: ["orphaned/python"] }]) {
  test(`Python paths are not written without a registered language-service setting (${inspection ? "orphaned value" : "absent"})`, async () => {
    const logs = [];
    const workspace = path.resolve("fixture workspace");
    const utils = load("../out/src/ros/build-env-utils", {
      vscode: {
        ConfigurationTarget: { WorkspaceFolder: 3 },
        workspace: {
          workspaceFolders: [{ uri: { fsPath: workspace } }],
          getConfiguration: () => ({
            inspect: () => inspection,
            get: (_key, fallback) => fallback,
            update: () => assert.fail("An unregistered setting must not be written"),
          }),
        },
      },
      "../extension": { env: { PYTHONPATH: path.join(workspace, "install", "python") },
        Commands: { UpdatePythonPath: "ROS2.updatePythonPath" },
        outputChannel: { appendLine: message => logs.push(message) } },
      "../telemetry-helper": { getReporter: () => ({ sendTelemetryCommand() {} }) },
      "@ranchhandrobotics/rde-common": commonPaths,
      "./ros": {},
    });
    await utils.updatePythonPath({});
    assert.equal(logs.length, 1);
    assert.match(logs[0], /python\.analysis\.extraPaths.*not registered/);
  });
}
