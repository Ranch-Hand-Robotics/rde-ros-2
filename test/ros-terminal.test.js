const assert = require("node:assert/strict");
const childProcess = require("node:child_process");
const fs = require("node:fs");
const Module = require("node:module");
const os = require("node:os");
const path = require("node:path");
const { test } = require("node:test");
const { promisify } = require("node:util");
const manifest = require("../package.json");

function harness(platform = "win32", prepare) {
  const h = { preparations: 0, terminals: [], errors: [], logs: [], telemetry: [] };
  h.env = { ...process.env, ROS_VERSION: "2", ROS_DISTRO: "lyrical",
    CONDA_PREFIX: "C:\\Pixi user's & project!\\.pixi\\envs\\lyrical",
    PIXI_ENVIRONMENT_NAME: "lyrical", VSCMD_ARG_TGT_ARCH: "x64", WORKSPACE_OVERLAY: "ready" };
  const context = { subscriptions: [] };
  const extension = {
    env: { ROS_VERSION: "2", ROS_DISTRO: "stale", CONDA_PREFIX: "C:\\stale" },
    Commands: { CreateTerminal: "ROS2.createTerminal" },
    outputChannel: { appendLine: text => h.logs.push(text) },
    prepareRosLaunchEnvironment: async () => {
      h.preparations++;
      return prepare ? prepare(h) : h.env;
    },
  };
  const vscode = {
    TerminalProfile: class { constructor(options) { this.options = options; } },
    window: {
      registerTerminalProfileProvider: (id, provider) => {
        h.id = id;
        h.provider = provider;
        h.disposable = { dispose() {} };
        return h.disposable;
      },
      createTerminal: options => {
        const terminal = { options, shows: 0, show() { this.shows++; } };
        h.terminals.push(terminal);
        return terminal;
      },
      showErrorMessage: async message => { h.errors.push(message); },
    },
  };
  const mocks = {
    vscode, "../extension": extension,
    "../telemetry-helper": { getReporter: () => ({ sendTelemetryCommand: command => h.telemetry.push(command) }) },
    "./installer/pixi-location": {}, "./installer/pixi": {}, "./windows-env": {},
    "@ranchhandrobotics/rde-common": {},
  };
  const resolved = require.resolve("../out/src/ros/utils");
  const loaded = new Module(resolved, module);
  loaded.filename = resolved;
  loaded.paths = Module._nodeModulePaths(path.dirname(resolved));
  loaded.testProcess = { ...process, platform };
  const original = Module._load;
  Module._load = function(request, parent, isMain) {
    return parent === loaded && Object.hasOwn(mocks, request) ? mocks[request] : original.call(this, request, parent, isMain);
  };
  try {
    loaded._compile("const process = module.testProcess;\n" + fs.readFileSync(resolved, "utf8"), resolved);
  } finally {
    Module._load = original;
  }
  h.utils = loaded.exports;
  h.context = context;
  h.utils.registerTerminalProfile(context);
  return h;
}

test("profile and command options freshly source Pixi and overlays, without creating duplicate terminals", async () => {
  const h = harness();
  const profile = await h.provider.provideTerminalProfile({ isCancellationRequested: false });
  assert.equal(h.id, manifest.contributes.terminal.profiles[0].id);
  assert.equal(manifest.contributes.terminal.profiles[0].title, "ROS 2");
  assert.ok(manifest.activationEvents.includes(`onTerminalProfile:${h.id}`));
  assert.deepEqual(h.context.subscriptions, [h.disposable]);
  assert.deepEqual(h.terminals, [], "VS Code, not the provider, creates the terminal");
  assert.equal(h.preparations, 1);
  assert.deepEqual(profile.options.env, h.env);
  assert.notEqual(profile.options.env, h.env, "Terminal options must own their environment snapshot");
  assert.equal(profile.options.strictEnv, true, "Terminal overrides must not replace Pixi's activated PATH");
  assert.equal(profile.options.shellArgs, undefined, "VS Code must use the default profile's startup arguments");
  assert.equal(profile.options.shellPath, undefined, "VS Code must select the user's default terminal profile");
  h.env = { ...h.env, CONDA_PREFIX: "C:\\new Pixi", ROS_DISTRO: "jazzy" };
  const options = await h.utils.prepareTerminalOptions();
  const terminal = h.utils.createTerminal(h.context, options);
  assert.equal(h.preparations, 2);
  assert.equal(terminal.options.env.CONDA_PREFIX, "C:\\new Pixi");
  assert.equal(terminal.options.env.ROS_DISTRO, "jazzy");
  assert.equal(terminal.options.shellPath, undefined);
  assert.equal(terminal.options.shellArgs, undefined);
  assert.equal(terminal.shows, 1);
  assert.equal(h.terminals.length, 1);
  assert.deepEqual(h.telemetry, ["ROS2.createTerminal"]);
});

for (const platform of ["linux", "darwin"]) {
  test(`${platform} keeps the user's default shell and prepared environment`, async () => {
    const h = harness(platform);
    const options = await h.utils.prepareTerminalOptions();
    assert.equal(options.shellPath, undefined);
    assert.equal(options.shellArgs, undefined);
    assert.equal(options.strictEnv, undefined);
    assert.deepEqual(options.env, h.env);
  });
}

for (const mode of ["failed setup", "missing ROS"]) {
  test(`${mode} reports an error and never opens an unsourced terminal`, async () => {
    const h = harness("win32", () => {
      if (mode === "failed setup") { throw new Error("Pixi activation failed"); }
      return { Path: "C:\\host" };
    });
    await assert.rejects(h.provider.provideTerminalProfile({ isCancellationRequested: false }),
      mode === "failed setup" ? /Pixi activation failed/ : /No ROS 2 environment/);
    assert.equal(h.errors.length, 1);
    assert.equal(h.logs.length, 1);
    assert.deepEqual(h.terminals, []);
    await assert.rejects(h.utils.prepareTerminalOptions());
  });
}

test("cancelled profile requests do not open a terminal or return a stale profile", async () => {
  const token = { isCancellationRequested: true };
  const h = harness("win32", () => { token.isCancellationRequested = true; return h.env; });
  assert.equal(await h.provider.provideTerminalProfile(token), undefined);
  assert.equal(h.preparations, 0);
  token.isCancellationRequested = false;
  assert.equal(await h.provider.provideTerminalProfile(token), undefined);
  assert.equal(h.preparations, 1);
  assert.deepEqual(h.terminals, []);
});

test("Windows PowerShell can inherit Pixi's Python and prepared environment", { skip: process.platform !== "win32" }, async t => {
  const prefix = await fs.promises.mkdtemp(path.join(os.tmpdir(), "ROS Pixi user's & terminal!-"));
  t.after(() => fs.promises.rm(prefix, { recursive: true, force: true }));
  const python = path.join(prefix, "python.exe");
  await fs.promises.writeFile(python, "");
  const h = harness();
  for (const key of Object.keys(h.env)) {
    if (key.toLowerCase() === "path") { delete h.env[key]; }
  }
  h.env.Path = `${prefix};${path.join(process.env.SystemRoot, "System32")}`;
  h.env.CONDA_PREFIX = prefix;
  const options = await h.utils.prepareTerminalOptions();
  const shell = path.join(process.env.SystemRoot, "System32", "WindowsPowerShell", "v1.0", "powershell.exe");
  const { stdout } = await promisify(childProcess.execFile)(shell, ["-NoProfile", "-Command",
    "$env:CONDA_PREFIX; (Get-Command python -ErrorAction Stop).Source; $env:PIXI_ENVIRONMENT_NAME; $env:VSCMD_ARG_TGT_ARCH; $env:WORKSPACE_OVERLAY"],
  { env: options.env, windowsHide: true, timeout: 30000 });
  assert.deepEqual(stdout.trim().split(/\r?\n/), [prefix, python, "lyrical", "x64", "ready"]);
});
