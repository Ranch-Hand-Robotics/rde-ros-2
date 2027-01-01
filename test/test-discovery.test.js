const assert = require('node:assert/strict');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const Module = require('node:module');
const { EventEmitter } = require('node:events');
const { execFileSync } = require('node:child_process');
const { test } = require('node:test');

function harness({ root = path.resolve('workspace'), realGit = false } = {}) {
  const state = { searches: [], reads: [], logs: [], replacements: [], events: {},
    files: [], ignored: [], gitCalls: [], cancelled: 0, disposed: false };
  const uri = file => ({ fsPath: file, toString: () => file });
  const folder = { uri: uri(root) };
  const configuration = { ROS2: { testExcludeFolders: [] }, files: { exclude: {} }, search: { exclude: {} } };
  class CancellationTokenSource {
    constructor() {
      const listeners = new Set();
      this.token = { isCancellationRequested: false, onCancellationRequested(listener) {
        listeners.add(listener);
        return { dispose: () => listeners.delete(listener) };
      } };
      this.cancel = () => {
        this.token.isCancellationRequested = true;
        for (const listener of listeners) { listener(); }
      };
      this.dispose = () => listeners.clear();
    }
  }
  function collection() {
    const items = new Map();
    return { get size() { return items.size; }, add: item => items.set(item.id, item),
      forEach: callback => items.forEach(callback), replace: values => {
        assert.equal(state.disposed, false, 'Must not publish after disposal');
        state.replacements.push(values);
      } };
  }
  const controller = { items: collection(), createRunProfile() {},
    createTestItem: (id, label, fileUri) => ({ id, label, uri: fileUri, children: collection() }),
    dispose: () => { state.disposed = true; } };
  const vscode = { CancellationTokenSource, Uri: { file: uri }, Range: class {},
    RelativePattern: class { constructor(base, pattern) { this.base = base; this.pattern = pattern; } },
    TestRunProfileKind: { Run: 1, Debug: 2 },
    tests: { createTestController: () => controller },
    workspace: { workspaceFolders: [folder],
      getWorkspaceFolder: fileUri => {
        const relative = path.relative(root, fileUri.fsPath);
        return !relative.startsWith('..') && !path.isAbsolute(relative) ? folder : undefined;
      },
      getConfiguration: section => ({ get: (key, fallback) => configuration[section]?.[key] ?? fallback }),
      findFiles: async (include, exclude, limit, token) => {
        state.searches.push({ include, exclude, limit, token });
        const subscription = token.onCancellationRequested(() => { state.cancelled++; });
        try {
          return state.find ? await state.find(include) : state.files.filter(file =>
            include.pattern.endsWith('.cpp') ? file.fsPath.endsWith('.cpp') : file.fsPath.endsWith('.py'));
        } finally { subscription.dispose(); }
      },
      fs: { stat: async fileUri => ({ size: state.size ?? 40 }),
        readFile: async fileUri => {
          state.reads.push(fileUri.fsPath);
          return Buffer.from(fileUri.fsPath.endsWith('.cpp') ? 'TEST(Suite, Works) {}' : 'def test_works():\n    pass\n');
        } },
      createFileSystemWatcher: () => ({
        onDidCreate: listener => { state.events.create = listener; return { dispose() {} }; },
        onDidChange: listener => { state.events.change = listener; return { dispose() {} }; },
        onDidDelete: listener => { state.events.delete = listener; return { dispose() {} }; },
        dispose() {}
      })
    } };
  const childProcess = realGit ? require('node:child_process') : { spawn: (command, args, options) => {
    const child = new EventEmitter();
    child.stdout = new EventEmitter();
    child.stdout.setEncoding = () => {};
    child.stdin = new EventEmitter();
    child.kill = () => { state.kills = (state.kills || 0) + 1; queueMicrotask(() => child.emit('close', null)); };
    child.stdin.end = input => {
      state.gitCalls.push({ command, args, options, input });
      if (state.gitHang) { return; }
      queueMicrotask(() => {
        const ignored = input.split('\0').filter(file => state.ignored.includes(file));
        child.stdout.emit('data', Buffer.from(ignored.join('\0') + '\0'));
        child.emit('close', ignored.length ? 0 : 1);
      });
    };
    return child;
  } };
  function load(relative, mocks) {
    const filename = require.resolve(relative);
    const loaded = new Module(filename, module);
    loaded.filename = filename;
    loaded.paths = Module._nodeModulePaths(path.dirname(filename));
    loaded.require = name => Object.hasOwn(mocks, name) ? mocks[name] : Module.prototype.require.call(loaded, name);
    loaded._compile(fs.readFileSync(filename, 'utf8'), filename);
    return loaded.exports;
  }
  const search = load('../out/src/test-provider/test-discovery-search', { vscode, child_process: childProcess });
  const utils = load('../out/src/test-provider/test-discovery-utils', {
    vscode, './ros-test-provider': { TestType: { PythonUnitTest: 'python_unittest', CppGtest: 'cpp_gtest' } },
    '../vscode-utils': { getWorkspaceFolder: () => root }
  });
  // Keep real parsers, but package lookup is irrelevant to these discovery regressions.
  utils.TestDiscoveryUtils.findPackageName = () => 'example';
  const providerModule = load('../out/src/test-provider/ros-test-provider', {
    vscode, '../extension': { outputChannel: { appendLine: line => state.logs.push(line) } },
    '../ros/ros': {}, '../debugger/manager': {},
    './test-discovery-utils': utils, './test-discovery-search': search,
    './ros-test-runner': { RosTestRunner: class {} }
  });
  return { state, uri: relative => uri(path.join(root, relative)), configuration, search, vscode,
    create: () => new providerModule.RosTestProvider({}), controller };
}

async function settle() {
  for (let index = 0; index < 30; index++) { await Promise.resolve(); }
}

test('generated folders and configured exclusions are pruned before searching and parsing', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'] });
  h.configuration.files.exclude['**/hidden/**'] = true;
  h.configuration.search.exclude['**/external/**'] = true;
  h.configuration.ROS2.testExcludeFolders = ['${workspaceFolder}/vendor'];
  const directories = ['.venv', 'venv', 'env', '.env', 'build', 'builds', 'log', 'logs',
    'install', 'installs', 'node_modules', 'vendor'];
  h.state.files = [...directories.map(dir => h.uri(`${dir}/test_dependency.py`)),
    h.uri('src/test_source.py'), h.uri('src/sourceTest.cpp')];
  const provider = h.create();
  t.after(() => provider.dispose());
  await settle();
  t.mock.timers.tick(1);
  await settle();
  t.mock.timers.tick(1);
  await settle();
  assert.deepEqual(h.state.reads, [h.uri('src/test_source.py').fsPath, h.uri('src/sourceTest.cpp').fsPath]);
  assert.equal(h.state.replacements[0].length, 2);
  assert.match(h.state.searches[0].exclude, /\*\*\/\.venv\/\*\*/);
  assert.match(h.state.searches[0].exclude, /\*\*\/node_modules\/\*\*/);
  assert.match(h.state.searches[0].exclude, /\*\*\/hidden\/\*\*/);
  assert.match(h.state.searches[0].exclude, /\*\*\/external\/\*\*/);
  assert.match(h.state.searches[0].exclude, /vendor\/\*\*/);
  for (const dir of directories) { h.state.events.change(h.uri(`${dir}/test_dependency.py`)); }
  t.mock.timers.tick(2000);
  await settle();
  assert.equal(h.state.searches.length, 2, 'Ignored watcher storms must not trigger discovery');
  assert.equal(h.search.isDiscoveryPathExcluded(h.uri('vendor2/test_source.py')), false);
});

test('watcher bursts are debounced, with one trailing refresh during an active run', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'], now: 100 });
  const provider = h.create();
  t.after(() => provider.dispose());
  await settle();
  for (let i = 0; i < 1000; i++) { h.state.events.change(h.uri('src/test_source.py')); }
  t.mock.timers.tick(499);
  await settle();
  assert.equal(h.state.searches.length, 2);
  let release;
  h.state.find = () => new Promise(resolve => { release = resolve; });
  t.mock.timers.tick(1);
  await settle();
  assert.equal(h.state.searches.length, 3);
  for (let i = 0; i < 1000; i++) { h.state.events.create(h.uri('src/test_new.py')); }
  t.mock.timers.tick(2000);
  await settle();
  assert.equal(h.state.searches.length, 3, 'No overlapping searches');
  h.state.find = undefined;
  release([]);
  await settle();
  t.mock.timers.tick(500);
  await settle();
  assert.equal(h.state.searches.length, 6, 'One trailing refresh, not one per event');
});

test('continuous changes are throttled without postponing discovery indefinitely', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'], now: 100 });
  const provider = h.create();
  t.after(() => provider.dispose());
  await settle();
  for (let i = 0; i < 10; i++) {
    h.state.events.change(h.uri('src/test_source.py'));
    t.mock.timers.tick(200);
    await settle();
  }
  assert.equal(h.state.searches.length, 4);
});

test('Git-ignored watcher events do not trigger discovery', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'] });
  const provider = h.create();
  t.after(() => provider.dispose());
  await settle();
  h.state.ignored = ['vendor/test_dependency.py'];
  for (let i = 0; i < 1000; i++) { h.state.events.change(h.uri('vendor/test_dependency.py')); }
  t.mock.timers.tick(500);
  await settle();
  assert.equal(h.state.searches.length, 2);
  assert.equal(h.state.gitCalls.length, 1, 'Batch ignore checks after debouncing');
});

test('timeouts cancel stuck searches, preserve the previous tree, and allow recovery', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'] });
  const provider = h.create();
  t.after(() => provider.dispose());
  await settle();
  const previousTree = h.state.replacements[0];
  h.state.find = () => new Promise(() => {});
  provider.refresh();
  await settle();
  t.mock.timers.tick(10000);
  await settle();
  assert.equal(h.state.cancelled, 1);
  assert.deepEqual(h.state.replacements, [previousTree]);
  assert.match(h.state.logs.join('\n'), /10 second time limit/);
  h.state.find = undefined;
  provider.refresh();
  await settle();
  assert.equal(h.state.replacements.length, 2);
});

test('manual refresh cancels a superseded run and queues one replacement', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'] });
  h.state.find = () => new Promise(() => {});
  const provider = h.create();
  t.after(() => provider.dispose());
  await settle();
  provider.refresh();
  await settle();
  assert.equal(h.state.cancelled, 1);
  h.state.find = undefined;
  t.mock.timers.tick(500);
  await settle();
  assert.equal(h.state.searches.length, 3);
  assert.equal(h.state.replacements.length, 1);
});

test('sibling-dependent files.exclude rules use VS Code defaults on a pruned candidate list', async t => {
  const h = harness();
  h.configuration.files.exclude['**/test_*.py'] = { when: '$(basename).cpp' };
  h.state.find = async include => include.pattern === '**/test_*.py' ?
    [h.uri('src/test_hidden.py'), h.uri('src/test_visible.py')] : [h.uri('src/test_visible.py')];
  const tokenSource = new h.vscode.CancellationTokenSource();
  t.after(() => tokenSource.dispose());
  const files = await h.search.findDiscoveryFiles('**/test_*.py', tokenSource.token);
  assert.deepEqual(files.map(uri => uri.fsPath), [h.uri('src/test_visible.py').fsPath]);
  assert.equal(h.state.searches[1].exclude, undefined);
  assert.match(h.state.searches[1].include.pattern, /src\/test_hidden\.py,src\/test_visible\.py/);
});

test('workspace roots named like generated folders remain discoverable', async () => {
  const h = harness({ root: path.resolve('build') });
  assert.equal(h.search.isDiscoveryPathExcluded(h.uri('src/test_source.py')), false);
  assert.equal(h.search.isDiscoveryPathExcluded(h.uri('build/test_generated.py')), true);
});

test('disposal cancels work and prevents subsequent publication or watcher refreshes', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'] });
  h.state.find = () => new Promise(() => {});
  const provider = h.create();
  await settle();
  provider.dispose();
  await settle();
  h.state.events.change(h.uri('src/test_source.py'));
  t.mock.timers.tick(10000);
  await settle();
  assert.equal(h.state.cancelled, 1);
  assert.equal(h.state.searches.length, 1);
  assert.equal(h.state.replacements.length, 0);
});

test('file count and file size limits prevent excessive parsing without clearing existing tests', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout', 'Date'] });
  const provider = h.create();
  t.after(() => provider.dispose());
  await settle();
  h.state.files = Array.from({ length: 5001 }, (_, i) => h.uri(`src/test_${i}.py`));
  provider.refresh();
  await settle();
  assert.equal(h.state.replacements.length, 1);
  assert.equal(h.state.reads.length, 0);
  assert.match(h.state.logs.join('\n'), /5000 file limit/);
  h.state.files = [h.uri('src/test_big.py')];
  h.state.size = 1024 * 1024 + 1;
  provider.refresh();
  await settle();
  t.mock.timers.tick(1);
  await settle();
  assert.equal(h.state.reads.length, 0);
  assert.match(h.state.logs.join('\n'), /oversized test file/);
});

test('Git ignore lookup is bounded and kills only its own stuck subprocess', async t => {
  const h = harness();
  t.mock.timers.enable({ apis: ['setTimeout'] });
  h.state.gitHang = true;
  const source = new h.vscode.CancellationTokenSource();
  const operation = h.search.filterGitIgnoredFiles([h.uri('src/test_source.py')], source.token);
  const rejection = assert.rejects(operation, /5 second time limit/);
  t.mock.timers.tick(5000);
  await rejection;
  assert.equal(h.state.kills, 1);
  source.dispose();
});

test('real Git honours nested ignore rules, negations, arbitrary venv names and paths with spaces', async t => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'ros-discovery-'));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  execFileSync('git', ['init', '--quiet', root]);
  fs.writeFileSync(path.join(root, '.gitignore'), 'custom-env/\nignored files/\n');
  fs.mkdirSync(path.join(root, 'src'));
  fs.writeFileSync(path.join(root, 'src', '.gitignore'), 'test_*.py\n!test_keep.py\n');
  const h = harness({ root, realGit: true });
  const source = new h.vscode.CancellationTokenSource();
  t.after(() => source.dispose());
  const files = ['custom-env/test_dependency.py', 'ignored files/test_dependency.py',
    'src/test_ignore.py', 'src/test_keep.py', 'src/sourceTest.cpp'].map(h.uri);
  assert.deepEqual(await h.search.filterGitIgnoredFiles(files, source.token), files.slice(3));
});
