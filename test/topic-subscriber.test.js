const assert = require('node:assert/strict');
const { execFileSync } = require('node:child_process');
const { EventEmitter } = require('node:events');
const { readFileSync } = require('node:fs');
const Module = require('node:module');
const path = require('node:path');
const { PassThrough } = require('node:stream');
const { test } = require('node:test');

function load(filename, mocks) {
  const resolved = require.resolve(filename);
  const loaded = new Module(resolved, module);
  loaded.filename = resolved;
  loaded.paths = Module._nodeModulePaths(path.dirname(resolved));
  loaded.require = name => Object.hasOwn(mocks, name) ? mocks[name] : Module.prototype.require.call(loaded, name);
  loaded._compile(readFileSync(resolved, 'utf8'), resolved);
  return loaded.exports;
}

function pythonJson(script) {
  const stdout = execFileSync('python3', ['-c', script], { encoding: 'utf8' });
  return JSON.parse(stdout);
}

const codecProbe = `
import json, sys
sys.path.insert(0, ${JSON.stringify(path.resolve('assets/scripts'))})
from topic_codec import select_qos, encode_message, encode_frame
import array
small = {"note": "keep --- this", "value": float("nan"), "nums": [1, 2, 3]}
meta, payload = encode_message("/chatter", small)
large = [i % 100 for i in range(5000)]
blob_meta, blob_payload = encode_message("/map", {"data": large})
raw = array.array("f", [0.5] * 4096)
arr_meta, arr_payload = encode_message("/scan", {"ranges": raw})
frame = encode_frame(meta, payload)
print(json.dumps({
  "none_sensor": select_qos([], "sensor_msgs/msg/LaserScan"),
  "none_map": select_qos([], "nav_msgs/msg/OccupancyGrid"),
  "reliable_scan": select_qos([{"reliability": "reliable", "durability": "volatile", "depth": 10}], "sensor_msgs/msg/LaserScan"),
  "best_effort_imu": select_qos([{"reliability": "best_effort", "durability": "volatile", "depth": 5}], "sensor_msgs/msg/Imu"),
  "latched_map": select_qos([{"reliability": "reliable", "durability": "transient_local", "depth": 1}], "nav_msgs/msg/OccupancyGrid"),
  "mixed": select_qos([
    {"reliability": "reliable", "durability": "transient_local", "depth": 1},
    {"reliability": "best_effort", "durability": "volatile", "depth": 8},
  ], "std_msgs/msg/String"),
  "small": meta,
  "small_payload": len(payload),
  "blob": blob_meta["data"]["data"],
  "blob_len": len(blob_payload),
  "array": arr_meta["data"]["ranges"],
  "array_len": len(arr_payload),
  "frame": frame.hex(),
}))
`;

test('QoS matches publishers and uses the sensor profile only when it is compatible', () => {
  const result = pythonJson(codecProbe);
  assert.deepEqual(result.none_sensor, { reliability: 'best_effort', durability: 'volatile', depth: 5, sensor_profile: true });
  assert.equal(result.none_map.sensor_profile, false);
  assert.equal(result.none_map.reliability, 'reliable');
  assert.equal(result.reliable_scan.sensor_profile, false);
  assert.equal(result.reliable_scan.reliability, 'reliable');
  assert.equal(result.best_effort_imu.sensor_profile, true);
  assert.equal(result.latched_map.durability, 'transient_local');
  assert.equal(result.latched_map.sensor_profile, false);
  assert.equal(result.mixed.reliability, 'best_effort');
  assert.equal(result.mixed.durability, 'volatile');
  assert.equal(result.small.data.note, 'keep --- this');
  assert.equal(result.small.data.value, null);
  assert.deepEqual(result.small.data.nums, [1, 2, 3]);
  assert.equal(result.small_payload, 0);
  assert.equal(result.blob.encoding, 'i8');
  assert.equal(result.blob.count, 5000);
  assert.equal(result.blob_len, 5000);
  assert.equal(result.array.encoding, 'f32');
  assert.equal(result.array.count, 4096);
  assert.equal(result.array_len, 4096 * 4);
  assert.ok(result.frame.startsWith(Buffer.from('RDE2').toString('hex')));
});

test('length-prefixed frames survive a --- payload and arbitrary chunk sizes', () => {
  const { GenericFrameDecoder, presentMessage } = load('../out/src/ros/ros2/generic-subscription', {
    '../../extension': {}, '../python': {}, child_process: {},
  });
  const result = pythonJson(codecProbe);
  const frame = Buffer.from(result.frame, 'hex');
  const inside = Buffer.from(JSON.stringify({ op: 'message', topic: '/t', data: { text: '---' } }));
  const header = Buffer.alloc(12);
  header.write('RDE2'); header.writeUInt32LE(inside.length, 4);
  const blob = Buffer.from([1, 2, 3, 4]);
  header.writeUInt32LE(blob.length, 8);
  const stream = Buffer.concat([frame, header, inside, blob]);
  const decoder = new GenericFrameDecoder();
  const frames = [];
  for (let i = 0; i < stream.length; i += 3) {
    decoder.push(stream.subarray(i, i + 3), metadata => frames.push(presentMessage(metadata.data)));
  }
  assert.equal(frames[0].note, 'keep --- this');
  assert.deepEqual(frames[1], { text: '---' });
  const bad = Buffer.alloc(12);
  bad.write('RDEB');
  assert.throws(() => new GenericFrameDecoder().push(bad, () => {}), /generic subscriber frame/);
});

function harness() {
  const calls = [], logs = [];
  const extension = { extPath: process.cwd(), env: { ROS_VERSION: '2' },
    resolvedEnv: async () => extension.env, outputChannel: { appendLine: text => logs.push(text) } };
  const childProcess = { execFile() {}, spawn(executable, args, options) {
    const child = new EventEmitter();
    child.stdout = new PassThrough();
    child.stderr = new PassThrough();
    child.stdin = new PassThrough();
    child.lines = [];
    child.stdin.on('data', data => child.lines.push(data.toString()));
    child.kill = () => { child.killed = true; return true; };
    calls.push({ executable, args, options, child });
    return child;
  } };
  const generic = load('../out/src/ros/ros2/generic-subscription', {
    '../../extension': extension, '../python': { resolveRosPython: async () => 'ros-python' },
    child_process: childProcess,
  });
  const monitor = load('../out/src/ros/ros2/topic-monitor', {
    '../../extension': extension, child_process: childProcess, './generic-subscription': generic,
    './image-subscription': {
      ImageSubscriptionManager: class { start() {} stop() {} dispose() {} has() { return false; } setRate() {} },
      PointCloudSubscriptionManager: class { start() {} stop() {} dispose() {} has() { return false; } setRate() {} },
    },
  });
  return { ...monitor, calls, logs };
}

function frame(metadata, payload = Buffer.alloc(0)) {
  const body = Buffer.from(JSON.stringify(metadata));
  const header = Buffer.alloc(12);
  header.write('RDE2');
  header.writeUInt32LE(body.length, 4);
  header.writeUInt32LE(payload.length, 8);
  return Buffer.concat([header, body, payload]);
}

const tick = () => new Promise(resolve => setImmediate(resolve));

test('one helper multiplexes topics and a failed start falls back to throttled echo', async () => {
  const h = harness();
  const manager = new h.TopicEchoManager();
  const first = [], second = [], echoed = [];
  try {
    manager.startEcho('/a', message => first.push(message.data), 'std_msgs/msg/String', 10);
    manager.startEcho('/b', message => second.push(message.data), 'geometry_msgs/msg/Twist', 10);
    await tick();
    assert.equal(h.calls.length, 1);
    assert.ok(h.calls[0].args[1].endsWith('topic_subscriber.py'));
    const child = h.calls[0].child;
    child.stdout.write(frame({ op: 'ready', protocol: 1 }));
    await tick();
    const commands = child.lines.join('');
    assert.match(commands, /"topic":"\/a"/);
    assert.match(commands, /"topic":"\/b"/);
    assert.match(commands, /"rateHz":10/);
    child.stdout.write(frame({ op: 'message', topic: '/a', data: { data: 'one---two' } }));
    child.stdout.write(frame({
      op: 'message', topic: '/b',
      data: { linear: { x: 1 }, ranges: { $blob: 0, encoding: 'f64', count: 5000, bytes: 40000 } },
    }, Buffer.alloc(8)));
    assert.deepEqual(first, [{ data: 'one---two' }]);
    assert.deepEqual(second, [{ linear: { x: 1 }, ranges: '<5000 f64 values, 40000 bytes>' }]);
    manager.setGenericRefreshRate('/a', 4);
    assert.match(child.lines.join(''), /"op":"setRate".*"rateHz":4/);
    manager.stopEcho('/b');
    assert.match(child.lines.join(''), /"op":"unsubscribe".*"topic":"\/b"/);
    assert.equal(manager.isEchoing('/a'), true);
    assert.equal(manager.isEchoing('/b'), false);

    manager.startEcho('/c', message => echoed.push(message.data), 'std_msgs/msg/Int32', 10);
    await tick();
    assert.equal(h.calls.length, 1, 'A live helper is reused');
    child.emit('close', 1);
    await tick();
    const echo = h.calls.at(-1);
    assert.equal(echo.executable, 'ros2');
    assert.deepEqual(echo.args, ['topic', 'echo', '/c', '--full-length']);
    let yaml = 'data: "line\\n---\\nin-value"\n---\n';
    for (let i = 0; i < 15; i += 1) yaml += `data: ${i}\n---\n`;
    echo.child.stdout.write(yaml);
    assert.deepEqual(echoed, [{ data: 'line\n---\nin-value' }]);
  } finally {
    manager.dispose();
  }
  assert.ok(h.calls.every(call => call.child.killed));
});
