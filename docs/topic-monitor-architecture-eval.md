# Topic monitor: raw CDR, and where C++ would actually help

Decision: keep a Python subscriber, switch it to raw CDR bytes, and carry those bytes in one `postMessage` of an `ArrayBuffer`. Decode and draw in the webview. Do not ship a C++ binary, and do not make a localhost WebSocket the data path.

The subscriber, whether `rclcpp` `GenericSubscription` or `rclpy` with `raw=True`, only has to move the middleware's serialized buffer. It must not turn that buffer into JSON, YAML, base64, or a JavaScript object. Pretty-printing one message is a separate click, not a per-frame step.

PR #404 already removed `ros2 topic echo` and base64 for images. It still has Python build a JSON document or a text summary before the webview builds DOM. That conversion is the remaining tax. A faster language on the subscriber does not remove it.

## The pipeline

```
DDS publisher
  -> rclpy raw=True   or   rclcpp GenericSubscription
  -> opaque CDR bytes, unchanged
  -> extension host postMessage(ArrayBuffer)
  -> webview: WASM finds the payload slice, WebGL/WebGPU draws it
```

Both client libraries still load the message typesupport from the sourced ROS install. [Humble `create_subscription(..., raw=True)`](https://github.com/ros2/rclpy/blob/humble/rclpy/rclpy/node.py) delivers `bytes` and does not deserialize. [`GenericSubscription`](https://docs.ros.org/en/ros2_packages/iron/api/rclcpp/generated/program_listing_file_include_rclcpp_create_generic_subscription.hpp.html) does the same with `rclcpp::SerializedMessage`, and it also loads `rosidl_typesupport_cpp` for that type. A custom message works only when that package is on the library path. A standalone binary that understands every workspace message without the user's install is not a real option.

The bytes are the RMW serialization. For Fast DDS and Cyclone that is CDR plus the 4-byte encapsulation header. A decoder has to skip that header. Do not run `deserialize_message` or `rmw_deserialize` on the hot path.

## Subscriber: Python raw vs a C++ binary

Same bytes, same QoS, same socket or pipe after the callback. The difference is the copy into the callback and everything required to ship the process.

| | Python `raw=True` | C++ `GenericSubscription` |
|---|---|---|
| Per-message work | One copy into a `bytes` object, under the GIL | One memcpy, or `send()` from the serialized buffer |
| Large-frame cost | Memory bandwidth. A 6 MB frame is about 1–3 ms | The same memcpy, usually under 1 ms, no GIL |
| QoS | `get_publishers_info_by_topic`, then one subscription. Already how the Python helper matches reliable and transient-local publishers | The same rcl API |
| Startup | `rclpy` import, typically a few hundred milliseconds to about 1.5 s, once per process | Milliseconds after the process is built |
| What you ship | One script inside the VSIX. Humble and newer | A binary per distro and CPU, or a compiler on the user's machine |
| Custom messages | Work if that Python env can import the type | Work if that env's typesupport library loads |

At the preview rates already chosen (10 Hz generic, 30 Hz images, 5 Hz clouds), Python's extra copy is smaller than the later copy into the webview. It becomes visible only if you try to pass full-rate multi-megabyte frames (30 Hz of 1080p is about 180 MB/s). That rate is also unpleasant over Remote SSH, which is the case that cannot use a local shortcut.

### Why a shipped C++ binary is the expensive part

Dynamic link against the user's sourced prefix (`/opt/ros/$ROS_DISTRO`, a RoboStack/pixi env, or a from-source install). Do not statically link Fast DDS or Cyclone. A dynamically linked helper is about a megabyte and does nothing without that exact distro's `librclcpp`, `librmw`, and message libraries.

Cells if you prebuild: Humble, Jazzy, Kilted, Rolling, times Linux x64, Linux arm64, Windows x64, and macOS arm64. That is 16 artifacts, and Rolling moves. ROS patch releases can break the C++ ABI. Rebuilding and re-signing on every sync is a standing cost. Windows SmartScreen and macOS Gatekeeper will warn on an unsigned spawned binary, so each of those artifacts wants a signing certificate and a notarization step.

Building on first use with colcon avoids the matrix and needs a compiler, the ROS dev packages, and a long first subscribe. On a stock Windows install that compiler often is not there.

[`foxglove_bridge`](https://index.ros.org/p/foxglove_bridge/) is already this C++ program. It subscribes natively and sends CDR in a binary WebSocket frame (`0x01`, then subscription id, timestamp, and payload) ([protocol](https://github.com/foxglove/ws-protocol/blob/main/docs/spec.md)). `sudo apt install ros-$ROS_DISTRO-foxglove-bridge` exists for supported distros and Rolling. Foxglove's own docs say distros older than Humble need a source build. Apt packages lag the upstream repo. There is no equivalent first-class Windows or macOS apt package. If a C++ subscriber is ever justified, launch that package. Do not write or bundle another one.

## How the bytes reach the webview

The webview is a local page, including when the workspace is remote ([remote extensions](https://code.visualstudio.com/api/advanced-topics/remote-extensions)). `localhost` inside it is the UI machine, not the machine where ROS is running.

| Transport | Copies of the CDR buffer | Remote SSH, WSL, dev container, Codespaces |
|---|---|---|
| WebSocket from the webview to `127.0.0.1` | One, on a local desktop | Broken. The socket would open on the laptop. [`asExternalUri`](https://code.visualstudio.com/api/advanced-topics/remote-extensions) forwards `http` and `https` only. WebSocket port mapping does not follow redirects ([vscode#74085](https://github.com/microsoft/vscode/issues/74085)) |
| Shared memory or a named pipe | Cannot enter the webview sandbox | Cannot cross the remote boundary either |
| `postMessage` of an `ArrayBuffer` | One structured copy. A transfer list can drop an extra local copy. Remote cannot truly transfer; VS Code copies ([vscode#115807](https://github.com/microsoft/vscode/issues/115807)) | Works. The extension host is already on the ROS machine |

Current webview CSP is `default-src 'none'` with a script nonce. A direct socket would also need an explicit `connect-src`. That is a local-only optimization, and it means two transports forever.

Use `postMessage` as the only data path. One message per frame, body is the CDR bytes plus a few integers (topic id, length). No JSON envelope around the payload. Control (subscribe, rate, pause) can stay small JSON on the same channel; it is not the hot path.

## WASM and the GPU, without building a JavaScript object

[`@foxglove/rosmsg2-serialization`](https://github.com/foxglove/rosmsg2-serialization) `MessageReader.readMessage` fully deserializes into plain objects and typed arrays. It is the right library for an on-demand "show me this message" action. It is the wrong hot path, because that deserialization is the JS-object conversion this design is trying to delete.

For `sensor_msgs/Image`, `CompressedImage`, `PointCloud2`, `LaserScan`, and `OccupancyGrid`, CDR is a short header plus one primitive array. A walker only has to skip the encapsulation header and return a pointer and length into the existing `ArrayBuffer`. That is microseconds in JavaScript. The previous point-field benchmark is the case where WASM earns its place: 200k xyz+rgb points took 7.0 ms in a JS `DataView` loop and 0.67 ms in WASM. Have that kernel write a packed GPU buffer, or skip it and let a vertex shader read the point step from the raw bytes.

Rendering:

- WebGL2 is available in the Electron webview and is the image path. `texImage2D` of the payload view, with a shader for Bayer, YUV, and 16UC1. That removes the ~6.7 ms 1080p JavaScript swizzle measured against PR #404, and the base64 hop that PR already deleted (about 4–11 ms).
- WebGPU is already how PointCloud2 is drawn. Keep it, and keep the existing fallback when the device is missing. Do not require it for images.
- A worker plus `OffscreenCanvas` can run the WASM walk off the UI thread. Workers in a webview must be loaded from a `blob:` or `data:` URL ([webview API](https://code.visualstudio.com/api/extension-guides/webview)). `OffscreenCanvas` cannot be posted to the extension host ([vscode#115807](https://github.com/microsoft/vscode/issues/115807)).
- `SharedArrayBuffer` needs cross-origin isolation. Desktop VS Code only does that with `--enable-coi`; it is not the default ([vscode#116715](https://github.com/microsoft/vscode/issues/116715)). Do not depend on it.

Type descriptions are not needed per frame. Humble has `ros2 interface show` against the sourced install and does not have `GetTypeDescription`. That service and RIHS hashes arrived in Iron ([Iron release notes](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Releases/Release-Iron-Irwini.rst)). Fetch the definition once per type. Cache the field offsets. Humble stays on `ros2 interface show`.

## What PR #404 already bought

Measured without a live DDS graph, same machine as the implementation:

| Workload | Echo / YAML path | PR #404 |
|---|---:|---:|
| LaserScan, 1081 floats | 8.3 ms YAML | 0.18 ms from an `array.array` |
| OccupancyGrid, 160k cells | 1138 ms YAML | 0.012 ms from an `array.array`, then a text summary |
| Pretty-print 100 scans every message | 5.9 ms plus a full DOM rebuild | one card per frame |
| 1080p rgb8 | ~10 ms JS swizzle plus base64 | ~6.7 ms JS swizzle, no base64 |

The next large drop is the 6.7 ms swizzle and any Python work that still builds a JSON value. Moving the subscriber to C++ does not show up in this table.

## Staged path

1. Python subscriber, `raw=True`, one process, QoS matching as it works today. Each preview frame is one `ArrayBuffer` `postMessage`. Delete JSON and summaries from that path. Keep `ros2 topic echo` as the fallback if `rclpy` will not start.
2. In the webview, slice the CDR payload and draw it. WebGL2 shaders for images and grids. The existing WebGPU cloud path, fed from the raw point buffer. WASM only for the point-field pack if a shader cannot see the layout. Text decode of a single message stays behind an expand action.
3. Stop, unless a profile on a real robot shows the Python `bytes` copy or the GIL at the rate you care about. The upgrade is `ros-$ROS_DISTRO-foxglove-bridge` from apt, with the extension host forwarding the binary WebSocket frames. Still one `postMessage` into the webview. No custom binary, no VSIX matrix, no Windows or macOS signing story.

Do not add a direct WebSocket beside `postMessage`. It only deletes the host copy on a local desktop, and it fails for the remote layouts this extension already supports.
