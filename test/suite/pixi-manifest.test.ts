// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import * as assert from "assert";
import { aptRosPackages, pixiRosDependencies, rosInstallProfile } from "../../src/ros/installer/ros-packages";
import { pixiManifest, pixiPlatform } from "../../src/ros/installer/pixi";

const fullSuffixes = [
  "desktop-full", "xacro", "joint-state-publisher", "joint-state-publisher-gui",
  "ros2-control", "ros2-controllers", "ros-gz", "gz-ros2-control",
  "twist-mux", "rqt-robot-steering",
];

describe("ROS install package set", () => {
  const namedDistros = ["jazzy", "kilted", "lyrical"];

  it("installs the full robot, control, and simulation set by default", () => {
    for (const distro of namedDistros) {
      const expected = fullSuffixes.map((suffix) => `ros-${distro}-${suffix}`);
      assert.deepStrictEqual(pixiRosDependencies(distro, "win-64"), expected);
      assert.deepStrictEqual(pixiRosDependencies(distro, "osx-arm64"), expected);
      assert.deepStrictEqual(pixiRosDependencies(distro, "osx-64"), expected);
      assert.deepStrictEqual(aptRosPackages(distro, "x64"), expected);
      assert.deepStrictEqual(aptRosPackages(distro, "arm64"), expected);
      for (const manifest of [
        pixiManifest(distro, "win-64"),
        pixiManifest(distro, "osx-64", "14.0"),
        pixiManifest(distro, "osx-arm64", "15.1"),
      ]) {
        for (const name of expected) {
          assert.match(manifest, new RegExp(`^${name} = "\\*"$`, "m"));
        }
        assert.doesNotMatch(manifest, /gazebo-ros2-control/);
      }
    }
    const rollingPixi = fullSuffixes.map((suffix) => `ros2-${suffix}`);
    const rollingApt = fullSuffixes.map((suffix) => `ros-rolling-${suffix}`);
    assert.deepStrictEqual(pixiRosDependencies("rolling", "win-64"), rollingPixi);
    assert.deepStrictEqual(aptRosPackages("rolling", "arm64"), rollingApt);
    const rolling = pixiManifest("rolling", pixiPlatform("win32", "arm64"));
    assert.strictEqual(rolling, pixiManifest("rolling", "win-64"));
    assert.match(rolling, /^ros2-desktop-full = "\*"$/m);
    assert.match(rolling, /^ros2-xacro = "\*"$/m);
    assert.doesNotMatch(rolling, /ros-rolling-/);
  });

  it("omits Humble packages that are not published for that platform", () => {
    const humbleWin = pixiRosDependencies("humble", "win-64");
    assert.ok(humbleWin.includes("ros-humble-gazebo-ros2-control"));
    assert.ok(humbleWin.includes("ros-humble-ros-gz"));
    assert.ok(!humbleWin.includes("ros-humble-gz-ros2-control"));
    const humbleMac = pixiRosDependencies("humble", "osx-arm64");
    assert.ok(humbleMac.includes("ros-humble-gz-ros2-control"));
    assert.ok(humbleMac.includes("ros-humble-gazebo-ros2-control"));
    assert.ok(aptRosPackages("humble", "x64").includes("ros-humble-gazebo-ros2-control"));
    assert.ok(!aptRosPackages("humble", "arm64").includes("ros-humble-gazebo-ros2-control"));
    assert.ok(aptRosPackages("humble", "arm64").includes("ros-humble-gz-ros2-control"));
    assert.match(pixiManifest("humble", "win-64"), /ros-humble-gazebo-ros2-control/);
    assert.doesNotMatch(pixiManifest("humble", "win-64"), /gz-ros2-control/);
  });

  it("keeps a desktop profile that installs desktop and xacro", () => {
    assert.strictEqual(rosInstallProfile(undefined), "full");
    assert.strictEqual(rosInstallProfile("other"), "full");
    assert.strictEqual(rosInstallProfile("desktop"), "desktop");
    assert.deepStrictEqual(pixiRosDependencies("lyrical", "win-64", "desktop"), [
      "ros-lyrical-desktop", "ros-lyrical-xacro",
    ]);
    assert.deepStrictEqual(aptRosPackages("rolling", "arm64", "desktop"), [
      "ros-rolling-desktop", "ros-rolling-xacro",
    ]);
    const manifest = pixiManifest("jazzy", "win-64", undefined, "desktop");
    assert.match(manifest, /^ros-jazzy-desktop = "\*"$/m);
    assert.match(manifest, /^ros-jazzy-xacro = "\*"$/m);
    assert.doesNotMatch(manifest, /desktop-full|ros2-control|ros-gz/);
  });

  it("rejects distro names that are not safe in a manifest", () => {
    assert.throws(() => pixiRosDependencies("jazzy;rm", "win-64"), /Invalid ROS distribution/);
    assert.throws(() => aptRosPackages("../jazzy"), /Invalid ROS distribution/);
    assert.throws(() => pixiManifest("$(exit)", "osx-64"), /Invalid ROS distribution/);
  });
});
