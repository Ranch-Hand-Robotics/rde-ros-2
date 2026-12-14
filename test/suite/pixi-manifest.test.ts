// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import * as assert from "assert";
import { aptRosPackages } from "../../src/ros/installer/install-preflight";
import { pixiManifest, pixiPlatform, pixiRosDependencies } from "../../src/ros/installer/pixi";

describe("ROS install package set", () => {
  const namedDistros = ["humble", "jazzy", "kilted", "lyrical"];

  it("installs xacro with desktop for every Pixi distro and host", () => {
    for (const distro of namedDistros) {
      assert.deepStrictEqual(pixiRosDependencies(distro), [
        `ros-${distro}-desktop`, `ros-${distro}-xacro`,
      ]);
      const windows = pixiManifest(distro, "win-64");
      const intelMac = pixiManifest(distro, "osx-64", "14.0");
      const appleSilicon = pixiManifest(distro, "osx-arm64", "15.1");
      for (const manifest of [windows, intelMac, appleSilicon]) {
        assert.match(manifest, new RegExp(`^ros-${distro}-desktop = "\\*"$`, "m"));
        assert.match(manifest, new RegExp(`^ros-${distro}-xacro = "\\*"$`, "m"));
      }
    }
    assert.deepStrictEqual(pixiRosDependencies("rolling"), ["ros2-desktop", "ros2-xacro"]);
    const rolling = pixiManifest("rolling", pixiPlatform("win32", "arm64"));
    assert.strictEqual(rolling, pixiManifest("rolling", "win-64"));
    assert.match(rolling, /^ros2-desktop = "\*"$/m);
    assert.match(rolling, /^ros2-xacro = "\*"$/m);
    assert.doesNotMatch(rolling, /ros-rolling-/);
    assert.throws(() => pixiRosDependencies("jazzy;rm"), /Invalid ROS distribution/);
  });

  it("installs the apt xacro package beside desktop, including Rolling", () => {
    for (const distro of [...namedDistros, "rolling"]) {
      assert.deepStrictEqual(aptRosPackages(distro), [
        `ros-${distro}-desktop`, `ros-${distro}-xacro`,
      ]);
    }
    assert.throws(() => aptRosPackages("../jazzy"), /Invalid ROS distribution/);
  });
});
