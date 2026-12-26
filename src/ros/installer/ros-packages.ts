// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

/**
 * Packages installed by ROS2: Install ROS 2.
 *
 * `full` is the default. It installs `desktop_full` (perception, simulation, and,
 * where that variant includes it, ros_gz) plus the robot-description and control
 * packages desktop_full does not pull in. `desktop` is the smaller opt-in:
 * the desktop metapackage and xacro.
 *
 * Availability was checked on 2026-12-14. Pixi names were confirmed with
 * `pixi search` on https://prefix.dev/robostack-<distro> for win-64, osx-64,
 * osx-arm64, linux-64, and linux-aarch64. Apt names were confirmed from the
 * package pools at packages.ros.org for amd64 and arm64. A package is omitted
 * where that check found no build, because a missing dependency fails the solve.
 *
 * Gaps:
 * - Humble has no `gz_ros2_control` build for RoboStack win-64 (`ros2-gz-ros2-control`
 *   is absent). That platform gets `gazebo_ros2_control` instead. Humble's
 *   `ros_gz` metapackage on win-64 depends on the bridge and image packages,
 *   not on `ros_gz_sim`, which is also unpublished there.
 * - `gazebo_ros2_control` is Humble-only. Jazzy and newer publish `gz_ros2_control`.
 *   The Humble amd64 deb exists; the arm64 deb does not, so Jetson omits it and
 *   keeps `gz_ros2_control`, which does have an arm64 deb.
 * - `ign_ros2_control` on Humble win-64 is a shim with no implementation
 *   dependencies, so it is not installed.
 * - Navigation, MoveIt, and SLAM stacks are not part of this set. Several are
 *   missing on Rolling, and they are not required to bring up a description,
 *   a controller, or a simulator.
 */

export type RosInstallProfile = "full" | "desktop";

export interface RosPackageSpec {
  /** Hyphenated name after `ros-<distro>-` or Rolling's `ros2-`. */
  suffix: string;
  reason: string;
}

const DESKTOP_PACKAGES: readonly RosPackageSpec[] = [
  {
    suffix: "desktop",
    reason: "Lean ROS desktop metapackage: base, RViz, rqt, and tutorials.",
  },
  {
    suffix: "xacro",
    reason: "Desktop does not depend on xacro, which .urdf.xacro descriptions and many launch files execute.",
  },
];

const FULL_PACKAGES: readonly RosPackageSpec[] = [
  {
    suffix: "desktop-full",
    reason: "Official batteries-included variant: desktop plus perception and simulation, including ros_gz where that variant ships it.",
  },
  {
    suffix: "xacro",
    reason: "desktop_full does not depend on xacro.",
  },
  {
    suffix: "joint-state-publisher",
    reason: "Publishes joint states for robot descriptions. Not in desktop or desktop_full.",
  },
  {
    suffix: "joint-state-publisher-gui",
    reason: "Slider GUI used to pose a robot when no controller is running.",
  },
  {
    suffix: "ros2-control",
    reason: "Controller manager and hardware interfaces. Not in desktop_full.",
  },
  {
    suffix: "ros2-controllers",
    reason: "Standard controllers (joint trajectory, diff drive, joint state broadcaster).",
  },
  {
    suffix: "ros-gz",
    reason: "Gazebo (gz) bridge, simulation, and image transport. Explicit so Humble, whose simulation variant is thinner, still gets the bridge.",
  },
  {
    suffix: "gz-ros2-control",
    reason: "ros2_control hardware plugin for gz-sim. Not part of ros_gz or desktop_full.",
  },
  {
    suffix: "gazebo-ros2-control",
    reason: "Humble ros2_control plugin for Gazebo Classic. The only control plugin published for Humble on RoboStack win-64.",
  },
  {
    suffix: "twist-mux",
    reason: "Multiplexes cmd_vel from teleop and autonomy. Common bringup launch files require it, and desktop_full does not depend on it.",
  },
  {
    suffix: "rqt-robot-steering",
    reason: "GUI for driving a robot without a joystick. It is not part of rqt_common_plugins.",
  },
];

export function rosInstallProfile(value: unknown): RosInstallProfile {
  return value === "desktop" ? "desktop" : "full";
}

function assertDistro(distro: string): void {
  if (!/^[a-z]+$/.test(distro)) {
    throw new Error("Invalid ROS distribution");
  }
}

/** True when this spec is published for the requested install target. */
export function rosPackageAvailable(
  spec: RosPackageSpec,
  distro: string,
  target: { kind: "pixi"; platform: string } | { kind: "apt"; arch: string },
): boolean {
  if (spec.suffix === "gazebo-ros2-control") {
    if (distro !== "humble") {
      return false;
    }
    if (target.kind === "apt" && (target.arch === "arm64" || target.arch === "aarch64")) {
      return false;
    }
    return true;
  }
  if (spec.suffix === "gz-ros2-control" && distro === "humble" &&
      target.kind === "pixi" && target.platform === "win-64") {
    return false;
  }
  return true;
}

export function selectedRosPackages(
  distro: string,
  target: { kind: "pixi"; platform: string } | { kind: "apt"; arch: string },
  profile: RosInstallProfile = "full",
): RosPackageSpec[] {
  assertDistro(distro);
  const specs = profile === "desktop" ? DESKTOP_PACKAGES : FULL_PACKAGES;
  return specs.filter((spec) => rosPackageAvailable(spec, distro, target));
}

/** RoboStack name. Rolling uses channel-scoped `ros2-*` names. */
export function condaRosPackage(distro: string, suffix: string): string {
  assertDistro(distro);
  return distro === "rolling" ? `ros2-${suffix}` : `ros-${distro}-${suffix}`;
}

/** Ubuntu package name, including Rolling (`ros-rolling-*`). */
export function aptRosPackage(distro: string, suffix: string): string {
  assertDistro(distro);
  return `ros-${distro}-${suffix}`;
}

export function pixiRosDependencies(
  distro: string,
  platform: string,
  profile: RosInstallProfile = "full",
): string[] {
  return selectedRosPackages(distro, { kind: "pixi", platform }, profile)
    .map((spec) => condaRosPackage(distro, spec.suffix));
}

export function aptRosPackages(
  distro: string,
  arch = "x64",
  profile: RosInstallProfile = "full",
): string[] {
  return selectedRosPackages(distro, { kind: "apt", arch }, profile)
    .map((spec) => aptRosPackage(distro, spec.suffix));
}
