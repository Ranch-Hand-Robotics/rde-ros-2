# Copyright (c) Ranch Hand Robotics. All rights reserved.
# Licensed under the MIT License.

"""One rclpy process that monitors many generic topics.

Stdout is a sequence of RDE2 frames (see topic_codec). Stderr is diagnostics.
Stdin is line-delimited JSON:

  {"op":"subscribe","topic":"/chatter","type":"std_msgs/msg/String","rateHz":10}
  {"op":"unsubscribe","topic":"/chatter"}
  {"op":"setRate","topic":"/chatter","rateHz":5}
  {"op":"shutdown"}

QoS is taken from the publishers on the topic. A best-effort or volatile
publisher forces the compatible (looser) policy. Transient-local is used only
when every publisher offers it, so latched messages are delivered. The sensor
data profile is used only for sensor types whose matched QoS is already
best-effort and volatile. Messages are throttled before they are serialized.
Small messages are JSON. Primitive arrays at least 4096 elements long are sent
as raw payload blobs instead of expanded arrays.
"""

import json
import os
import queue
import sys
import threading
import time

from topic_codec import clamp_rate, encode_message, select_qos, write_frame


def qos_profile_from_selection(selection):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    if selection.get("sensor_profile"):
        return qos_profile_sensor_data
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=int(selection["depth"]),
        reliability=(ReliabilityPolicy.RELIABLE if selection["reliability"] == "reliable"
                     else ReliabilityPolicy.BEST_EFFORT),
        durability=(DurabilityPolicy.TRANSIENT_LOCAL if selection["durability"] == "transient_local"
                    else DurabilityPolicy.VOLATILE),
    )


def publisher_qos(node, topic):
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
    snapshots = []
    for info in node.get_publishers_info_by_topic(topic):
        profile = info.qos_profile
        snapshots.append({
            "reliability": "best_effort" if profile.reliability == ReliabilityPolicy.BEST_EFFORT else "reliable",
            "durability": "transient_local" if profile.durability == DurabilityPolicy.TRANSIENT_LOCAL else "volatile",
            "depth": int(getattr(profile, "depth", 1) or 1),
        })
    return snapshots


class Subscription:
    def __init__(self, node, output, topic, message_type, rate):
        self.node = node
        self.output = output
        self.topic = topic
        self.message_type = message_type
        self.rate = clamp_rate(rate)
        self.next_time = 0.0
        self.cls = None
        self.subscription = None
        self.selection = None
        self.discover_until = time.monotonic() + 1.5
        self.settled = False

    def set_rate(self, rate):
        self.rate = clamp_rate(rate)

    def close(self):
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
            self.subscription = None

    def poll(self):
        if self.settled:
            return
        publishers = publisher_qos(self.node, self.topic)
        if not publishers and self.subscription is None and time.monotonic() < self.discover_until:
            return
        selection = select_qos(publishers, self.message_type)
        if self.subscription is not None and selection == self.selection:
            if publishers:
                self.settled = True
            return
        self._listen(selection, bool(publishers))

    def _listen(self, selection, publishers_seen):
        if self.cls is None:
            from rosidl_runtime_py.utilities import get_message
            self.cls = get_message(self.message_type)
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
        self.selection = selection
        self.subscription = self.node.create_subscription(
            self.cls, self.topic, self._on_message, qos_profile_from_selection(selection))
        if publishers_seen:
            self.settled = True
        write_frame(self.output, {"op": "subscribed", "topic": self.topic, "qos": selection})

    def _on_message(self, message):
        now = time.monotonic()
        if now < self.next_time:
            return
        self.next_time = now + 1.0 / self.rate
        try:
            metadata, payload = encode_message(self.topic, message)
            write_frame(self.output, metadata, payload)
        except Exception as exc:
            print(f"Preview failed: {type(exc).__name__}", file=sys.stderr)


def read_controls(commands):
    try:
        while True:
            line = sys.stdin.readline(65536)
            if not line:
                commands.put({"op": "shutdown"})
                return
            try:
                commands.put(json.loads(line))
            except (json.JSONDecodeError, ValueError):
                print("Ignored invalid topic control", file=sys.stderr)
    except Exception as exc:
        print(f"Topic control pipe failed: {type(exc).__name__}", file=sys.stderr)
        commands.put({"op": "shutdown"})


def main():
    output = sys.stdout.buffer
    sys.stdout = sys.stderr
    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
    except Exception as exc:
        print(f"Unable to start topic subscriber: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1

    rclpy.init()
    node = Node("_rde_topics_" + str(os.getpid()))
    commands = queue.Queue()
    threading.Thread(target=read_controls, args=(commands,), daemon=True).start()
    subscriptions = {}
    try:
        write_frame(output, {"op": "ready", "protocol": 1})
        while rclpy.ok():
            while True:
                try:
                    command = commands.get_nowait()
                except queue.Empty:
                    break
                op = command.get("op") if isinstance(command, dict) else None
                topic = command.get("topic") if isinstance(command, dict) else None
                if op == "shutdown":
                    return 0
                if op == "subscribe" and isinstance(topic, str) and isinstance(command.get("type"), str):
                    current = subscriptions.pop(topic, None)
                    if current is not None:
                        current.close()
                    subscription = Subscription(node, output, topic, command["type"], command.get("rateHz"))
                    subscriptions[topic] = subscription
                    try:
                        subscription.poll()
                    except Exception as exc:
                        print(f"Subscribe failed: {type(exc).__name__}", file=sys.stderr)
                        subscriptions.pop(topic, None)
                        subscription.close()
                        write_frame(output, {"op": "error", "topic": topic, "message": "Could not subscribe"})
                elif op == "unsubscribe" and isinstance(topic, str):
                    current = subscriptions.pop(topic, None)
                    if current is not None:
                        current.close()
                elif op == "setRate" and isinstance(topic, str):
                    current = subscriptions.get(topic)
                    if current is not None:
                        current.set_rate(command.get("rateHz"))
            rclpy.spin_once(node, timeout_sec=0.1)
            for subscription in list(subscriptions.values()):
                try:
                    subscription.poll()
                except Exception as exc:
                    print(f"Subscribe failed: {type(exc).__name__}", file=sys.stderr)
                    subscriptions.pop(subscription.topic, None)
                    subscription.close()
                    write_frame(output, {"op": "error", "topic": subscription.topic, "message": "Could not subscribe"})
    except (KeyboardInterrupt, ExternalShutdownException, BrokenPipeError):
        return 0
    finally:
        for subscription in subscriptions.values():
            subscription.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
