// Copyright (c) Andrew Short. All rights reserved.
// Licensed under the MIT License.

import * as child_process from "child_process";
import * as os from "os";
import * as util from "util";
import * as yaml from "js-yaml";

import * as extension from "../../extension";
import { GenericSubscriptionManager } from "./generic-subscription";
import { ImageSubscriptionManager, PointCloudSubscriptionManager } from "./image-subscription";
import {
  isImageType,
  isPointCloudType,
  TopicInfo,
  TopicQoS,
  TopicMetrics,
  TopicMessage
} from "./topic-types";

const promisifiedExecFile = util.promisify(child_process.execFile);

/**
 * Get list of all topics in the ROS 2 system
 */
export async function listTopics(): Promise<TopicInfo[]> {
  try {
    const { stdout } = await promisifiedExecFile("ros2", ["topic", "list", "-t"], { env: extension.env });
    const lines = stdout.trim().split(/\r?\n/);
    
    const topics: TopicInfo[] = [];
    for (const line of lines) {
      if (line.trim().length === 0) continue;
      
      // Format: topic_name [message_type]
      const match = line.match(/^(.+?)\s+\[(.+?)\]$/);
      if (match) {
        const [, name, type] = match;
        topics.push({
          name: name.trim(),
          type: type.trim()
        });
      }
    }
    
    // Filter out ros2cli internal topics
    return topics.filter(topic => !topic.name.includes('ros2cli'));
  } catch (error) {
    const errorMessage = error instanceof Error ? error.message : String(error);
    extension.outputChannel.appendLine(`Error listing topics: ${errorMessage}`);
    throw error;
  }
}

/**
 * Get detailed information about a specific topic
 */
export async function getTopicInfo(topicName: string): Promise<TopicInfo | null> {
  try {
    const { stdout } = await promisifiedExecFile("ros2", ["topic", "info", topicName, "-v"], { env: extension.env });
    
    const info: TopicInfo = {
      name: topicName,
      type: '',
      publisherCount: 0,
      subscriberCount: 0
    };
    
    const qos: TopicQoS = {
      reliability: '',
      durability: '',
      deadline: '',
      lifespan: '',
      liveliness: '',
      livelinessLeaseDuration: ''
    };
    
    // Parse the verbose output
    const lines = stdout.split(os.EOL);
    for (const line of lines) {
      const trimmedLine = line.trim();
      
      if (trimmedLine.includes('Type:')) {
        info.type = trimmedLine.split(':')[1].trim();
      } else if (trimmedLine.includes('Publisher count:')) {
        info.publisherCount = parseInt(trimmedLine.split(':')[1].trim());
      } else if (trimmedLine.includes('Subscription count:')) {
        info.subscriberCount = parseInt(trimmedLine.split(':')[1].trim());
      } 
      // Parse QoS settings
      else if (trimmedLine.includes('Reliability:')) {
        qos.reliability = trimmedLine.split(':')[1].trim();
      } else if (trimmedLine.includes('Durability:')) {
        qos.durability = trimmedLine.split(':')[1].trim();
      } else if (trimmedLine.includes('Deadline:')) {
        qos.deadline = trimmedLine.split(':')[1].trim();
      } else if (trimmedLine.includes('Lifespan:')) {
        qos.lifespan = trimmedLine.split(':')[1].trim();
      } else if (trimmedLine.includes('Liveliness:')) {
        qos.liveliness = trimmedLine.split(':')[1].trim();
      } else if (trimmedLine.includes('Liveliness lease duration:')) {
        qos.livelinessLeaseDuration = trimmedLine.split(':')[1].trim();
      }
    }
    
    // Only add QoS if we found at least one QoS setting
    if (qos.reliability || qos.durability || qos.deadline || qos.lifespan || qos.liveliness) {
      info.qos = qos;
    }
    
    return info;
  } catch (error) {
    const errorMessage = error instanceof Error ? error.message : String(error);
    extension.outputChannel.appendLine(`Error getting topic info for ${topicName}: ${errorMessage}`);
    return null;
  }
}

/**
 * Get frequency statistics for a topic
 * Note: This uses ros2 topic hz which blocks, so use with timeout
 */
export async function getTopicFrequency(topicName: string, durationSec: number = 2): Promise<TopicMetrics | null> {
  return new Promise(resolve => {
    const process = child_process.spawn("ros2", ["topic", "hz", topicName], {
      env: extension.env,
      stdio: ["ignore", "pipe", "pipe"],
      windowsHide: true
    });
    let output = "";
    let settled = false;

    const finish = (result: TopicMetrics | null): void => {
      if (settled) {
        return;
      }
      settled = true;
      clearTimeout(timeout);
      resolve(result);
    };

    process.stdout?.on("data", (data: Buffer) => {
      output += data.toString();
    });
    process.on("error", error => {
      extension.outputChannel.appendLine(`Error getting topic frequency for ${topicName}: ${error.message}`);
      finish(null);
    });
    process.on("exit", () => finish(parseTopicFrequency(output)));

    const timeout = setTimeout(() => {
      process.kill();
      finish(parseTopicFrequency(output));
    }, durationSec * 1000);
  });
}

export function parseTopicFrequency(output: string): TopicMetrics | null {
  const averageMatch = output.match(/average rate:\s+([\d.]+)/);
  if (!averageMatch) {
    return null;
  }

  const minMatch = output.match(/min:\s+([\d.]+)/);
  const maxMatch = output.match(/max:\s+([\d.]+)/);
  return {
    averageRate: Number(averageMatch[1]),
    minRate: minMatch ? Number(minMatch[1]) : undefined,
    maxRate: maxMatch ? Number(maxMatch[1]) : undefined
  };
}

export function parseTopicEchoMessage(message: string): unknown {
  return yaml.load(message);
}

export function createTopicEchoArguments(topicName: string): string[] {
  return ["topic", "echo", topicName, "--full-length"];
}

/** Split ros2 topic echo output on a line that is exactly `---`.
 * A `---` inside a YAML string is not a document boundary. */
export function consumeEchoDocuments(buffer: string): { messages: string[]; rest: string } {
  const lines = buffer.split(/\r?\n/);
  const partial = lines.pop() ?? "";
  const messages: string[] = [];
  const current: string[] = [];
  for (const line of lines) {
    if (line === "---") {
      const text = current.join("\n");
      if (text.trim()) {
        messages.push(text);
      }
      current.length = 0;
    } else {
      current.push(line);
    }
  }
  const prefix = current.length > 0 ? current.join("\n") + "\n" : "";
  return { messages, rest: prefix + partial };
}

/**
 * Topic echo process manager
 */
export class TopicEchoManager {
  private readonly images = new ImageSubscriptionManager();
  private readonly pointClouds = new PointCloudSubscriptionManager();
  private readonly generic = new GenericSubscriptionManager();
  private activeProcesses = new Map<string, child_process.ChildProcess>();
  private messageHandlers = new Map<string, (message: TopicMessage) => void>();
  private echoTokens = new Map<string, object>();
  private echoRates = new Map<string, number>();
  private echoLast = new Map<string, number>();

  /**
   * Start echoing a topic
   */
  public startEcho(topicName: string, onMessage: (message: TopicMessage) => void, topicType = "", rateHz?: number): void {
    // Stop any existing process for this topic
    this.stopEcho(topicName);

    if (isImageType(topicType)) {
      this.images.start(topicName, topicType, onMessage, rateHz);
      return;
    }
    if (isPointCloudType(topicType)) {
      this.pointClouds.start(topicName, topicType, onMessage, rateHz);
      return;
    }

    const rate = typeof rateHz === "number" && Number.isFinite(rateHz) ? Math.min(30, Math.max(1, rateHz)) : 10;
    this.echoRates.set(topicName, rate);
    const token = {};
    this.echoTokens.set(topicName, token);
    this.generic.start(topicName, topicType, onMessage, rate, reason => {
      if (this.echoTokens.get(topicName) !== token) {
        return;
      }
      extension.outputChannel.appendLine(
        `Generic subscriber unavailable for ${topicName} (${reason}); falling back to ros2 topic echo.`);
      this.startYamlEcho(topicName, onMessage);
    });
  }

  /** ros2 topic echo fallback. Documents are split on a `---` line, then throttled. */
  private startYamlEcho(topicName: string, onMessage: (message: TopicMessage) => void): void {
    const childProcess = child_process.spawn(
      "ros2",
      createTopicEchoArguments(topicName),
      {
        env: extension.env,
        stdio: ["ignore", "pipe", "pipe"],
        windowsHide: true
      }
    );

    this.messageHandlers.set(topicName, onMessage);
    this.activeProcesses.set(topicName, childProcess);

    let buffer = "";

    childProcess.stdout?.on("data", (data: Buffer) => {
      if (this.activeProcesses.get(topicName) !== childProcess) {
        return;
      }

      buffer += data.toString();
      const consumed = consumeEchoDocuments(buffer);
      buffer = consumed.rest;

      for (const messageStr of consumed.messages) {
        try {
          const now = Date.now();
          const interval = 1000 / (this.echoRates.get(topicName) ?? 10);
          const last = this.echoLast.get(topicName) ?? 0;
          if (now - last < interval) {
            continue;
          }
          this.echoLast.set(topicName, now);
          const message: TopicMessage = {
            timestamp: now,
            data: parseTopicEchoMessage(messageStr)
          };
          if (this.activeProcesses.get(topicName) === childProcess) {
            onMessage(message);
          }
        } catch (error) {
          const errorMessage = error instanceof Error ? error.message : String(error);
          extension.outputChannel.appendLine(`Error parsing message from ${topicName}: ${errorMessage}`);
        }
      }
    });

    childProcess.stderr?.on("data", (data: Buffer) => {
      extension.outputChannel.appendLine(`Error from topic echo ${topicName}: ${data.toString()}`);
    });

    childProcess.on("error", error => {
      extension.outputChannel.appendLine(`Unable to start topic echo for ${topicName}: ${error.message}`);
      if (this.activeProcesses.get(topicName) === childProcess) {
        this.activeProcesses.delete(topicName);
        this.messageHandlers.delete(topicName);
      }
    });

    childProcess.on("exit", (code) => {
      extension.outputChannel.appendLine(`Topic echo process for ${topicName} exited with code ${code}`);
      if (this.activeProcesses.get(topicName) === childProcess) {
        this.activeProcesses.delete(topicName);
        this.messageHandlers.delete(topicName);
      }
    });
  }

  /**
   * Stop echoing a topic
   */
  public stopEcho(topicName: string): void {
    this.echoTokens.delete(topicName);
    this.echoLast.delete(topicName);
    this.images.stop(topicName);
    this.pointClouds.stop(topicName);
    this.generic.stop(topicName);
    this.stopYaml(topicName);
  }

  private stopYaml(topicName: string): void {
    const process = this.activeProcesses.get(topicName);
    if (process) {
      process.kill();
      this.activeProcesses.delete(topicName);
      this.messageHandlers.delete(topicName);
    }
  }

  /**
   * Stop all echo processes
   */
  public stopAll(): void {
    this.images.dispose();
    this.pointClouds.dispose();
    this.generic.dispose();
    this.echoTokens.clear();
    for (const topicName of [...this.activeProcesses.keys()]) {
      this.stopYaml(topicName);
    }
  }

  /**
   * Check if a topic is being echoed
   */
  public isEchoing(topicName: string): boolean {
    return this.images.has(topicName) || this.pointClouds.has(topicName)
      || this.generic.has(topicName) || this.activeProcesses.has(topicName);
  }

  public setImageRefreshRate(topicName: string, rateHz: number): void {
    this.images.setRate(topicName, rateHz);
  }

  public setPointCloudRefreshRate(topicName: string, rateHz: number): void {
    this.pointClouds.setRate(topicName, rateHz);
  }

  public setGenericRefreshRate(topicName: string, rateHz: number): void {
    if (!Number.isFinite(rateHz)) {
      return;
    }
    const rate = Math.min(30, Math.max(1, rateHz));
    this.echoRates.set(topicName, rate);
    this.generic.setRate(topicName, rate);
  }

  /**
   * Dispose all resources
   */
  public dispose(): void {
    this.stopAll();
  }
}
