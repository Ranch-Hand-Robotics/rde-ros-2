// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import * as vscode from "vscode";
import * as path from "path";
import { spawn } from "child_process";

const ignoredDirectories = new Set([
  ".git", ".venv", "venv", ".env", "env", "__pycache__",
  "build", "builds", "log", "logs", "install", "installs", "node_modules"
]);
const maxFiles = 5000;
const maxFileBytes = 1024 * 1024;

export function isDiscoveryPathExcluded(uri: vscode.Uri): boolean {
  const folder = vscode.workspace.getWorkspaceFolder(uri);
  if (!folder) {
    return true;
  }
  if (path.relative(folder.uri.fsPath, uri.fsPath).split(/[\\/]/)
      .some(part => ignoredDirectories.has(part))) {
    return true;
  }
  const excluded = vscode.workspace.getConfiguration("ROS2", folder.uri)
    .get<string[]>("testExcludeFolders", []);
  return excluded.some(value => {
    const resolved = path.resolve(folder.uri.fsPath,
      value.replace(/\$\{workspaceFolder\}/g, folder.uri.fsPath));
    const relative = path.relative(resolved, uri.fsPath);
    return relative === "" || (!relative.startsWith(`..${path.sep}`) &&
      relative !== ".." && !path.isAbsolute(relative));
  });
}

export function checkDiscoveryCancellation(token: vscode.CancellationToken): void {
  if (token.isCancellationRequested) {
    throw new Error("Test discovery cancelled or exceeded its 10 second time limit");
  }
}

// Some workspace providers do not promptly honour cancellation.
export async function cancellableDiscovery<T>(
  operation: PromiseLike<T>, token: vscode.CancellationToken
): Promise<T> {
  checkDiscoveryCancellation(token);
  let subscription: vscode.Disposable;
  try {
    return await Promise.race([
      operation,
      new Promise<never>((_, reject) => {
        subscription = token.onCancellationRequested(() =>
          reject(new Error("Test discovery cancelled or exceeded its 10 second time limit")));
      })
    ]);
  } finally {
    subscription?.dispose();
  }
}

export async function filterGitIgnoredFiles(
  files: vscode.Uri[], token: vscode.CancellationToken
): Promise<vscode.Uri[]> {
  const result: vscode.Uri[] = [];
  for (const folder of vscode.workspace.workspaceFolders || []) {
    checkDiscoveryCancellation(token);
    const candidates = files.filter(uri =>
      vscode.workspace.getWorkspaceFolder(uri)?.uri.toString() === folder.uri.toString());
    if (!candidates.length) {
      continue;
    }
    const ignored = await cancellableDiscovery(new Promise<Set<string>>((resolve, reject) => {
      const child = spawn("git", ["check-ignore", "--stdin", "-z"], {
        cwd: folder.uri.fsPath, windowsHide: true, stdio: ["pipe", "pipe", "ignore"]
      });
      let output = "";
      const timer = setTimeout(() => {
        child.kill();
        reject(new Error("Git ignore lookup exceeded its 5 second time limit"));
      }, 5000);
      const cancellation = token.onCancellationRequested(() => child.kill());
      const cleanup = () => {
        clearTimeout(timer);
        cancellation.dispose();
      };
      child.stdout.setEncoding("utf8");
      child.stdout.on("data", data => {
        output += data.toString();
        if (Buffer.byteLength(output) > 4 * 1024 * 1024) {
          child.kill();
          reject(new Error("Git ignore lookup returned too much data"));
        }
      });
      child.on("error", error => {
        cleanup();
        // Git is optional; default and configured exclusions still apply.
        if ((error as NodeJS.ErrnoException).code === "ENOENT") {
          resolve(new Set());
        } else {
          reject(error);
        }
      });
      child.stdin.on("error", () => { /* Git can exit before consuming stdin outside a repository. */ });
      child.on("close", code => {
        cleanup();
        if (code === 0 || code === 1 || code === 128) {
          resolve(new Set(output.split("\0").filter(Boolean).map(value => path.normalize(value))));
        } else {
          reject(new Error(`Git ignore lookup failed (${code})`));
        }
      });
      child.stdin.end(candidates.map(uri =>
        path.relative(folder.uri.fsPath, uri.fsPath).split(path.sep).join("/") + "\0").join(""));
    }), token);
    checkDiscoveryCancellation(token);
    result.push(...candidates.filter(uri =>
      !ignored.has(path.normalize(path.relative(folder.uri.fsPath, uri.fsPath)))));
  }
  return result;
}

export async function findDiscoveryFiles(
  pattern: string, token: vscode.CancellationToken
): Promise<vscode.Uri[]> {
  const result: vscode.Uri[] = [];
  for (const folder of vscode.workspace.workspaceFolders || []) {
    checkDiscoveryCancellation(token);
    if (isDiscoveryPathExcluded(folder.uri)) {
      continue;
    }
    const excludes = [...ignoredDirectories].map(name => `**/${name}/**`);
    const fileExcludes = vscode.workspace.getConfiguration("files", folder.uri)
      .get<Record<string, boolean | { when: string }>>("exclude", {});
    for (const section of ["files", "search"]) {
      const configured = vscode.workspace.getConfiguration(section, folder.uri)
        .get<Record<string, boolean | { when: string }>>("exclude", {});
      excludes.push(...Object.keys(configured).filter(key => configured[key] === true));
    }
    const custom = vscode.workspace.getConfiguration("ROS2", folder.uri)
      .get<string[]>("testExcludeFolders", []);
    for (const value of custom) {
      const resolved = path.resolve(folder.uri.fsPath,
        value.replace(/\$\{workspaceFolder\}/g, folder.uri.fsPath));
      const relative = path.relative(folder.uri.fsPath, resolved);
      if (relative && relative !== ".." && !relative.startsWith(`..${path.sep}`) &&
          !path.isAbsolute(relative)) {
        const escaped = relative.split(path.sep).join("/")
          .replace(/[[\]{}*?]/g, character => `[${character}]`);
        excludes.push(`${escaped}/**`);
      }
    }
    let files = await cancellableDiscovery(vscode.workspace.findFiles(
      new vscode.RelativePattern(folder, pattern), `{${excludes.join(",")}}`,
      maxFiles + 1, token
    ), token);
    checkDiscoveryCancellation(token);
    if (result.length + files.length > maxFiles) {
      throw new Error("Test discovery exceeded its 5000 file limit; narrow ROS2.testExcludeFolders");
    }
    // Let VS Code evaluate sibling-dependent files.exclude rules, but only
    // search the bounded candidate list already pruned above.
    if (files.length && Object.values(fileExcludes).some(value => typeof value === "object")) {
      const candidates = files.map(uri => path.relative(folder.uri.fsPath, uri.fsPath)
        .split(path.sep).join("/").replace(/[[\]{}*?,]/g, character => `[${character}]`));
      files = await cancellableDiscovery(vscode.workspace.findFiles(
        new vscode.RelativePattern(folder, `{${candidates.join(",")}}`),
        undefined, maxFiles + 1, token
      ), token);
      checkDiscoveryCancellation(token);
    }
    result.push(...files.filter(uri => !isDiscoveryPathExcluded(uri)));
  }
  return filterGitIgnoredFiles(result, token);
}

export async function readDiscoveryFile(
  uri: vscode.Uri, token: vscode.CancellationToken
): Promise<string | undefined> {
  const stat = await cancellableDiscovery(vscode.workspace.fs.stat(uri), token);
  checkDiscoveryCancellation(token);
  if (stat.size > maxFileBytes) {
    return undefined;
  }
  const content = await cancellableDiscovery(vscode.workspace.fs.readFile(uri), token);
  checkDiscoveryCancellation(token);
  return content.byteLength <= maxFileBytes ? Buffer.from(content).toString("utf8") : undefined;
}
