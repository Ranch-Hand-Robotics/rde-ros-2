import * as assert from "assert";
import { promises as fs } from "fs";
import * as os from "os";
import * as path from "path";
import * as vscode from "vscode";
import { watchWorkspaceInstall } from "../../src/ros/workspace-install-watcher";

describe("Workspace install filesystem watching", () => {
  it("detects a terminal's first build and subsequent interfaces with real VS Code watchers", async () => {
    const directory = await fs.mkdtemp(path.join(os.tmpdir(), "rde-install-watcher-"));
    const uri = vscode.Uri.file(directory);
    const foldersDescriptor = Object.getOwnPropertyDescriptor(vscode.workspace, "workspaceFolders")!;
    const errors: unknown[] = [];
    let watcher: vscode.Disposable | undefined;
    let changed: (() => void) | undefined;
    const waitForRefresh = (): Promise<void> => new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error("Install changes were not detected")), 10000);
      changed = () => { clearTimeout(timer); resolve(); };
    });
    try {
      Object.defineProperty(vscode.workspace, "workspaceFolders", {
        configurable: true, value: [{ uri, name: "install watcher fixture", index: 0 }],
      });
      watcher = watchWorkspaceInstall(async () => { changed?.(); }, error => errors.push(error), 50);
      // Allow the extension host to register its recursive filesystem watcher.
      await new Promise(resolve => setTimeout(resolve, 500));
      const firstBuild = waitForRefresh();
      await fs.mkdir(path.join(directory, "install"));
      await firstBuild;
      const newInterface = waitForRefresh();
      await fs.mkdir(path.join(directory, "install", "new_interfaces"));
      await fs.writeFile(path.join(directory, "install", "new_interfaces", "package.dsv"), "");
      await newInterface;
      assert.deepStrictEqual(errors, []);
    } finally {
      watcher?.dispose();
      Object.defineProperty(vscode.workspace, "workspaceFolders", foldersDescriptor);
      await fs.rm(directory, { recursive: true, force: true });
    }
  });
});
