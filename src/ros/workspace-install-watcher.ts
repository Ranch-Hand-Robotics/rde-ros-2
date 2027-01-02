import * as path from "path";
import * as vscode from "vscode";
import { isROSBuildTask } from "../build-tool/build-tool";

/**
 * Watch the install tree independently of environment-dependent providers.
 * Terminal builds have no task event, so debounce their filesystem updates too.
 */
export function watchWorkspaceInstall(
  refresh: () => Promise<void>, reportError: (error: unknown) => void, delayMs = 1000,
): vscode.Disposable {
  let timer: NodeJS.Timeout | undefined;
  let pending = false;
  let running = false;
  let disposed = false;
  const builds = new Set<vscode.TaskExecution>();
  let watchers: vscode.FileSystemWatcher[] = [];

  const schedule = (): void => {
    if (disposed) { return; }
    pending = true;
    if (timer) { clearTimeout(timer); }
    timer = setTimeout(() => { void run(); }, delayMs);
  };
  const run = async (): Promise<void> => {
    timer = undefined;
    if (disposed || running || builds.size || !pending) { return; }
    pending = false;
    running = true;
    try {
      await refresh();
    } catch (error) {
      reportError(error);
    } finally {
      running = false;
      if (pending && !disposed) { schedule(); }
    }
  };
  const watchFolders = (): void => {
    watchers.forEach(watcher => watcher.dispose());
    watchers = (vscode.workspace.workspaceFolders ?? []).map(folder => {
      const watcher = vscode.workspace.createFileSystemWatcher(
        new vscode.RelativePattern(folder, "{install,install/**}"),
      );
      // Also catches a first build creating the install directory itself.
      const changed = (uri: vscode.Uri): void => {
        const relative = path.relative(folder.uri.fsPath, uri.fsPath);
        if (relative === "install" || relative.startsWith(`install${path.sep}`)) { schedule(); }
      };
      watcher.onDidCreate(changed);
      watcher.onDidChange(changed);
      watcher.onDidDelete(changed);
      return watcher;
    });
  };
  watchFolders();
  const subscriptions = [
    vscode.workspace.onDidChangeWorkspaceFolders(() => { watchFolders(); schedule(); }),
    vscode.tasks.onDidStartTask(event => {
      if (isROSBuildTask(event.execution.task)) { builds.add(event.execution); }
    }),
    vscode.tasks.onDidEndTaskProcess(event => {
      if (!isROSBuildTask(event.execution.task)) { return; }
      builds.delete(event.execution);
      if (event.exitCode === 0) {
        schedule();
      } else if (!builds.size) {
        pending = false;
        if (timer) { clearTimeout(timer); timer = undefined; }
      }
    }),
    vscode.tasks.onDidEndTask(event => {
      // Cancelled tasks may have no process-end event.
      if (builds.delete(event.execution) && !builds.size) {
        pending = false;
        if (timer) { clearTimeout(timer); timer = undefined; }
      }
    }),
  ];
  return new vscode.Disposable(() => {
    disposed = true;
    if (timer) { clearTimeout(timer); }
    watchers.forEach(watcher => watcher.dispose());
    subscriptions.forEach(subscription => subscription.dispose());
  });
}
