// Copyright (c) Andrew Short. All rights reserved.
// Licensed under the MIT License.

import * as path from "path";
import { promises as fsPromises } from "fs";
import * as vscode from "vscode";
import { parse, ParseError, modify, applyEdits } from "jsonc-parser";

import * as extension from "../extension";
import * as telemetry from "../telemetry-helper";
import { rosApi } from "./ros";

// Import common utilities
import { makeWorkspaceRelative } from "@ranchhandrobotics/rde-common";

// Re-export for backwards compatibility
export { makeWorkspaceRelative };

/**
 * Check if a file or directory exists.
 */
async function exists(filePath: string): Promise<boolean> {
    try {
        await fsPromises.access(filePath);
        return true;
    } catch {
        return false;
    }
}

const PYTHON_ANALYSIS_PATHS = "python.analysis.extraPaths";

/**
 * Creates missing config files and refreshes the managed ROS C++ configuration.
 */
export async function createConfigFiles() {
    await updatePythonPaths(true);
    const folders = vscode.workspace.workspaceFolders?.map(folder => folder.uri.fsPath)
        ?? (vscode.workspace.rootPath ? [vscode.workspace.rootPath] : []);
    for (const folder of folders) {
        await updateCppPropertiesInternal(true, folder);
    }
}

export async function updateCppProperties(context: vscode.ExtensionContext): Promise<void> {
    const reporter = telemetry.getReporter();
    reporter.sendTelemetryCommand(extension.Commands.UpdateCppProperties);

    await updateCppPropertiesInternal();
}

/**
 * Updates the `c_cpp_properties.json` file with ROS include paths.
 */
async function updateCppPropertiesInternal(managedOnly = false, workspaceRoot = vscode.workspace.rootPath): Promise<void> {
    if (!workspaceRoot) {
        return;
    }
    const filename = path.join(workspaceRoot, ".vscode", "c_cpp_properties.json");
    let content = '{\n  "configurations": [],\n  "version": 4\n}\n';
    let existingFile = false;
    try {
        content = await fsPromises.readFile(filename, "utf8");
        existingFile = true;
    } catch (error) {
        if (error.code !== "ENOENT") {
            throw error;
        }
    }
    const errors: ParseError[] = [];
    const properties = parse(content, errors, { allowTrailingComma: true });
    if (errors.length || !properties || !Array.isArray(properties.configurations)) {
        throw new Error(`Cannot update invalid C++ configuration: ${filename}`);
    }
    const configurationIndex = properties.configurations.findIndex(configuration => configuration?.name === "ros2");
    if (managedOnly && existingFile && configurationIndex < 0) {
        return;
    }
    let includes = await rosApi.getIncludeDirs();
    const workspaceIncludes = await rosApi.getWorkspaceIncludeDirs(workspaceRoot);
    includes = includes.concat(workspaceIncludes);

    if (process.platform === "linux") {
        includes.push(path.join("/", "usr", "include"));
    }

    // Convert paths to workspace-relative where possible
    includes = includes.map((include: string) => {
        const relativePath = makeWorkspaceRelative(include, workspaceRoot);
        // If the path was converted to relative (i.e., it's within the workspace)
        if (relativePath !== include) {
            // Handle the workspace root itself specially: path.relative() returns ""
            if (relativePath === "") {
                // Use ${workspaceFolder}/** without an extra slash
                return "${workspaceFolder}/**";
            }
            // Normalize to POSIX-style separators for VS Code config paths
            const vscodeRelativePath = relativePath.split(path.sep).join(path.posix.sep);
            // It's a workspace subdirectory path, use ${workspaceFolder} variable with POSIX join
            return path.posix.join("${workspaceFolder}", vscodeRelativePath, "**");
        }
        // Path is outside workspace, keep absolute with **
        return path.join(include, "**");
    });

    // https://github.com/Microsoft/vscode-cpptools/blob/master/Documentation/LanguageServer/c_cpp_properties.json.md
    const cppProperties: any = {
        configurations: [
            {
                browse: {
                    databaseFilename: "${workspaceFolder}/.vscode/browse.vc.db",
                    limitSymbolsToIncludedHeaders: false,
                },
                includePath: includes,
                name: "ros2",
            },
        ],
        version: 4,
    };

    if (process.platform === "linux") {
        // set the default configurations.
        cppProperties.configurations[0].intelliSenseMode = "gcc-" + process.arch
        cppProperties.configurations[0].compilerPath = "/usr/bin/gcc"
        cppProperties.configurations[0].cStandard = "gnu11"
        cppProperties.configurations[0].cppStandard = getCppStandard()

    }

    // Ensure the ".vscode" directory exists then update the C++ path.
    const dir = path.join(workspaceRoot, ".vscode");

    if (!await exists(dir)) {
        await fsPromises.mkdir(dir, { recursive: true });
    }

    const options = { formattingOptions: { insertSpaces: true, tabSize: 2, eol: "\n" } };
    const edits = configurationIndex < 0
        ? modify(content, ["configurations", -1], cppProperties.configurations[0], options)
        : modify(content, ["configurations", configurationIndex, "includePath"], includes, options);
    await fsPromises.writeFile(filename, applyEdits(content, edits), 'utf8');
}

export async function updatePythonPath(context: vscode.ExtensionContext) {
    const reporter = telemetry.getReporter();
    reporter.sendTelemetryCommand(extension.Commands.UpdatePythonPath);

    await updatePythonPaths();
}

/**
 * Updates Python language-service paths to support ROS.
 */
async function updatePythonPaths(preserveExisting = false): Promise<void> {
    const pythonPaths: string[] = extension.env?.PYTHONPATH?.split(path.delimiter) ?? [];
    const folders = vscode.workspace.workspaceFolders?.map(folder => folder.uri)
        ?? (vscode.workspace.rootPath ? [vscode.Uri.file(vscode.workspace.rootPath)] : []);
    for (const folder of folders) {
        const relativePaths = pythonPaths
            .filter(p => p.trim() !== "")
            .map(p => makeWorkspaceRelative(p, folder.fsPath));
        const config = vscode.workspace.getConfiguration(undefined, folder);
        if (config.inspect<string[]>(PYTHON_ANALYSIS_PATHS)?.defaultValue === undefined) {
            extension.outputChannel.appendLine(`Skipping Python path update: ${PYTHON_ANALYSIS_PATHS} is not registered. Install or enable Pylance to configure ROS Python IntelliSense.`);
            continue;
        }
        const existing = config.get<string[]>(PYTHON_ANALYSIS_PATHS, []);
        const updated = [...new Set(preserveExisting ? [...existing, ...relativePaths] : relativePaths)];
        if (JSON.stringify(existing) !== JSON.stringify(updated)) {
            await config.update(PYTHON_ANALYSIS_PATHS, updated, vscode.ConfigurationTarget.WorkspaceFolder);
        }
    }
}

function getCppStandard() {
    switch (vscode.workspace.getConfiguration().get("ros.distro"))
    {
        case "kinetic":
        case "lunar":
            return "c++11"
        case "melodic":
        case "noetic":
        case "ardent":
        case "bouncy":
        case "crystal":
        case "dashing":
        case "eloquent":
        case "foxy":
            return "c++14"
        case "galactic":
        case "humble":
        case "iron":
        case "jazzy":
        case "kilted":
        case "rolling":
            return "c++17"
        default:
            return "c++17"
    }
}