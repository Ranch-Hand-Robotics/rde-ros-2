// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import * as vscode from "vscode";
import * as path from "path";
import * as extension from "../extension";
import { TestDiscoveryUtils } from "./test-discovery-utils";
import { RosTestRunner } from "./ros-test-runner";
import {
    checkDiscoveryCancellation, filterGitIgnoredFiles, findDiscoveryFiles,
    isDiscoveryPathExcluded, readDiscoveryFile
} from "./test-discovery-search";

/**
 * Represents different types of ROS 2 tests
 */
export enum TestType {
    PythonUnitTest = "python_unittest",
    PythonPytest = "python_pytest", 
    CppGtest = "cpp_gtest",
    LaunchTest = "launch_test",
    Integration = "integration"
}

/**
 * Data structure for ROS 2 test items
 */
export interface RosTestData {
    type: TestType;
    filePath: string;
    packageName?: string;
    launchFile?: string;
    testClass?: string;
    testMethod?: string;
    executable?: string;
}

/**
 * ROS 2 Test Provider for VS Code Test Explorer
 * Discovers and runs ROS 2 tests using existing launch mechanisms
 */
export class RosTestProvider {
    private readonly testController: vscode.TestController;
    private readonly disposables: vscode.Disposable[] = [];
    private testItemMap = new Map<string, vscode.TestItem>();
    private testDataMap = new Map<string, RosTestData>();
    private readonly testRunner: RosTestRunner;
    private isDiscovering = false;
    private disposed = false;
    private discoveryCancellation?: vscode.CancellationTokenSource;
    private refreshTimer?: ReturnType<typeof setTimeout>;
    private firstEventAt = 0;
    private pendingRefresh = false;
    private changedFiles = new Map<string, vscode.Uri>();

    constructor(private context: vscode.ExtensionContext) {
        this.testController = vscode.tests.createTestController(
            'ros2-test-provider',
            'ROS 2 Tests'
        );
        
        // Set up refresh handler for test explorer refresh button
        this.testController.resolveHandler = async (item) => {
            if (!item) {
                // Refresh all tests when clicking the refresh button
                await this.discoverTests();
            }
        };
        
        this.testRunner = new RosTestRunner(context);
        
        this.testController.createRunProfile(
            'Run ROS 2 Tests',
            vscode.TestRunProfileKind.Run,
            this.runTests.bind(this),
            true,
            undefined
        );

        this.testController.createRunProfile(
            'Debug ROS 2 Tests', 
            vscode.TestRunProfileKind.Debug,
            this.debugTests.bind(this),
            true,
            undefined
        );

        this.disposables.push(this.testController);
        const watcher = vscode.workspace.createFileSystemWatcher('**/{test_*,*_test,*Test}.{py,cpp,launch.py}');
        const onChange = (uri: vscode.Uri) => {
            if (this.disposed || isDiscoveryPathExcluded(uri)) {
                return;
            }
            // Bound memory even when a tool rewrites thousands of source files.
            if (this.changedFiles.size < 5000) {
                this.changedFiles.set(uri.toString(), uri);
            }
            this.scheduleRefresh();
        };
        this.disposables.push(watcher, watcher.onDidCreate(onChange),
            watcher.onDidChange(onChange), watcher.onDidDelete(onChange));
        
        // Initial test discovery (fire and forget, but will complete asynchronously)
        this.discoverTests().catch((error) => {
            extension.outputChannel.appendLine(`Error during initial test discovery: ${error.message}`);
        });
    }

    private scheduleRefresh(): void {
        if (this.disposed) {
            return;
        }
        this.pendingRefresh = true;
        if (this.isDiscovering) {
            return;
        }
        if (this.refreshTimer) {
            clearTimeout(this.refreshTimer);
        }
        this.firstEventAt = this.firstEventAt || Date.now();
        this.refreshTimer = setTimeout(() => {
            this.refreshTimer = undefined;
            this.firstEventAt = 0;
            void this.discoverTests(true);
        }, Math.max(0, Math.min(500, 2000 - (Date.now() - this.firstEventAt))));
    }

    /**
     * Discover all ROS 2 tests in the workspace
     */
    private async discoverTests(fromWatcher = false): Promise<void> {
        if (this.disposed) {
            return;
        }
        if (this.isDiscovering) {
            this.pendingRefresh = true;
            if (!fromWatcher) {
                this.discoveryCancellation?.cancel();
            }
            return;
        }

        if (!vscode.workspace.workspaceFolders) {
            extension.outputChannel.appendLine(`No workspace folders found - skipping test discovery`);
            return;
        }

        this.isDiscovering = true;
        this.pendingRefresh = false;
        if (this.refreshTimer) {
            clearTimeout(this.refreshTimer);
            this.refreshTimer = undefined;
        }
        this.firstEventAt = 0;
        const changedFiles = [...this.changedFiles.values()];
        this.changedFiles.clear();
        const cancellation = new vscode.CancellationTokenSource();
        this.discoveryCancellation = cancellation;
        const timeout = setTimeout(() => cancellation.cancel(), 10000);
        const token = cancellation.token;
        
        try {
            if (fromWatcher && changedFiles.length &&
                !(await filterGitIgnoredFiles(changedFiles, token)).length) {
                return;
            }
            extension.outputChannel.appendLine(`Discovering ROS 2 tests...`);
            const workspaceRoot = vscode.workspace.workspaceFolders[0].uri.fsPath;
            extension.outputChannel.appendLine(`  Workspace root: ${workspaceRoot}`);
            
            // Build new test collections WITHOUT modifying state yet
            const newTestItemMap = new Map<string, vscode.TestItem>();
            const newTestDataMap = new Map<string, RosTestData>();
            const newRootItems: vscode.TestItem[] = [];
            
            // Discover different types of tests
            extension.outputChannel.appendLine(`  Searching for Python tests...`);
            await this.discoverPythonTests(workspaceRoot, newTestItemMap, newTestDataMap, newRootItems, token);
            extension.outputChannel.appendLine(`  Searching for C++ tests...`);
            await this.discoverCppTests(workspaceRoot, newTestItemMap, newTestDataMap, newRootItems, token);
            checkDiscoveryCancellation(token);
            
            // SUCCESS: Now update state with discovered tests
            this.testItemMap = newTestItemMap;
            this.testDataMap = newTestDataMap;
            this.testController.items.replace(newRootItems);
            
            extension.outputChannel.appendLine(`Discovered ${this.testItemMap.size} ROS 2 tests.`);
        } catch (error) {
            extension.outputChannel.appendLine(`Failed to discover ROS 2 tests: ${error.message}`);
            extension.outputChannel.appendLine(`Stack trace: ${error.stack}`);
            // NOTE: Do NOT clear items on error - keep the previous state
        } finally {
            clearTimeout(timeout);
            cancellation.dispose();
            this.discoveryCancellation = undefined;
            this.isDiscovering = false;
            if (this.pendingRefresh) {
                this.scheduleRefresh();
            }
        }
    }

    /**
     * Discover Python tests (unittest and pytest)
     */
    private async discoverPythonTests(
        workspaceRoot: string,
        testItemMap: Map<string, vscode.TestItem>,
        testDataMap: Map<string, RosTestData>,
        rootItems: vscode.TestItem[],
        token: vscode.CancellationToken
    ): Promise<void> {
        const testFiles = await findDiscoveryFiles('**/test_*.py', token);

        for (const fileUri of testFiles) {
            await new Promise<void>(resolve => setTimeout(resolve, 0));
            checkDiscoveryCancellation(token);
            const filePath = fileUri.fsPath;
            
            // Extract package name from path structure
            const packageName = TestDiscoveryUtils.findPackageName(filePath);
            
            const fileItem = this.testController.createTestItem(
                fileUri.toString(),
                path.basename(filePath),
                fileUri
            );

            const testData: RosTestData = {
                type: TestType.PythonUnitTest,
                filePath: filePath,
                packageName: packageName
            };

            testDataMap.set(fileItem.id, testData);
            testItemMap.set(fileItem.id, fileItem);
            
            // Parse file for individual test methods using utility
            await this.parsePythonTestFile(fileItem, filePath, testItemMap, testDataMap, token);
            
            // Only add to root items if the file contains tests
            if (fileItem.children.size > 0) {
                extension.outputChannel.appendLine(`  Found Python test file: ${path.basename(filePath)} (${fileItem.children.size} tests)`);
                rootItems.push(fileItem);
            } else {
                extension.outputChannel.appendLine(`  Skipped ${path.basename(filePath)} - no tests found`);
                // Clean up if no tests found
                testDataMap.delete(fileItem.id);
                testItemMap.delete(fileItem.id);
            }
        }
    }

    /**
     * Discover C++ Google Test files
     */
    private async discoverCppTests(
        workspaceRoot: string,
        testItemMap: Map<string, vscode.TestItem>,
        testDataMap: Map<string, RosTestData>,
        rootItems: vscode.TestItem[],
        token: vscode.CancellationToken
    ): Promise<void> {
        const testFiles = await findDiscoveryFiles('**/{test_*,*_test,*Test}.cpp', token);

        for (const fileUri of testFiles) {
            await new Promise<void>(resolve => setTimeout(resolve, 0));
            checkDiscoveryCancellation(token);
            const filePath = fileUri.fsPath;
            
            const packageName = TestDiscoveryUtils.findPackageName(filePath);

            const fileItem = this.testController.createTestItem(
                fileUri.toString(),
                path.basename(filePath),
                fileUri
            );

            const testData: RosTestData = {
                type: TestType.CppGtest,
                filePath: filePath,
                packageName: packageName
            };

            testDataMap.set(fileItem.id, testData);
            testItemMap.set(fileItem.id, fileItem);
            
            // Parse file for individual test cases
            await this.parseCppTestFile(fileItem, filePath, testItemMap, testDataMap, token);
            
            // Only add to root items if the file contains tests
            if (fileItem.children.size > 0) {
                extension.outputChannel.appendLine(`  Found C++ test file: ${path.basename(filePath)} (${fileItem.children.size} tests)`);
                rootItems.push(fileItem);
            } else {
                extension.outputChannel.appendLine(`  Skipped ${path.basename(filePath)} - no tests found`);
                // Clean up if no tests found
                testDataMap.delete(fileItem.id);
                testItemMap.delete(fileItem.id);
            }
        }
    }

    /**
     * Parse Python test file to extract individual test methods
     */
    private async parsePythonTestFile(
        fileItem: vscode.TestItem,
        filePath: string,
        testItemMap: Map<string, vscode.TestItem>,
        testDataMap: Map<string, RosTestData>,
        token: vscode.CancellationToken
    ): Promise<void> {
        try {
            const source = await readDiscoveryFile(fileItem.uri, token);
            if (source === undefined) {
                extension.outputChannel.appendLine(`Skipped oversized test file: ${filePath}`);
                return;
            }
            const testElements = TestDiscoveryUtils.parsePythonTestFile(filePath, source);
            
            for (const element of testElements) {
                if (element.type === 'method') {
                    const testId = `${fileItem.id}::${element.parent || ''}::${element.name}`;
                    
                    const methodItem = this.testController.createTestItem(
                        testId,
                        element.name,
                        vscode.Uri.file(filePath)
                    );
                    
                    const testData: RosTestData = {
                        type: TestType.PythonUnitTest,
                        filePath: filePath,
                        packageName: testDataMap.get(fileItem.id)?.packageName,
                        testClass: element.parent || undefined,
                        testMethod: element.name
                    };
                    
                    testDataMap.set(methodItem.id, testData);
                    methodItem.range = new vscode.Range(element.line, 0, element.line + 1, 0);
                    testItemMap.set(methodItem.id, methodItem);
                    
                    fileItem.children.add(methodItem);
                }
            }
        } catch (error) {
            checkDiscoveryCancellation(token);
            extension.outputChannel.appendLine(`Failed to parse Python test file ${filePath}: ${error.message}`);
        }
    }

    /**
     * Parse C++ test file to extract individual test cases
     */
    private async parseCppTestFile(
        fileItem: vscode.TestItem,
        filePath: string,
        testItemMap: Map<string, vscode.TestItem>,
        testDataMap: Map<string, RosTestData>,
        token: vscode.CancellationToken
    ): Promise<void> {
        try {
            const source = await readDiscoveryFile(fileItem.uri, token);
            if (source === undefined) {
                extension.outputChannel.appendLine(`Skipped oversized test file: ${filePath}`);
                return;
            }
            const testCases = TestDiscoveryUtils.parseCppTestFile(filePath, source);
            
            for (const testCase of testCases) {
                const testId = `${fileItem.id}::${testCase.suite}::${testCase.name}`;
                
                const testItem = this.testController.createTestItem(
                    testId,
                    `${testCase.suite}.${testCase.name}`,
                    vscode.Uri.file(filePath)
                );
                
                const testData: RosTestData = {
                    type: TestType.CppGtest,
                    filePath: filePath,
                    packageName: testDataMap.get(fileItem.id)?.packageName,
                    testClass: testCase.suite,
                    testMethod: testCase.name
                };
                
                testDataMap.set(testItem.id, testData);
                testItem.range = new vscode.Range(testCase.line, 0, testCase.line + 1, 0);
                testItemMap.set(testItem.id, testItem);
                
                fileItem.children.add(testItem);
            }
        } catch (error) {
            checkDiscoveryCancellation(token);
            extension.outputChannel.appendLine(`Failed to parse C++ test file ${filePath}: ${error.message}`);
        }
    }



    /**
     * Run tests using VS Code Test API
     */
    private async runTests(
        request: vscode.TestRunRequest,
        cancellation: vscode.CancellationToken
    ): Promise<void> {
        const run = this.testController.createTestRun(request);
        const completionPromises: Promise<void>[] = [];
        
        try {
            // Collect tests to run - either from request or all tests
            const testItems = request.include || this.gatherAllTests();
            extension.outputChannel.appendLine(`Running ${testItems.length} test item(s)...`);
            
            // Run tests in parallel with a single shared terminal
            for (const testItem of testItems) {
                if (cancellation.isCancellationRequested) {
                    break;
                }
                
                const completionPromise = this.runSingleTest(testItem, run, false);
                completionPromises.push(completionPromise);
            }
            
            // Wait for all tests to complete before ending the run
            await Promise.all(completionPromises);
        } finally {
            run.end();
        }
    }

    /**
     * Debug tests using existing ROS 2 debugging infrastructure
     */
    private async debugTests(
        request: vscode.TestRunRequest,
        cancellation: vscode.CancellationToken
    ): Promise<void> {
        const run = this.testController.createTestRun(request);
        
        try {
            // Collect tests to debug - either from request or all tests
            const testItems = request.include || this.gatherAllTests();
            
            // Only allow debugging a single test at a time
            if (testItems.length > 1) {
                const message = 'Debugging multiple tests is not supported. Please select a single test to debug.';
                vscode.window.showErrorMessage(message);
                extension.outputChannel.appendLine(`Debug failed: ${message}`);
                run.end();
                return;
            }
            
            if (testItems.length === 0) {
                const message = 'No tests selected for debugging.';
                vscode.window.showWarningMessage(message);
                run.end();
                return;
            }
            
            extension.outputChannel.appendLine(`Debugging ${testItems.length} test item(s)...`);
            
            // Debug the single test
            const testItem = testItems[0];
            await this.runSingleTest(testItem, run, true);
        } finally {
            run.end();
        }
    }

    /**
     * Gather all test items from the controller
     */
    private gatherAllTests(): vscode.TestItem[] {
        const allTests: vscode.TestItem[] = [];
        this.testController.items.forEach(item => {
            allTests.push(item);
            // Also include child test items
            item.children.forEach(child => {
                allTests.push(child);
            });
        });
        return allTests;
    }

    /**
     * Run a single test using appropriate ROS 2 mechanisms
     */
    private async runSingleTest(
        testItem: vscode.TestItem,
        run: vscode.TestRun,
        debug: boolean
    ): Promise<void> {
        // If this test item has children, run all children in parallel
        if (testItem.children.size > 0) {
            extension.outputChannel.appendLine(`  Running ${testItem.children.size} child tests in ${testItem.label}...`);
            const childPromises: Promise<void>[] = [];
            testItem.children.forEach(child => {
                childPromises.push(this.runSingleTest(child, run, debug));
            });
            await Promise.all(childPromises);
            return;
        }

        const testData = this.testDataMap.get(testItem.id);
        if (!testData) {
            extension.outputChannel.appendLine(`  Skipping ${testItem.label} - no test data found`);
            run.skipped(testItem);
            return;
        }

        extension.outputChannel.appendLine(`  ${debug ? 'Debugging' : 'Running'}: ${testItem.label} (${testData.type})`);
        run.started(testItem);

        try {
            await this.testRunner.runTest(testData, debug, run, testItem);
            // Test result is handled by the monitoring in runTest
        } catch (error) {
            const message = new vscode.TestMessage(error.message);
            run.failed(testItem, message);
        }
    }



    /**
     * Dispose of resources
     */
    public dispose(): void {
        this.disposed = true;
        if (this.refreshTimer) {
            clearTimeout(this.refreshTimer);
        }
        this.changedFiles.clear();
        this.discoveryCancellation?.cancel();
        this.disposables.forEach(d => d.dispose());
    }

    /**
     * Manually refresh test discovery
     */
    public refresh(): void {
        this.discoverTests();
    }
}