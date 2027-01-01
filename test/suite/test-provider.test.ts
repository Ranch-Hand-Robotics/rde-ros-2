// Copyright (c) Ranch Hand Robotics. All rights reserved.
// Licensed under the MIT License.

import * as assert from 'assert';
import * as path from 'path';
import * as fs from 'fs';
import { TestDiscoveryUtils } from '../../src/test-provider/test-discovery-utils';
import { TestType } from '../../src/test-provider/ros-test-provider';
import * as vscode from 'vscode';
import { findDiscoveryFiles } from '../../src/test-provider/test-discovery-search';

describe('ROS 2 Test Provider Tests', () => {
    it('discovery excludes generated trees while retaining source Python and C++ tests', async () => {
        const folder = vscode.workspace.workspaceFolders?.[0];
        assert.ok(folder, 'Requires the test workspace');
        const root = fs.mkdtempSync(path.join(folder.uri.fsPath, 'discovery-'));
        const tokenSource = new vscode.CancellationTokenSource();
        const directories = ['.venv', 'venv', 'build', 'log', 'install', 'node_modules', 'src'];
        try {
            for (const directory of directories) {
                const target = path.join(root, directory);
                fs.mkdirSync(target);
                fs.writeFileSync(path.join(target, 'test_discovery.py'), 'def test_works():\n    pass\n');
                fs.writeFileSync(path.join(target, 'test_discovery.cpp'), 'TEST(Suite, Works) {}\n');
            }
            for (const pattern of ['**/test_*.py', '**/test_*.cpp']) {
                const files = await findDiscoveryFiles(pattern, tokenSource.token);
                const matches = files.filter(uri => uri.fsPath.startsWith(root + path.sep));
                assert.strictEqual(matches.length, 1, 'Only source tests should be discovered');
                assert.strictEqual(path.dirname(matches[0].fsPath), path.join(root, 'src'));
            }
        } finally {
            tokenSource.dispose();
            fs.rmSync(root, { recursive: true, force: true });
        }
    });
    
    it('TestDiscoveryUtils.isTestFile identifies Python test files correctly', () => {
        // Positive cases
        assert.strictEqual(TestDiscoveryUtils.isTestFile('test_example.py').isTest, true);
        assert.strictEqual(TestDiscoveryUtils.isTestFile('example_test.py').isTest, true);
        assert.strictEqual(TestDiscoveryUtils.isTestFile('test/my_file.py').isTest, true);
        
        // Negative cases
        assert.strictEqual(TestDiscoveryUtils.isTestFile('example.py').isTest, false);
        assert.strictEqual(TestDiscoveryUtils.isTestFile('src/main.py').isTest, false);
    });
    
    it('TestDiscoveryUtils.isTestFile identifies C++ test files correctly', () => {
        // Positive cases
        assert.strictEqual(TestDiscoveryUtils.isTestFile('test_example.cpp').isTest, true);
        assert.strictEqual(TestDiscoveryUtils.isTestFile('exampleTest.cpp').isTest, true);
        assert.strictEqual(TestDiscoveryUtils.isTestFile('test/my_file.cpp').isTest, true);
        
        // Negative cases
        assert.strictEqual(TestDiscoveryUtils.isTestFile('example.cpp').isTest, false);
        assert.strictEqual(TestDiscoveryUtils.isTestFile('src/main.cpp').isTest, false);
    });
    
    it('TestDiscoveryUtils.isTestFile identifies launch test files correctly', () => {
        // Positive cases
        assert.strictEqual(TestDiscoveryUtils.isTestFile('test_example.launch.py').isTest, true);
        assert.strictEqual(TestDiscoveryUtils.isTestFile('example_test.launch.py').isTest, true);
        
        // Negative cases
        assert.strictEqual(TestDiscoveryUtils.isTestFile('example.launch.py').isTest, false);
    });
    
    it('TestDiscoveryUtils.parsePythonTestFile parses test methods correctly', () => {
        // Create a temporary test file
        const testContent = `
import unittest

class TestExample(unittest.TestCase):
    def test_simple(self):
        self.assertTrue(True)
    
    def test_with_params(self):
        self.assertEqual(1, 1)

def test_standalone():
    assert True

class NotATestClass:
    def not_a_test_method(self):
        pass
`;
        
        const tempFile = path.join(__dirname, 'temp_test.py');
        fs.writeFileSync(tempFile, testContent);
        
        try {
            const results = TestDiscoveryUtils.parsePythonTestFile(tempFile);
            
            // Should find the test class and methods
            const testClass = results.find(r => r.name === 'TestExample');
            assert.ok(testClass, 'Should find TestExample class');
            assert.ok(testClass && testClass.type === 'class', 'TestExample should be a class type');
            
            const testMethods = results.filter(r => r.type === 'method');
            assert.strictEqual(testMethods.length, 3, 'Should find 3 test methods');
            
            const simpleTest = testMethods.find(m => m.name === 'test_simple');
            assert.ok(simpleTest, 'Should find test_simple method');
            assert.strictEqual(simpleTest.parent, 'TestExample');
            
            const standaloneTest = testMethods.find(m => m.name === 'test_standalone');
            assert.ok(standaloneTest, 'Should find test_standalone method');
            assert.strictEqual(standaloneTest.parent, undefined);
            
        } finally {
            // Clean up
            if (fs.existsSync(tempFile)) {
                fs.unlinkSync(tempFile);
            }
        }
    });
    
    it('TestDiscoveryUtils.parseCppTestFile parses GTest cases correctly', () => {
        const testContent = `
#include <gtest/gtest.h>

TEST(ExampleTest, SimpleTest) {
    EXPECT_TRUE(true);
}

TEST_F(ExampleFixture, FixtureTest) {
    EXPECT_EQ(1, 1);
}

// Not a test
void regular_function() {
    // Nothing
}
`;
        
        const tempFile = path.join(__dirname, 'temp_test.cpp');
        fs.writeFileSync(tempFile, testContent);
        
        try {
            const results = TestDiscoveryUtils.parseCppTestFile(tempFile);
            
            assert.strictEqual(results.length, 2, 'Should find 2 test cases');
            
            const simpleTest = results.find(r => r.name === 'SimpleTest');
            assert.ok(simpleTest, 'Should find SimpleTest');
            assert.strictEqual(simpleTest.suite, 'ExampleTest');
            assert.strictEqual(simpleTest.isFixture, false);
            
            const fixtureTest = results.find(r => r.name === 'FixtureTest');
            assert.ok(fixtureTest, 'Should find FixtureTest');
            assert.strictEqual(fixtureTest.suite, 'ExampleFixture');
            assert.strictEqual(fixtureTest.isFixture, true);
            
        } finally {
            // Clean up
            if (fs.existsSync(tempFile)) {
                fs.unlinkSync(tempFile);
            }
        }
    });
    
    it('TestDiscoveryUtils.getPythonTestCommand builds correct command', () => {
        const testData = {
            type: TestType.PythonUnitTest,
            filePath: '/path/to/test_file.py',
            testClass: 'TestClass',
            testMethod: 'test_method'
        };
        
        const command = TestDiscoveryUtils.getPythonTestCommand(testData);
        
        assert.ok(command.includes('python3') || command.includes('python'), 'Should include python or python3');
        assert.ok(command.includes('pytest'), 'Should include pytest');
        assert.ok(command.includes('/path/to/test_file.py::TestClass::test_method'), 'Should include correct test selector');
    });
    
    it('Path exclusion: correctly identifies excluded paths', () => {
        const workspaceRoot = '/home/user/workspace';
        const excludeFolders = [
            '${workspaceFolder}/external',
            'submodules',
            '/absolute/path/excluded'
        ];
        
        // Helper function to simulate the isPathExcluded logic
        const isPathExcluded = (filePath: string, workspaceRoot: string, excludeFolders: string[]): boolean => {
            if (excludeFolders.length === 0) {
                return false;
            }
            
            const resolvedExcludeFolders = excludeFolders.map(excludePath => {
                let resolved = excludePath.replace(/\$\{workspaceFolder\}/g, workspaceRoot);
                if (!path.isAbsolute(resolved)) {
                    resolved = path.join(workspaceRoot, resolved);
                }
                return path.normalize(resolved);
            });
            
            const normalizedFilePath = path.normalize(filePath);
            
            for (const excludeFolder of resolvedExcludeFolders) {
                // Ensure we match complete folder boundaries by checking for path separator
                if (normalizedFilePath === excludeFolder || 
                    normalizedFilePath.startsWith(excludeFolder + path.sep)) {
                    return true;
                }
            }
            
            return false;
        };
        
        // Test cases
        assert.strictEqual(
            isPathExcluded('/home/user/workspace/external/test_file.py', workspaceRoot, excludeFolders),
            true,
            'Should exclude file in ${workspaceFolder}/external'
        );
        
        assert.strictEqual(
            isPathExcluded('/home/user/workspace/submodules/test_file.py', workspaceRoot, excludeFolders),
            true,
            'Should exclude file in relative path submodules'
        );
        
        assert.strictEqual(
            isPathExcluded('/absolute/path/excluded/test_file.py', workspaceRoot, excludeFolders),
            true,
            'Should exclude file in absolute excluded path'
        );
        
        assert.strictEqual(
            isPathExcluded('/home/user/workspace/src/test_file.py', workspaceRoot, excludeFolders),
            false,
            'Should NOT exclude file in non-excluded path'
        );
        
        assert.strictEqual(
            isPathExcluded('/home/user/workspace/test_file.py', workspaceRoot, []),
            false,
            'Should NOT exclude when excludeFolders is empty'
        );
        
        // Test path boundary check - should not match partial folder names
        assert.strictEqual(
            isPathExcluded('/home/user/workspace/submodules2/test_file.py', workspaceRoot, ['submodules']),
            false,
            'Should NOT exclude file in folder with similar but not matching name (submodules2 vs submodules)'
        );
    });
});