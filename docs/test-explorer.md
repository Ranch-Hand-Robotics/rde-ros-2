# Test Explorer

The extension integrates with VS Code's Test Explorer to discover and run ROS 2 tests directly from the editor.


![Robotics Development Extensions Test Explorer](./assets/ros_test.png)


## Supported Test Types

The Test Explorer automatically discovers the following test types:

* **Python Unit Tests** - Tests using Python's `unittest` framework
* **Python PyTest** - Tests using the `pytest` framework
* **C++ GTest** - Tests using Google Test (GTest) framework  

## Using the Test Explorer

1. Open the Test Explorer view in VS Code (click the test flask icon in the Activity Bar)
2. The extension automatically discovers tests in your ROS 2 workspace
3. Tests are organized by package and test type
4. Use the **Run** button to execute tests or **Debug** button to debug tests with breakpoints

## Test Discovery

The extension automatically discovers tests by scanning for test files matching these patterns:

* Python: `test_*.py`
* C++: `test_*.cpp`, `*_test.cpp`, `*Test.cpp`

Tests are refreshed automatically when test files are created, modified, or deleted.
Changes are debounced for 500 ms (at most 2 seconds during continuous edits), and only one discovery runs at a time.
Discovery yields between files and stops after 10 seconds or 5,000 candidate files per language, keeping the previous test tree on an aborted scan.
Files larger than 1 MiB are skipped. Discovery limits and failures are reported in the ROS output channel; narrow `ROS2.testExcludeFolders` and refresh if a limit is reached.

### Filtering Test Discovery

Discovery automatically excludes `.venv`, `venv`, `.env`, `env`, `__pycache__`, `.git`, `build`, `builds`, `log`, `logs`, `install`, `installs`, and `node_modules` directories.
It also respects `files.exclude`, unconditional `search.exclude` patterns, and Git ignore rules when Git is available.
Events inside generated or Git-ignored folders do not trigger rediscovery.

You can exclude specific folders from test discovery to prevent third-party or submodule tests from appearing in the Test Explorer. Configure this in your workspace settings:

**Settings:**
- **ROS2.testExcludeFolders**: List of folder paths to exclude when discovering ROS tests

**Example configuration** (`.vscode/settings.json`):

```json
{
  "ROS2.testExcludeFolders": [
    "${workspaceFolder}/external",
    "${workspaceFolder}/third_party",
    "submodules"
  ]
}
```

**Path formats supported:**
- Absolute paths: `/absolute/path/to/exclude`
- Relative paths: `submodules` (relative to workspace root)
- Variable substitution: `${workspaceFolder}/external`

When a folder is excluded, all test files within that folder and its subdirectories will be ignored during test discovery.
