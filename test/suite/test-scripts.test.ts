import * as assert from "assert";
import * as fs from "fs";
import * as os from "os";
import * as path from "path";
import { spawnSync } from "child_process";

describe("Test script preparation", () => {
  const root = path.resolve(__dirname, "../../..");
  const manifest = JSON.parse(fs.readFileSync(path.join(root, "package.json"), "utf8"));
  let fixture: string;

  beforeEach(() => {
    fixture = fs.mkdtempSync(path.join(os.tmpdir(), "rde-test-scripts-"));
    fs.writeFileSync(path.join(fixture, "package.json"), JSON.stringify({
      scripts: {
        test: manifest.scripts.test,
        pretest: "node step.js unexpected-pretest",
        build: "node step.js build",
        "test-compile": manifest.scripts["test-compile"].replace("tsc -p ./", "node step.js compile"),
      },
    }));
    fs.writeFileSync(path.join(fixture, ".npmrc"), "ignore-scripts=true\n");
    fs.writeFileSync(path.join(fixture, "step.js"), `
const fs = require("fs");
const step = process.argv[2];
fs.appendFileSync("steps.txt", step + "\\n");
if (process.env.RDE_TEST_FAIL_STEP === step) {
  process.exit(1);
}
if (step === "compile") {
  fs.mkdirSync("out/test", { recursive: true });
  fs.writeFileSync("out/test/runTest.js",
    'require("fs").appendFileSync("steps.txt", "run\\\\n");');
}
`);
  });

  afterEach(() => {
    fs.rmSync(fixture, { recursive: true, force: true });
  });

  function runTest(failStep = "") {
    return spawnSync("npm test --ignore-scripts", {
      cwd: fixture,
      shell: true,
      encoding: "utf8",
      timeout: 15000,
      env: { ...process.env, RDE_TEST_FAIL_STEP: failStep },
    });
  }

  it("builds and compiles before launching tests with lifecycle hooks disabled", () => {
    const result = runTest();
    assert.ifError(result.error);
    assert.strictEqual(result.status, 0, result.stdout + result.stderr);
    assert.strictEqual(fs.readFileSync(path.join(fixture, "steps.txt"), "utf8"),
      "build\ncompile\nrun\n");
  });

  for (const step of ["build", "compile"]) {
    it(`does not launch tests after ${step} fails`, () => {
      const result = runTest(step);
      assert.ifError(result.error);
      assert.notStrictEqual(result.status, 0, result.stdout + result.stderr);
      assert.strictEqual(fs.readFileSync(path.join(fixture, "steps.txt"), "utf8"),
        step === "build" ? "build\n" : "build\ncompile\n");
    });
  }

  it("uses the same prepared test command for headless CI", () => {
    assert.strictEqual(manifest.scripts["headless-test"], "xvfb-run -a npm test");
  });

  for (const failStep of ["", "compile"]) {
    it(`removes stale test output before compilation (failure: ${!!failStep})`, () => {
      fs.mkdirSync(path.join(fixture, "out/test"), { recursive: true });
      const staleTest = path.join(fixture, "out/test/removed.test.js");
      fs.writeFileSync(staleTest, 'throw new Error("stale test");');
      const result = spawnSync("npm run test-compile --ignore-scripts", {
        cwd: fixture,
        shell: true,
        encoding: "utf8",
        timeout: 15000,
        env: { ...process.env, RDE_TEST_FAIL_STEP: failStep },
      });
      assert.ifError(result.error);
      assert.strictEqual(fs.existsSync(staleTest), false);
      assert.strictEqual(result.status === 0, !failStep, result.stdout + result.stderr);
      assert.strictEqual(fs.existsSync(path.join(fixture, "out/test/runTest.js")), !failStep);
    });
  }

  for (const withFailures of [false, true]) {
    it(`writes complete CI XML and preserves the test exit status (failures: ${withFailures})`, () => {
      const result = spawnSync(process.execPath, ["--eval", `
const Mocha = require(${JSON.stringify(require.resolve("mocha"))});
const mocha = new Mocha({
  reporter: "xunit",
  reporterOptions: { output: "junit.xml" },
});
mocha.suite.addTest(new Mocha.Test("reporter smoke test", () => {}));
if (${withFailures}) {
  mocha.suite.addTest(new Mocha.Test("failure <&>", () => { throw new Error("diagnostic <&>"); }));
  mocha.suite.addTest(new Mocha.Test("skipped"));
}
mocha.run(failures => { process.exitCode = failures ? 1 : 0; });
`], {
        cwd: fixture,
        encoding: "utf8",
        timeout: 15000,
        env: { ...process.env, ELECTRON_RUN_AS_NODE: "1" },
      });
      assert.ifError(result.error);
      assert.strictEqual(result.status, withFailures ? 1 : 0, result.stdout + result.stderr);
      const report = fs.readFileSync(path.join(fixture, "junit.xml"), "utf8");
      assert.ok(report.startsWith("<testsuite "));
      assert.ok(report.trimEnd().endsWith("</testsuite>"));
      assert.match(report, new RegExp(`tests="${withFailures ? 3 : 1}"`));
      assert.match(report, /failures="0"/);
      assert.match(report, new RegExp(`errors="${withFailures ? 1 : 0}"`));
      assert.match(report, new RegExp(`skipped="${withFailures ? 1 : 0}"`));
      assert.match(report, /name="reporter smoke test"/);
      if (withFailures) {
        assert.match(report, /name="failure &#x3C;&#x26;&#x3E;"/);
        assert.match(report, /<failure>diagnostic &#x3C;&#x26;&#x3E;/);
        assert.match(report, /name="skipped"[^>]*><skipped\/><\/testcase>/);
      }
    });
  }
});
