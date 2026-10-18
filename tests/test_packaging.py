"""Repository plumbing: `npm test` must run every JS test file on every platform package.json allows."""

import glob
import json
import os
import shlex

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_npm_test_lists_every_js_test_without_a_glob():
    # npm runs scripts through cmd.exe on Windows, which does not expand globs, and
    # `node --test` expands them itself only from Node 21 (engines allows >=18.1).
    with open(os.path.join(ROOT, "package.json"), encoding="utf-8") as f:
        script = json.load(f)["scripts"]["test"]
    assert not any(c in script for c in "*?[]{}"), script
    argv = shlex.split(script)
    assert argv[:2] == ["node", "--test"], script
    listed = sorted(argv[2:])
    on_disk = sorted(os.path.relpath(p, ROOT).replace(os.sep, "/")
                     for p in glob.glob(os.path.join(ROOT, "tests", "js", "*.test.js")))
    assert on_disk, "no tests/js/*.test.js found"
    assert listed == on_disk, f"package.json runs {listed}, tests/js has {on_disk}"
