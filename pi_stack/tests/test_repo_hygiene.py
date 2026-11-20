"""Repo hygiene: files that run on the Pi must not carry Windows line endings.

Why this test exists
--------------------
`lift_bridge.py` was handed to the Pi with CRLF endings (edited on Windows,
copied as a tarball of the working copy, not installed from git).  The kernel
then reads the shebang as `#!/usr/bin/env python3\\r`, so the node dies with

    /usr/bin/env: 'python3\\r': No such file or directory
    [ERROR] process has died [exit code 127]

On the real robot that failure is invisible until the lift refuses to move
(`lift_bridge never acknowledged "up"`), so it is worth a test rather than a
line in a checklist.
"""

import pathlib
import subprocess

PATTERNS = ("*.py", "*.sh", "*.yaml", "*.launch.py")


def _tracked_files():
    root = pathlib.Path(__file__).resolve().parents[2]
    out = subprocess.run(
        ["git", "ls-files", *PATTERNS],
        capture_output=True, text=True, cwd=root, check=True,
    ).stdout.split()
    return root, out


def test_no_crlf_in_runnable_files():
    root, files = _tracked_files()
    assert files, "git ls-files returned nothing; is this a git checkout?"
    offenders = []
    for name in files:
        path = root / name
        if not path.is_file():
            continue
        if b"\r\n" in path.read_bytes():
            offenders.append(name)
    assert not offenders, (
        "these files have CRLF line endings and will break on the Pi "
        "(shebangs, launch parsing, yaml):\n  " + "\n  ".join(offenders)
    )


def test_shebangs_are_clean():
    root, files = _tracked_files()
    offenders = []
    for name in files:
        if not name.endswith((".py", ".sh")):
            continue
        path = root / name
        if not path.is_file():
            continue
        first = path.read_bytes().split(b"\n", 1)[0]
        if first.startswith(b"#!"):
            if first.endswith(b"\r"):
                offenders.append(name + " (CR in shebang)")
            elif not first.startswith(b"#!/") and not first.startswith(b"#! /"):
                offenders.append(name + " (odd shebang: %r)" % first[:40])
    assert not offenders, "\n".join(offenders)
