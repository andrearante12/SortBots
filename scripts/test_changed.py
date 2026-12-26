#!/usr/bin/env python3
"""Run only the tests that cover what changed.

The full suite is ~2000 tests and minutes of wall clock; a one-line change to
nodes/explorer.py needs explorer_test.py, not splat training. This picks test
files by name: a changed test file runs itself, and a changed source file runs
every test file that mentions its module name (``import explorer``,
``nodes/explorer.py``, a YAML's file name). It does not follow imports
transitively, which is what CI's full run is for.

    scripts/test_changed.py              # vs the merge-base with origin/main, plus uncommitted/untracked
    scripts/test_changed.py --base HEAD  # only what is uncommitted
    scripts/test_changed.py nodes/explorer.py configs/explorer.yaml
    scripts/test_changed.py --list       # print the picks, run nothing
    scripts/test_changed.py -- -x -k stop  # anything after -- goes to pytest

Exit codes: pytest's own, or 0 with "nothing to run" when no test covers the change.
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
TEST_DIRS = ("tests", "commsim/tests", "fleetsim/tests")
# Changing one of these can break any test, so it means the whole suite.
EVERYTHING = {"pytest.ini", "requirements-dev.txt", "Makefile"}
# webui JS/HTML is covered by webui/tests/operator_test.mjs, which the user
# runs by hand (no GUI tests from agents), and docs cover nothing.
IGNORED_SUFFIXES = {".md", ".js", ".mjs", ".html", ".css", ".png", ".gif", ".jpg", ".svg", ".mp4"}


def git(*args: str) -> list[str]:
    out = subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True)
    return [l for l in out.stdout.splitlines() if l.strip()] if out.returncode == 0 else []


def changed_files(base: str | None) -> list[str]:
    if base is None:
        mb = git("merge-base", "HEAD", "origin/main")
        base = mb[0] if mb else "HEAD"
    files = set(git("diff", "--name-only", base))           # committed since base + working tree
    files |= set(git("ls-files", "--others", "--exclude-standard"))
    return sorted(f for f in files if (REPO / f).exists())


def test_files() -> list[Path]:
    out = []
    for d in TEST_DIRS:
        out += sorted((REPO / d).rglob("*_test.py")) + sorted((REPO / d).rglob("test_*.py"))
    return [p for p in out if "isaac" not in p.relative_to(REPO).parts]


def is_test(rel: str) -> bool:
    p = Path(rel)
    return (rel.startswith(TEST_DIRS) and p.suffix == ".py"
            and (p.name.endswith("_test.py") or p.name.startswith("test_")))


def pick(changed: list[str]) -> tuple[list[str] | None, list[str]]:
    """(test files to run, or None for the whole suite; changed files no test mentions)."""
    tests = test_files()
    text = {t: t.read_text(errors="replace") for t in tests}
    picked: set[Path] = set()
    uncovered = []
    for rel in changed:
        p = Path(rel)
        if rel in EVERYTHING or p.name == "conftest.py":
            return None, []
        if p.suffix in IGNORED_SUFFIXES:
            continue
        if is_test(rel):
            if "isaac" not in p.parts:
                picked.add(REPO / rel)
            continue
        if p.name == "__init__.py":
            continue
        # .py: the module name as a word (import stem, stem.func, "stem.py").
        # Anything else (YAML, JSON, sh): its file name, since stems like
        # "default" or "robots" are too common to mean anything.
        if p.suffix == ".py":
            pat = re.compile(rf"(?<![\w-]){re.escape(p.stem)}(?![\w-])")
        else:
            pat = re.compile(rf"(?<![\w-]){re.escape(p.name)}(?![\w])")
        hits = {t for t, s in text.items() if pat.search(s) or rel in s}
        if hits:
            picked |= hits
        else:
            uncovered.append(rel)
    return sorted(str(t.relative_to(REPO)) for t in picked), uncovered


def main() -> int:
    argv = sys.argv[1:]
    extra = []
    if "--" in argv:
        i = argv.index("--")
        argv, extra = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("files", nargs="*", help="files to test for (default: what git says changed)")
    ap.add_argument("--base", help="diff against this rev instead of the merge-base with origin/main")
    ap.add_argument("--list", action="store_true", help="print the picked test files and exit")
    a = ap.parse_args(argv)

    changed = a.files or changed_files(a.base)
    picked, uncovered = pick(changed)
    for rel in uncovered:
        print(f"test_changed: no test mentions {rel}", file=sys.stderr)
    if picked is None:
        print("test_changed: a change touches every test, running the whole suite", file=sys.stderr)
        picked = []
    elif not picked:
        print("test_changed: nothing to run", file=sys.stderr)
        return 0
    if a.list:
        print("\n".join(picked) if picked else "(whole suite)")
        return 0
    print(f"test_changed: {len(picked) or 'all'} test file(s)", file=sys.stderr)
    return subprocess.call([sys.executable, "-m", "pytest", *picked, *extra], cwd=REPO)


if __name__ == "__main__":
    sys.exit(main())
