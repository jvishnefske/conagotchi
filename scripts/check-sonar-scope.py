#!/usr/bin/env python3
"""Checks that sonar-project.properties indexes every tracked file exactly once.

SonarCloud's CFamily analyzer disregards sonar.tests: a C or C++ file in the
test set gets no analysis at all, so C and C++ test code (unit tests, fuzz
harnesses and their seed corpora) is listed in sonar.sources, while test code
in every other language stays in sonar.tests. Where one directory holds both,
it is listed in both sets and sonar.exclusions / sonar.test.exclusions split
it: those patterns decide which set a file belongs to, they exclude nothing
from analysis.

This check fails when a tracked file is kept by both sets (the scan stops:
"can't be indexed twice"), by neither (it would go unanalysed), or is a
C-family file kept as test code.

Usage: check-sonar-scope.py [REPO]  (default: the repository holding this script)
Exit status 0 when every tracked file is in exactly one set, 1 otherwise.
"""

import os
import re
import subprocess
import sys

PROPERTIES = "sonar-project.properties"
# File types the CFamily analyzer reads. It disregards sonar.tests, so a file
# of these types in the test set would get no analysis.
CFAMILY_SUFFIXES = (
    ".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx",
    ".ino", ".ipp", ".tpp", ".inl",
)
GITLINK_MODE = "160000"  # a submodule: git tracks a commit, not files
SETS = (
    ("main", "sonar.sources", "sonar.inclusions", "sonar.exclusions"),
    ("test", "sonar.tests", "sonar.test.inclusions", "sonar.test.exclusions"),
)


def read_properties(text):
    """The key/value pairs of a .properties text, continuation lines joined."""
    props = {}
    logical = ""
    for raw in text.splitlines():
        line = raw.strip()
        if not logical and (not line or line.startswith(("#", "!"))):
            continue
        if line.endswith("\\"):
            logical += line[:-1]
            continue
        logical += line
        key, _, value = logical.partition("=")
        props[key.strip()] = value.strip()
        logical = ""
    return props


def split_list(value):
    """A comma-separated property value as a list of its non-empty entries."""
    return [item.strip() for item in value.split(",") if item.strip()]


def glob_to_regex(pattern):
    """A compiled regex for a Sonar path pattern (**, * and ?)."""
    out = []
    i = 0
    while i < len(pattern):
        if pattern.startswith("**/", i):
            out.append("(?:.*/)?")
            i += 3
        elif pattern.startswith("**", i):
            out.append(".*")
            i += 2
        elif pattern[i] == "*":
            out.append("[^/]*")
            i += 1
        elif pattern[i] == "?":
            out.append("[^/]")
            i += 1
        else:
            out.append(re.escape(pattern[i]))
            i += 1
    return re.compile("".join(out) + r"\Z")


def under(path, roots):
    """Whether path is one of roots or inside one of them ("." is the whole repo)."""
    for root in roots:
        root = root.rstrip("/")
        if root in ("", ".") or path == root or path.startswith(root + "/"):
            return True
    return False


def patterns(props, key):
    """The compiled path patterns of one property."""
    return [glob_to_regex(p) for p in split_list(props.get(key, ""))]


def classify(path, props):
    """The sets ("main", "test") that keep path, as a tuple."""
    kept = []
    for name, roots_key, incl_key, excl_key in SETS:
        inclusions = patterns(props, incl_key)
        if (
            under(path, split_list(props.get(roots_key, "")))
            and (not inclusions or any(rx.match(path) for rx in inclusions))
            and not any(rx.match(path) for rx in patterns(props, excl_key))
        ):
            kept.append(name)
    return tuple(kept)


def tracked_files(repo):
    """Every file git tracks in repo, repo-relative with / separators.

    Submodules are left out: the scanner does not descend into them.
    """
    listing = subprocess.run(
        ["git", "-C", repo, "ls-files", "--stage", "-z"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    files = []
    for entry in listing.split("\0"):
        if not entry:
            continue
        meta, _, path = entry.partition("\t")
        if meta.split()[0] != GITLINK_MODE:
            files.append(path)
    return sorted(set(files))


def problems(repo):
    """One message per tracked file that is not in exactly one set."""
    with open(os.path.join(repo, PROPERTIES), encoding="utf-8") as handle:
        props = read_properties(handle.read())
    messages = []
    for path in tracked_files(repo):
        kept = classify(path, props)
        if len(kept) == 2:
            messages.append(f"{path}: indexed as both main and test code")
        elif not kept:
            messages.append(f"{path}: in neither set, so SonarCloud never analyses it")
        elif path.lower().endswith(CFAMILY_SUFFIXES) and kept != ("main",):
            messages.append(
                f"{path}: C/C++ in the test set, which the CFamily analyzer skips"
            )
    return messages


def main(argv=None):
    argv = sys.argv if argv is None else argv
    repo = argv[1] if len(argv) > 1 else os.path.dirname(
        os.path.dirname(os.path.abspath(__file__))
    )
    found = problems(repo)
    for message in found:
        print(message, file=sys.stderr)
    if found:
        print(f"{len(found)} tracked file(s) break the split in {PROPERTIES}", file=sys.stderr)
        return 1
    print(f"every tracked file is indexed exactly once by {PROPERTIES}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
