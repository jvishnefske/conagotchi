"""Tests for scripts/check-sonar-scope.py.

Every tracked file must be indexed by SonarCloud exactly once, and C and C++
files as main code, because the CFamily analyzer disregards sonar.tests. A
file kept by both sets, by neither, or a C/C++ file kept as test code is
reported.
"""

import importlib.util
import pathlib
import subprocess

PROG = "check-sonar-scope.py"
SCRIPT = pathlib.Path(__file__).resolve().parents[2] / "scripts" / PROG


def _load():
    spec = importlib.util.spec_from_file_location("check_sonar_scope", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


C = _load()

SPLIT = """\
# a comment
sonar.sources=\\
  lib,\\
  test
sonar.tests=test
sonar.exclusions=test/**/*.py,\\
  test/**/*.txt
sonar.test.exclusions=test/**/*.c,test/**/*.h
"""


def git(repo, *args):
    subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True)


def make_repo(tmp_path, properties, files):
    git(tmp_path, "init", "-q")
    (tmp_path / "sonar-project.properties").write_text(properties, encoding="utf-8")
    for name in files:
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("", encoding="utf-8")
    git(tmp_path, "add", "-A")
    return str(tmp_path)



def test_continuation_lines_and_comments_are_read():
    props = C.read_properties(SPLIT)
    assert C.split_list(props["sonar.sources"]) == ["lib", "test"]
    assert C.split_list(props["sonar.exclusions"]) == ["test/**/*.py", "test/**/*.txt"]
    assert not any(key.startswith("#") for key in props)


def test_globs_follow_sonar_semantics():
    rx = C.glob_to_regex("test/**/*.c")
    assert rx.match("test/a.c")
    assert rx.match("test/x/y/a.c")
    assert not rx.match("test/a.cpp")
    assert not rx.match("lib/a.c")
    assert C.glob_to_regex("test/?.h").match("test/a.h")
    assert not C.glob_to_regex("test/*.h").match("test/x/a.h")
    assert C.glob_to_regex("test/**").match("test/x/a.h")


def test_roots_match_whole_path_segments():
    assert C.under("lib/a.c", ["lib"])
    assert C.under("lib", ["lib/"])
    assert not C.under("library/a.c", ["lib"])
    assert C.under("anything/at/all", ["."])


def test_a_clean_split_passes(tmp_path, capsys, monkeypatch):
    repo = make_repo(
        tmp_path,
        SPLIT.replace("sonar.sources=", "sonar.sources=sonar-project.properties,"),
        ["lib/a.c", "test/a.c", "test/x/b.h", "test/x/run.py", "test/notes.txt"],
    )
    assert C.problems(repo) == []
    monkeypatch.setattr(C, "REPO", repo)
    assert C.main() == 0
    assert "exactly once" in capsys.readouterr().out


def test_a_file_in_both_sets_is_reported(tmp_path):
    repo = make_repo(tmp_path, SPLIT, ["test/data.json"])
    found = C.problems(repo)
    assert "test/data.json: indexed as both main and test code" in found


def test_a_file_in_neither_set_is_reported(tmp_path, capsys, monkeypatch):
    repo = make_repo(tmp_path, SPLIT, ["docs/guide.md"])
    found = C.problems(repo)
    assert "docs/guide.md: in neither set, so SonarCloud never analyses it" in found
    monkeypatch.setattr(C, "REPO", repo)
    assert C.main() == 1
    assert "break the split" in capsys.readouterr().err


def test_cfamily_test_code_is_reported(tmp_path):
    properties = "sonar.sources=sonar-project.properties\nsonar.tests=tests\n"
    repo = make_repo(tmp_path, properties, ["tests/t.CPP", "tests/t.ino", "tests/t.py"])
    assert C.problems(repo) == [
        "tests/t.CPP: C/C++ in the test set, which the CFamily analyzer skips",
        "tests/t.ino: C/C++ in the test set, which the CFamily analyzer skips",
    ]


def test_inclusions_narrow_a_set(tmp_path):
    properties = (
        "sonar.sources=.\n"
        "sonar.tests=.\n"
        "sonar.inclusions=src/**\n"
        "sonar.test.inclusions=**/test_*.py,sonar-project.properties\n"
    )
    repo = make_repo(tmp_path, properties, ["src/a.c", "tests/test_a.py", "other.txt"])
    assert C.problems(repo) == ["other.txt: in neither set, so SonarCloud never analyses it"]


def test_submodules_are_left_out(tmp_path):
    repo = make_repo(tmp_path, "sonar.sources=sonar-project.properties\n", [])
    sha = "0123456789abcdef0123456789abcdef01234567"
    git(tmp_path, "update-index", "--add", "--cacheinfo", f"160000,{sha},vendor/lib")
    assert C.tracked_files(repo) == ["sonar-project.properties"]
    assert C.problems(repo) == []


def test_this_repository_passes():
    # REPO is the repository holding the script, and its configuration must pass.
    assert C.problems(C.REPO) == []
