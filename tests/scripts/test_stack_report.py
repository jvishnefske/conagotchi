"""Tests for scripts/stack-report.py (static stack depth of the firmware ELF).

The disassembly below is hand-written in the format of
`xtensa-esp32s3-elf-objdump -d --no-show-raw-insn -C`: tab-separated
mnemonics, `l32r` with its literal address and value, `call8` with its
target, one `<name>:` header per function.
"""

import importlib.util
import os
import pathlib
import runpy
import stat
import sys

import pytest

SCRIPT = pathlib.Path(__file__).resolve().parents[2] / "scripts" / "stack-report.py"


def _load():
    spec = importlib.util.spec_from_file_location("stack_report", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sr = _load()

POLL_MAIN = ("<embassy_executor::raw::TaskStorage<app::__main_task::"
             "__main_task_inner_function::{closure#0}>>::poll")
POLL_RADIO = ("<embassy_executor::raw::TaskStorage<radio::__radio_task::"
              "__radio_task_inner_function::{closure#0}>>::poll")

# main task (48 B) -> big (32 B + 0x10000 B via l32r/movsp) -> leaf (16 B)
#                  -> helper (64 B), through a literal (function pointer)
#                     -> leaf, twin (16 B each: equally deep)
# radio task (32 B) -> rec_a (16 B) <-> rec_b (24 B), and a literal holding the
# main task's poll address (spawning), which must not count as a call.
DISASM = f"""
firmware.elf:     file format elf32-xtensa-le


Disassembly of section .flash.text:

42000000 <{POLL_MAIN}>:
42000000:\tentry\ta1, 48
42000003:\tl32r\ta8, 41fff000 <_stext+0x10> (42000300 <helper>)
42000006:\tcall8\t42000100 <big>
42000009:\tretw.n

42000100 <big>:
42000100:\tentry\ta1, 32
42000103:\tl32r\ta8, 41fff004 <_stext+0x14> (10000)
42000106:\tsub\ta8, a1, a8
42000109:\tmovsp\ta1, a8
4200010c:\tcall8\t42000200 <leaf>
4200010f:\tretw.n

42000200 <leaf>:
42000200:\tentry\ta1, 16
42000203:\tretw.n

42000300 <helper>:
42000300:\tentry\ta1, 0x40
42000303:\tcall8\t42000200 <leaf>
42000306:\tcall8\t42000700 <twin>
42000309:\tretw.n

42000400 <{POLL_RADIO}>:
42000400:\tentry\ta1, 32
42000403:\tl32r\ta9, 41fff008 <_stext+0x18> (42000000 <{POLL_MAIN}>)
42000406:\tcall8\t42000500 <rec_a>
42000409:\tretw.n

42000500 <rec_a>:
42000500:\tentry\ta1, 16
42000503:\tcall8\t42000600 <rec_b>
42000506:\tcall8\t42000500 <rec_a>
42000509:\tretw.n

42000600 <rec_b>:
42000600:\tentry\ta1, 24
42000603:\tcall8\t42000500 <rec_a>
42000606:\tcall8\t4200ff00 <outside>
42000609:\tretw.n

42000700 <twin>:
42000700:\tentry\ta1, 16
42000703:\tretw.n
"""

MAIN, BIG, LEAF, HELPER, RADIO, REC_A, REC_B, TWIN = (
    0x42000000, 0x42000100, 0x42000200, 0x42000300, 0x42000400, 0x42000500, 0x42000600, 0x42000700)


@pytest.fixture
def workdir(tmp_path, monkeypatch):
    """A working directory holding the saved disassembly."""
    (tmp_path / "fw.dis").write_text(DISASM, encoding="utf-8")
    monkeypatch.chdir(tmp_path)
    return tmp_path


def test_l32r_literal_reads_symbolic_and_plain_values():
    assert sr.l32r_literal("42000003:\tl32r\ta8, 41fff000 <_stext+0x10> (42000300 <helper>)") == 0x42000300
    assert sr.l32r_literal("42000103:\tl32r\ta8, 41fff004 <_stext+0x14> (10000)") == 0x10000
    # A symbol holding "> (" is skipped back over to the real value.
    assert sr.l32r_literal("0:\tl32r\ta8, 4 <a> (b> (10 <x>)") == 0x10


def test_l32r_literal_refuses_other_lines():
    assert sr.l32r_literal("42000006:\tcall8\t42000100 <big>") is None
    assert sr.l32r_literal("0:\tl32r\ta8, 4 <a> (10 <x>") is None, "no closing parenthesis"
    assert sr.l32r_literal("0:\tl32r\ta8, 4 <a> (zz)") is None, "not hex"
    assert sr.l32r_literal("0:\tl32r\ta8, 4 <a> (10 x)") is None, "junk after the value"
    assert sr.l32r_literal("0:\tl32r\ta8, 4 <a> (10)x)") is None
    assert sr.l32r_literal("0:\tl32r\ta8, 4 <a>)") is None, "no value at all"


def test_is_poll_matches_only_task_poll_functions():
    assert sr.is_poll(POLL_MAIN)
    assert not sr.is_poll("<embassy_executor::raw::TaskStorage<x>>::spawn")
    assert not sr.is_poll("core::future::poll")


def test_confine_keeps_paths_under_the_base(tmp_path):
    (tmp_path / "sub").mkdir()
    assert sr.confine("sub/fw.elf", str(tmp_path)) == os.path.join(os.path.realpath(tmp_path), "sub", "fw.elf")
    with pytest.raises(ValueError, match="outside"):
        sr.confine("../escape", str(tmp_path / "sub"))
    with pytest.raises(ValueError, match="outside"):
        sr.confine(os.path.realpath(tmp_path), str(tmp_path / "sub"))


def test_confine_refuses_a_symlink_out(tmp_path):
    inner = tmp_path / "inner"
    inner.mkdir()
    (inner / "link").symlink_to(tmp_path)
    with pytest.raises(ValueError, match="outside"):
        sr.confine("link/fw.elf", str(inner))


def test_find_objdump_only_takes_known_names_on_path(tmp_path, monkeypatch):
    with pytest.raises(ValueError, match="unsupported objdump"):
        sr.find_objdump("/bin/sh")
    monkeypatch.setenv("PATH", str(tmp_path))
    with pytest.raises(ValueError, match="not found on PATH"):
        sr.find_objdump("llvm-objdump")
    tool = tmp_path / "llvm-objdump"
    tool.write_text("#!/bin/sh\n", encoding="utf-8")
    tool.chmod(stat.S_IRWXU)
    assert sr.find_objdump("llvm-objdump") == str(tool)


def test_elf_arg_is_absolute_and_plain(workdir):
    assert sr.elf_arg("fw.elf") == os.path.join(os.path.realpath(workdir), "fw.elf")
    with pytest.raises(ValueError, match="unsupported characters"):
        sr.elf_arg("fw;rm.elf")
    with pytest.raises(ValueError, match="outside"):
        sr.elf_arg("../fw.elf")


def test_parse_frames_and_callees(workdir):
    names, frames, refs = sr.parse("unused.elf", "llvm-objdump", "fw.dis")
    assert names[LEAF] == "leaf"
    assert names[MAIN] == POLL_MAIN
    assert frames == {MAIN: 48, BIG: 32 + 0x10000, LEAF: 16, HELPER: 64, RADIO: 32, REC_A: 16, REC_B: 24, TWIN: 16}
    # The function pointer to helper counts; the literal 0x10000 is no function.
    assert refs[MAIN] == {BIG, HELPER}
    assert refs[BIG] == {LEAF}
    assert refs[HELPER] == {LEAF, TWIN}
    assert refs[LEAF] == set()
    # Spawning stores the main poll address: never a callee. Self-calls and
    # targets outside the listing are dropped too.
    assert refs[RADIO] == {REC_A}
    assert refs[REC_A] == {REC_B}
    assert refs[REC_B] == {REC_A}


def test_prologue_gives_up_without_movsp():
    frames = {1: 0}
    assert sr.prologue_step("0:\tmov.n\ta7, a1", 0, 0, None, frames, 1) == (0, 0, None), "waits for entry"
    state, seen, lit = sr.prologue_step("0:\tentry\ta1, 32", 0, 0, None, frames, 1)
    assert (state, frames[1]) == (1, 32)
    for _ in range(4):
        state, seen, lit = sr.prologue_step("0:\tnop", state, seen, lit, frames, 1)
    assert state == 2, "the movsp window is four lines"
    assert sr.prologue_step("0:\tmovsp\ta1, a8", state, seen, lit, frames, 1) == (2, seen, lit)
    assert frames[1] == 32


def test_deepest_chain_and_recursion_cut(workdir):
    _, frames, refs = sr.parse("unused.elf", "llvm-objdump", "fw.dis")
    memo, cycles = {}, set()
    assert sr.deepest(MAIN, frames, refs, memo, set(), cycles) == (48 + 32 + 0x10000 + 16, [MAIN, BIG, LEAF])
    assert sr.deepest(RADIO, frames, refs, memo, set(), cycles) == (32 + 16 + 24, [RADIO, REC_A, REC_B])
    assert cycles == {(REC_B, REC_A)}
    total, chain = sr.deepest(HELPER, frames, refs, memo, set(), cycles)
    assert total == 64 + 16, "the first of two equally deep callees is kept"
    assert chain[0] == HELPER
    assert chain[1] in (LEAF, TWIN)


def _main(monkeypatch, capsys, *argv):
    monkeypatch.setattr(sys, "argv", ["stack-report.py", *argv])
    assert sr.main() == 0
    return capsys.readouterr().out


def test_main_reports_tasks_deepest_first(workdir, monkeypatch, capsys):
    out = _main(monkeypatch, capsys, "fw.elf", "--disasm", "fw.dis", "--chain", "2", "--frames", "2")
    lines = out.splitlines()
    assert lines[0] == f"{48 + 32 + 0x10000 + 16:6d}  app::main"
    assert lines[1] == f"        {48:6d}  {POLL_MAIN[:100]}"
    assert lines[2] == f"        {32 + 0x10000:6d}  big"
    assert lines[3] == f"{72:6d}  radio::radio"
    assert "1 recursive edge(s) cut, e.g. rec_b -> rec_a" in out
    assert out.endswith(f"largest frames:\n{32 + 0x10000:6d}  big\n{64:6d}  helper\n")


def test_main_extra_root(workdir, monkeypatch, capsys):
    out = _main(monkeypatch, capsys, "fw.elf", "--disasm", "fw.dis", "--root", "help", "--root", "leaf")
    assert f"{64 + 16:6d}  helper\n" in out
    assert f"{16:6d}  leaf\n" in out
    assert "largest frames" not in out


def test_main_without_recursion_prints_no_cycle_line(workdir, monkeypatch, capsys):
    text = DISASM.split("42000400 <")[0]
    (workdir / "small.dis").write_text(text, encoding="utf-8")
    out = _main(monkeypatch, capsys, "fw.elf", "--disasm", "small.dis")
    assert "recursive" not in out
    assert out.splitlines()[0].endswith("app::main")


def test_main_runs_objdump_on_the_elf(workdir, monkeypatch, capsys):
    """Without --disasm the named disassembler is run on the confined ELF path."""
    bindir = workdir / "bin"
    bindir.mkdir()
    tool = bindir / "xtensa-esp-elf-objdump"
    log = workdir / "args.txt"
    tool.write_text(
        f"#!{sys.executable}\n"
        "import pathlib, sys\n"
        f"pathlib.Path({str(log)!r}).write_text('\\n'.join(sys.argv[1:]) + '\\n')\n"
        f"sys.stdout.write(pathlib.Path({str(workdir / 'fw.dis')!r}).read_text())\n",
        encoding="utf-8",
    )
    tool.chmod(stat.S_IRWXU)
    monkeypatch.setenv("PATH", str(bindir))
    out = _main(monkeypatch, capsys, "fw.elf", "--objdump", "xtensa-esp-elf-objdump")
    assert "app::main" in out
    elf = os.path.join(os.path.realpath(workdir), "fw.elf")
    assert log.read_text(encoding="utf-8").splitlines() == ["-d", "--no-show-raw-insn", "-C", "--", elf]


def test_main_refuses_bad_input_with_usage_error(workdir, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["stack-report.py", "../fw.elf", "--disasm", "../fw.dis"])
    with pytest.raises(SystemExit) as exit_info:
        sr.main()
    assert exit_info.value.code == 2
    assert "resolves outside" in capsys.readouterr().err


def test_script_entry_point_exits_with_main_status(workdir, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", [str(SCRIPT), "fw.elf", "--disasm", "fw.dis"])
    with pytest.raises(SystemExit) as exit_info:
        runpy.run_path(str(SCRIPT), run_name="__main__")
    assert exit_info.value.code == 0
    assert "app::main" in capsys.readouterr().out
