#!/usr/bin/env python3
"""Static stack report for the Xtensa firmware ELF.

Reads `xtensa-esp32s3-elf-objdump -d` output and prints, for every embassy
task's poll function (and any extra roots given with --root), its own
frame and the deepest call chain below it, using the frame sizes from the
windowed-ABI `entry a1, N` prologues (plus the `l32r` / `movsp` sequence
LLVM emits for frames above 32 KiB).

Callees are the direct `call8` targets and every function address loaded by
`l32r` (so calls through a literal are counted; a function pointer that is
only stored is counted too, which can only overestimate). Calls through
pointers computed at run time (trait objects, the executor's task table) are
not seen; each task is therefore reported from its own poll function.
Recursion is cut at the first repeated function and reported.

Usage: stack-report.py ELF [--root SUBSTRING ...] [--chain N] [--frames N] [--disasm FILE]
"""

import argparse
import os
import re
import shutil
import subprocess
import sys

# The disassemblers this report knows how to read. --objdump must name one of
# them; it is looked up on PATH, never taken as a path or a command line.
# What a resolved ELF path may look like on the objdump command line: absolute
# (so never an option) and made of ordinary path characters only.
ELF_ARG = re.compile(r"/[\w ./+@-]*")
OBJDUMPS = ("xtensa-esp32s3-elf-objdump", "xtensa-esp-elf-objdump", "llvm-objdump")

FUNC = re.compile(r"^([0-9a-f]+) <(.*)>:$")
ENTRY = re.compile(r"\bentry\ta1, (0x[0-9a-f]+|\d+)")
L32R_HEAD = re.compile(r"\bl32r\ta\d+, [0-9a-f]+ <")
L32R_HEX = re.compile(r"[0-9a-f]+")
CALL = re.compile(r"\bcall(?:0|4|8|12)\t([0-9a-f]+)")


def _l32r_value_at(line, start, end):
    m = L32R_HEX.match(line, start, end)
    if not m:
        return None
    pos = m.end()
    if pos == end:
        return int(m.group(0), 16)
    if line.startswith(" <", pos) and end - pos >= 3 and line[end - 1] == ">":
        return int(m.group(0), 16)
    return None


def l32r_literal(line):
    """Return the literal value from an `l32r` disassembly line, or None."""
    head = L32R_HEAD.search(line)
    if not head or not line.endswith(")"):
        return None
    end = len(line) - 1
    search_end = end
    while True:
        sep = line.rfind("> (", head.end(), search_end)
        if sep == -1:
            return None
        val = _l32r_value_at(line, sep + 3, end)
        if val is not None:
            return val
        search_end = sep


def is_poll(name):
    """True for an embassy task's poll function."""
    return name.startswith("<embassy_executor::raw::TaskStorage<") and name.endswith(">::poll")


def confine(user_path, base):
    """Resolve user_path against the directory base and refuse anything that
    escapes it (through '..', an absolute path or a symlink). The result is
    absolute, so it can never be mistaken for an option."""
    root = os.path.realpath(base)
    prefix = root if root.endswith(os.sep) else root + os.sep
    resolved = os.path.realpath(os.path.join(root, user_path))
    if not resolved.startswith(prefix):
        raise ValueError("%s resolves outside %s" % (user_path, root))
    return resolved


def find_objdump(name):
    """The absolute path of an allowed disassembler found on PATH."""
    if name not in OBJDUMPS:
        raise ValueError("unsupported objdump %r (expected one of: %s)"
                         % (name, ", ".join(OBJDUMPS)))
    found = shutil.which(name)
    if found is None:
        raise ValueError("%s not found on PATH" % name)
    return found


def elf_arg(elf):
    """The ELF path as a safe objdump argument: resolved under the working
    directory, absolute, and free of shell or option syntax."""
    path = confine(elf, os.getcwd())
    if not ELF_ARG.fullmatch(path):
        raise ValueError("unsupported characters in ELF path %r" % path)
    return path


def read_disasm(elf, objdump, disasm=None):
    """The disassembly text: from the `disasm` file, or objdump of the ELF."""
    if disasm:
        with open(confine(disasm, os.getcwd()), encoding="utf-8") as f:
            return f.read()
    cmd = [find_objdump(objdump), "-d", "--no-show-raw-insn", "-C", "--",
           elf_arg(elf)]
    return subprocess.run(cmd, check=True, capture_output=True,
                          text=True).stdout


def prologue_step(line, state, seen, lit, frames, cur):
    """One line of the frame-size state machine for function `cur`.

    State 0 waits for the `entry` instruction, state 1 watches the next few
    lines for a literal load and the `movsp` that adds it to the frame, and
    state 2 is done. Returns the new (state, seen, lit)."""
    if state == 0:
        m = ENTRY.search(line)
        if m:
            frames[cur] = int(m.group(1), 0)
            return 1, 0, lit
        return state, seen, lit
    if state != 1:
        return state, seen, lit
    seen += 1
    val = l32r_literal(line)
    if val is not None:
        lit = val
    if "movsp\ta1" in line and lit is not None:
        frames[cur] += lit
        return 2, seen, lit
    return (2 if seen >= 4 else state), seen, lit


def parse(elf, objdump, disasm=None):
    out = read_disasm(elf, objdump, disasm)
    names, frames, refs = {}, {}, {}
    cur = None
    state = seen = 0
    lit = None
    for line in out.splitlines():
        m = FUNC.match(line)
        if m:
            cur = int(m.group(1), 16)
            names[cur] = m.group(2)
            frames[cur] = 0
            refs[cur] = set()
            state, lit, seen = 0, None, 0
            continue
        if cur is None:
            continue
        state, seen, lit = prologue_step(line, state, seen, lit, frames, cur)
        val = l32r_literal(line)
        if val is not None:
            refs[cur].add(val)
        for m in CALL.finditer(line):
            refs[cur].add(int(m.group(1), 16))
    # Task poll functions are entered only from the executor (spawning
    # stores their address), so they are roots, never callees.
    polls = {a for a, n in names.items() if is_poll(n)}
    for f in refs:
        refs[f] = {r for r in refs[f] if r in names and r != f and r not in polls}
    return names, frames, refs


def deepest(root, frames, refs, memo, stack, cycles):
    """Deepest chain from `root`: (bytes, [functions])."""
    if root in memo:
        return memo[root]
    stack.add(root)
    best = (0, [])
    for callee in refs[root]:
        if callee in stack:
            cycles.add((root, callee))
            continue
        depth = deepest(callee, frames, refs, memo, stack, cycles)
        if depth[0] > best[0]:
            best = depth
    stack.discard(root)
    result = (frames[root] + best[0], [root] + best[1])
    memo[root] = result
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("elf", help="firmware ELF (under the working directory)")
    ap.add_argument("--objdump", default=OBJDUMPS[0],
                    help="disassembler on PATH, one of: %s" % ", ".join(OBJDUMPS))
    ap.add_argument("--disasm", help="read this saved `objdump -d --no-show-raw-insn -C` "
                    "output (under the working directory) instead of running objdump on ELF")
    ap.add_argument("--root", action="append", default=[],
                    help="extra root: substring of a function name")
    ap.add_argument("--chain", type=int, default=8, help="chain entries shown per root")
    ap.add_argument("--frames", type=int, default=0, help="also list the N largest frames")
    args = ap.parse_args()

    try:
        names, frames, refs = parse(args.elf, args.objdump, args.disasm)
    except ValueError as e:
        # what ap.error() does (usage, message, exit status 2), spelled out so every path below has the names
        ap.print_usage(sys.stderr)
        print(f"{ap.prog}: error: {e}", file=sys.stderr)
        raise SystemExit(2) from e
    roots = [a for a, n in names.items() if is_poll(n)]
    for sub in args.root:
        roots += [a for a, n in names.items() if sub in n and a not in roots]
    memo, cycles = {}, set()
    rows = []
    for r in roots:
        total, chain = deepest(r, frames, refs, memo, set(), cycles)
        rows.append((total, r, chain))
    for total, r, chain in sorted(rows, reverse=True):
        name = re.sub(r"^<embassy_executor::raw::TaskStorage<(.*)>>::poll$", r"\1", names[r])
        name = re.sub(r"::__(\w+)_task::__\w+_inner_function::\{closure#0\}", r"::\1", name)
        print(f"{total:6d}  {name[:110]}")
        for f in chain[: args.chain]:
            print(f"        {frames[f]:6d}  {names[f][:100]}")
    if cycles:
        print(f"\n{len(cycles)} recursive edge(s) cut, e.g. "
              f"{names[next(iter(cycles))[0]][:60]} -> {names[next(iter(cycles))[1]][:60]}")
    if args.frames:
        print("\nlargest frames:")
        for a in sorted(frames, key=frames.get, reverse=True)[: args.frames]:
            print(f"{frames[a]:6d}  {names[a][:120]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
