#!/usr/bin/env python3
"""pasm v0.1 - assembler / disassembler for the 16-bit ISA in src/pio_core.v.

    python tools/pasm.py examples/uart_tx.pasm                 print a listing
    python tools/pasm.py prog.pasm --hex prog.hex --spi prog.spi
    python tools/pasm.py prog.pasm -D BAUD=9600                override a .define
    python tools/pasm.py --disasm prog.hex

Needs only the Python standard library. See tools/README.md for the language.
"""
import argparse
import ast
import operator
import re
import sys

__version__ = "0.1"

MAX_WORDS = 32

JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "pin": 6, "!pin": 7}
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "isr": 4, "osr": 5, "uio": 6, "ui": 7}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6, "uio": 7}
SET_DST = {"pins": 0, "x": 1, "y": 2, "uio": 3, "pindirs": 4}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "uio": 3, "pindirs": 4, "pc": 5, "isr": 6, "osr": 7}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 4, "pindirs": 5, "isr": 6, "osr": 7}
MOV_OP = {"": 0, "!": 1, "~": 1, "::": 2}

# Host configuration register addresses (tt_um_minimal_isa.v)
CTRL, DIV_INT, DIV_FRAC, PINCTRL, SHIFTCTRL, WRAP, EXEC = range(7)

NAME = r"[A-Za-z_]\w*"


class AsmError(Exception):
    def __init__(self, msg, line=None):
        super().__init__(f"line {line}: {msg}" if line else msg)


# --------------------------------------------------------------- expressions
_BIN = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
        ast.Div: operator.truediv, ast.Mod: operator.mod, ast.LShift: operator.lshift,
        ast.RShift: operator.rshift, ast.BitAnd: operator.and_, ast.BitOr: operator.or_,
        ast.BitXor: operator.xor}
_UN = {ast.USub: operator.neg, ast.UAdd: operator.pos, ast.Invert: operator.invert}


def evaluate(text, symbols):
    """Evaluate an arithmetic expression. Never uses eval()."""
    def walk(n):
        if isinstance(n, ast.Constant) and type(n.value) in (int, float):
            return n.value
        if isinstance(n, ast.Name):
            if n.id not in symbols:
                raise AsmError(f"unknown name '{n.id}'")
            return symbols[n.id]
        if isinstance(n, ast.BinOp) and type(n.op) in _BIN:
            a, b = walk(n.left), walk(n.right)
            if isinstance(n.op, ast.LShift) and isinstance(b, int) and b > 64:
                raise AsmError("shift amount is too large")
            return _BIN[type(n.op)](a, b)
        if isinstance(n, ast.UnaryOp) and type(n.op) in _UN:
            return _UN[type(n.op)](walk(n.operand))
        raise AsmError(f"cannot understand '{text.strip()}'")
    try:
        return walk(ast.parse(text.strip(), mode="eval").body)
    except (SyntaxError, ValueError, TypeError, ZeroDivisionError, OverflowError, RecursionError):
        raise AsmError(f"cannot understand '{text.strip()}'") from None


def integer(text, symbols, lo, hi, what):
    v = evaluate(text, symbols)
    if isinstance(v, float) and v.is_integer():
        v = int(v)
    if not isinstance(v, int):
        raise AsmError(f"{what} must be a whole number, got {v}")
    if not lo <= v <= hi:
        raise AsmError(f"{what} must be {lo} to {hi}, got {v}")
    return v


def pin_number(text, symbols, direction):
    """Pin name or number -> 0..15. Inputs are ui/uio, outputs are uo/uio."""
    low = "ui" if direction == "in" else "uo"
    m = re.fullmatch(r"(uio|ui|uo)(\d+)", text.strip().lower())
    if m:
        bank, n = m[1], int(m[2])
        if n > 7:
            raise AsmError(f"no such pin '{text.strip()}'")
        if bank not in (low, "uio"):
            raise AsmError(f"{text.strip()} is not an {direction}put pin")
        v = n + (8 if bank == "uio" else 0)
    else:
        v = integer(text, symbols, 0, 15, "pin")
    if direction == "in" and v == 7:
        raise AsmError("ui7 is the host enable line and always reads 0 in a program")
    return v


def lookup(table, key, what):
    k = key.strip().lower()
    if k not in table:
        raise AsmError(f"'{key.strip()}' is not a valid {what} (use {', '.join(t for t in table if t)})")
    return table[k]


def operands(text, lo, hi, op):
    parts = [p.strip() for p in text.split(",")] if text.strip() else []
    if not lo <= len(parts) <= hi or "" in parts:
        raise AsmError(f"wrong operands for '{op}'")
    return parts


# --------------------------------------------------------------- instructions
def encode(text, symbols, jmp_limit=MAX_WORDS):
    """Encode one instruction (no label, no comment) to a 16-bit word."""
    delay = 0
    m = re.fullmatch(r"(.*?)\s*\[(.*)\]", text)
    if m:
        text, delay = m[1], integer(m[2], symbols, 0, 15, "delay")
    op, _, rest = text.strip().partition(" ")
    op, rest = op.lower(), rest.strip()

    if op == ".word":
        if m:
            raise AsmError("'.word' takes no delay")
        return integer(rest, symbols, 0, 0xFFFF, "word")
    if op == "nop":
        operands(rest, 0, 0, op)
        op, rest = "mov", "y, y"

    if op == "jmp":
        p = operands(rest, 1, 2, op)
        cond = lookup(JMP_COND, re.sub(r"\s", "", p[0]), "jmp condition") if len(p) == 2 else 0
        code, body = 0, cond << 6 | integer(p[-1], symbols, 0, jmp_limit - 1, "jmp target")
    elif op == "wait":
        w = re.fullmatch(r"(\S+?)\s*[,\s]\s*(?:pin\s+)?(\S+)", rest)
        if not w:
            raise AsmError("wrong operands for 'wait' (example: wait 0, uio0)")
        code = 1
        body = integer(w[1], symbols, 0, 1, "wait level") << 8 | pin_number(w[2], symbols, "in") << 4
    elif op in ("in", "out"):
        a, n = operands(rest, 2, 2, op)
        code = 2 if op == "in" else 3
        sel = lookup(IN_SRC, a, "in source") if op == "in" else lookup(OUT_DST, a, "out destination")
        body = sel << 6 | integer(n, symbols, 1, 16, "bit count")
    elif op == "set":
        a, v = operands(rest, 2, 2, op)
        code, body = 4, lookup(SET_DST, a, "set destination") << 6 | integer(v, symbols, 0, 31, "set value")
    elif op == "mov":
        a, s = operands(rest, 2, 2, op)
        s = re.fullmatch(r"(!|~|::)?\s*(.*)", s)
        code = 5
        body = (lookup(MOV_DST, a, "mov destination") << 6 | MOV_OP[s[1] or ""] << 4
                | lookup(MOV_SRC, s[2], "mov source") << 1)
    else:
        raise AsmError(f"unknown instruction '{op}'")
    return code << 13 | delay << 9 | body


def decode(word):
    """Disassemble one word. Words the assembler never produces come back as .word."""
    if not 0 <= word <= 0xFFFF:
        raise AsmError(f"{word:#x} is not a 16-bit word")

    def name(table, v):
        return next((k for k, x in table.items() if x == v), "?")
    op, delay, sub, imm = word >> 13, word >> 9 & 15, word >> 6 & 7, word & 31
    if op == 0:
        text = f"jmp {name(JMP_COND, sub)}, {imm}" if sub else f"jmp {imm}"
    elif op == 1:
        pin = word >> 4 & 15
        text = f"wait {word >> 8 & 1}, {'uio' if pin > 7 else 'ui'}{pin & 7}"
    elif op == 2:
        text = f"in {name(IN_SRC, sub)}, {imm}"
    elif op == 3:
        text = f"out {name(OUT_DST, sub)}, {imm}"
    elif op == 4:
        text = f"set {name(SET_DST, sub)}, {imm}"
    elif op == 5:
        prefix = {0: "", 1: "!", 2: "::"}.get(word >> 4 & 3, "?")
        text = f"mov {name(MOV_DST, sub)}, {prefix}{name(MOV_SRC, word >> 1 & 7)}"
        if text == "mov y, y":
            text = "nop"
    else:
        text = "?"
    if delay:
        text += f" [{delay}]"
    try:
        if encode(text, {}) == word:
            return text
    except AsmError:
        pass
    return f".word 0x{word:04x}"


# --------------------------------------------------------------- SPI frames
def cfg_frame(reg, value):
    return (0xC0 | reg) << 16 | value


def imem_frame(addr, word):
    return (0x80 | addr) << 16 | word


def push_frame(word):
    """Frame that pushes one word into the TX FIFO."""
    return 0xA0 << 16 | word & 0xFFFF


POP_FRAME = 0x20 << 16     # read one RX word (returned in the low 16 bits)
STATUS_FRAME = 0x21 << 16  # read FIFO levels and flags


class Program:
    def __init__(self):
        self.name = "program"
        self.words, self.source, self.init, self.warnings = [], [], [], []
        self.symbols, self.labels = {}, {}
        self.in_base = self.out_base = self.set_base = self.jmp_pin = 0
        self.set_count = 5
        self.in_right = self.out_right = True
        self.push_thresh = self.pull_thresh = 16      # None = auto push/pull off
        self.div = 256                                # clock divider * 256
        self.wrap_bottom, self.wrap_top = 0, 0

    def config(self):
        """Register address -> value, for everything except CTRL and EXEC."""
        push, pull = self.push_thresh, self.pull_thresh
        return {
            DIV_INT: self.div >> 8,
            DIV_FRAC: self.div & 255,
            PINCTRL: self.jmp_pin << 12 | self.set_base << 8 | self.out_base << 4 | self.in_base,
            SHIFTCTRL: (self.out_right << 13 | self.in_right << 12 | (pull is not None) << 11
                        | (push is not None) << 10 | (pull or 16) << 5 | (push or 16)),
            WRAP: self.wrap_bottom << 8 | self.wrap_top << 3 | self.set_count,
        }

    def load_frames(self, start=True):
        """24-bit SPI frames that stop the core, load this program and start it."""
        f = [cfg_frame(CTRL, 0b110)]             # stop, restart, clear FIFOs
        f.append(cfg_frame(PINCTRL, 0))          # then put every output at 0 / input
        f += [cfg_frame(EXEC, encode(t, {})) for t in
              ("mov pindirs, null", "mov pins, null", "mov uio, null")]
        f += [imem_frame(a, w) for a, w in enumerate(self.words)]
        f += [cfg_frame(r, v) for r, v in self.config().items()]
        f += [cfg_frame(EXEC, w) for w in self.init]
        if start:
            f.append(cfg_frame(CTRL, 1))
        return f

    def hex_text(self):
        padded = self.words + [0] * (MAX_WORDS - len(self.words))
        return "".join(f"{w:04x}\n" for w in padded)

    def spi_text(self):
        return "".join(f"{f:06x}\n" for f in self.load_frames())

    def listing(self):
        at = {}
        for label, a in self.labels.items():
            at.setdefault(a, []).append(label)
        out = [f"; {self.name}: {len(self.words)}/{MAX_WORDS} words, wrap {self.wrap_top} -> "
               f"{self.wrap_bottom}, clock divider {self.div / 256:g}"]
        for a, (w, src) in enumerate(zip(self.words, self.source)):
            out += [f"{l}:" for l in at.get(a, [])]
            out.append(f"  {a:2d}  {w:04x}  {src}")
        return "\n".join(out) + "\n"


# --------------------------------------------------------------- assembler
def assemble(text, defines=None):
    """Assemble source text and return a Program. Raises AsmError."""
    p = Program()
    overrides = dict(defines or {})
    p.symbols.update(overrides)
    code, inits, directives = [], [], []
    wrap_target = wrap = None

    # Pass 1: strip comments, collect labels and .defines
    for no, raw in enumerate(text.splitlines(), 1):
        line = re.split(r";|//", raw, maxsplit=1)[0].strip()
        try:
            m = re.match(rf"({NAME})\s*:(?!:)\s*", line)
            if m:
                if m[1] in p.labels:
                    raise AsmError(f"label '{m[1]}' is defined twice")
                p.labels[m[1]] = len(code)
                line = line[m.end():]
            if not line:
                continue
            line = re.sub(r"\s+", " ", line)
            word, _, rest = line.partition(" ")
            word = word.lower()
            if word == ".define":
                d = re.fullmatch(rf"({NAME}) (.+)", rest)
                if not d:
                    raise AsmError("use: .define NAME value")
                if d[1] not in overrides:
                    if d[1] in p.symbols:
                        raise AsmError(f"'{d[1]}' is defined twice")
                    p.symbols[d[1]] = evaluate(d[2], p.symbols)
            elif word == ".wrap_target":
                if wrap_target is not None:
                    raise AsmError(".wrap_target appears twice")
                wrap_target = len(code)
            elif word == ".wrap":
                if wrap is not None:
                    raise AsmError(".wrap appears twice")
                if not code:
                    raise AsmError(".wrap must come after an instruction")
                wrap = len(code) - 1
            elif word == ".init":
                inits.append((no, rest))
            elif word.startswith(".") and word != ".word":
                directives.append((no, word, rest))
            else:
                code.append((no, line))
                if len(code) > MAX_WORDS:
                    raise AsmError(f"program is longer than {MAX_WORDS} instructions")
        except AsmError as e:
            raise AsmError(str(e), no) from None

    if not code:
        raise AsmError("no instructions found")
    clash = set(p.labels) & set(p.symbols)
    if clash:
        raise AsmError(f"'{min(clash)}' is both a label and a .define")
    if wrap_target is not None and wrap_target >= len(code):
        raise AsmError(".wrap_target must come before an instruction")
    names = {**p.symbols, **p.labels}
    p.wrap_bottom = wrap_target or 0
    p.wrap_top = len(code) - 1 if wrap is None else wrap

    # Pass 2: directives, then instructions
    for no, word, rest in directives:
        try:
            _directive(p, word, rest, names)
        except AsmError as e:
            raise AsmError(str(e), no) from None
    for no, line in code:
        try:
            p.words.append(encode(line, names, len(code)))
            p.source.append(line)
            _check(p, no, p.words[-1], line)
        except AsmError as e:
            raise AsmError(str(e), no) from None
    for no, line in inits:
        try:
            w = encode(line, names, len(code))
            if line.split(" ")[0].lower() not in ("set", "mov", "jmp"):
                raise AsmError(".init only takes set, mov or jmp (others could stall and be lost)")
            if w >> 9 & 15:
                raise AsmError(".init instructions cannot have a delay")
            p.init.append(w)
            _check(p, no, w, line)
        except AsmError as e:
            raise AsmError(str(e), no) from None
    return p


def _directive(p, word, rest, names):
    if word == ".program":
        if not re.fullmatch(NAME, rest):
            raise AsmError("use: .program name")
        p.name = rest
    elif word == ".in_base":
        p.in_base = pin_number(rest, names, "in")
    elif word == ".jmp_pin":
        p.jmp_pin = pin_number(rest, names, "in")
    elif word == ".out_base":
        p.out_base = pin_number(rest, names, "out")
    elif word == ".set_base":
        p.set_base = pin_number(rest, names, "out")
    elif word == ".set_count":
        p.set_count = integer(rest, names, 1, 5, "set count")
    elif word == ".clkdiv":
        v = evaluate(rest, names)
        fixed = round(v * 256)
        if not 256 <= fixed <= 0xFFFFFF:
            raise AsmError(f"clock divider must be 1 to 65535.996, got {v:g}")
        p.div = fixed
    elif word in (".in", ".out"):
        m = re.fullmatch(r"(left|right) (?:auto (.+)|(manual))", rest, re.I)
        if not m:
            raise AsmError(f"use: {word} left|right auto N   or   {word} left|right manual")
        right = m[1].lower() == "right"
        thresh = None if m[3] else integer(m[2], names, 1, 16, "threshold")
        if word == ".in":
            p.in_right, p.push_thresh = right, thresh
        else:
            p.out_right, p.pull_thresh = right, thresh
    else:
        raise AsmError(f"unknown directive '{word}'")


def _check(p, no, w, line):
    """Warn about code that is legal but probably not what was meant."""
    def warn(msg):
        p.warnings.append(f"line {no}: {msg}")
    if line.lower().startswith(".word"):
        return
    op, sub, imm = w >> 13, w >> 6 & 7, w & 31
    frozen = "ui pins freeze while the host is talking over SPI; prefer uio pins"
    if op == 1 and w >> 4 & 15 < 8:
        warn(frozen)
    if op == 0 and sub >= 6 and p.jmp_pin < 8:
        warn(frozen)
    if op == 2 and (sub == 7 or sub == 0 and p.in_base < 8):
        warn(frozen)
    if op == 2 and p.push_thresh is None:
        warn("auto push is off, so nothing moves data from ISR to the RX FIFO")
    if op == 3 and p.pull_thresh is None:
        warn("auto pull is off, so nothing moves data from the TX FIFO to OSR")
    if op == 4 and sub in (0, 3, 4) and imm >> p.set_count:
        warn(f"value {imm} does not fit in .set_count {p.set_count}; upper bits are ignored")
    if op == 5 and sub == 0 and p.out_base & 7:
        warn("mov pins writes a whole 8-pin bank and ignores the low bits of .out_base")
    span = (p.out_base, imm) if op == 3 and sub == 0 else \
        (p.set_base, p.set_count) if op == 4 and sub == 0 else None
    if span and 7 in {(span[0] + i) % 16 for i in range(span[1])}:
        warn("uo7 is taken over by the host's data line while the host is talking")


def disassemble(words):
    return "".join(f"    {decode(w):<24}; {a:2d}  {w:04x}\n" for a, w in enumerate(words))


# --------------------------------------------------------------- command line
def main(argv=None):
    ap = argparse.ArgumentParser(description="Assembler for the protocol emulator ISA")
    ap.add_argument("--version", action="version", version=f"pasm v{__version__}")
    ap.add_argument("file", help="source file, or a hex file with --disasm")
    ap.add_argument("--hex", metavar="FILE", help="write 32 words of instruction memory ($readmemh)")
    ap.add_argument("--spi", metavar="FILE", help="write the 24-bit SPI frames that load and start it")
    ap.add_argument("-D", action="append", default=[], metavar="NAME=VALUE", help="override a .define")
    ap.add_argument("--disasm", action="store_true", help="turn a hex file back into assembly")
    a = ap.parse_args(argv)
    try:
        with open(a.file, encoding="utf-8") as f:
            text = f.read()
        if a.disasm:
            try:
                words = [int(t, 16) for t in text.split()]
            except ValueError:
                raise AsmError("not a hex file") from None
            sys.stdout.write(disassemble(words))
            return 0
        defines = {}
        for d in a.D:
            m = re.fullmatch(rf"({NAME})=(.+)", d)
            if not m:
                raise AsmError(f"use -D NAME=VALUE, got '{d}'")
            defines[m[1]] = evaluate(m[2], defines)
        p = assemble(text, defines)
        for w in p.warnings:
            print(f"{a.file}: warning: {w}", file=sys.stderr)
        for path, body in ((a.hex, p.hex_text()), (a.spi, p.spi_text())):
            if path:
                with open(path, "w", encoding="ascii") as f:
                    f.write(body)
        if not (a.hex or a.spi):
            sys.stdout.write(p.listing())
        return 0
    except (AsmError, OSError, UnicodeDecodeError) as e:
        print(f"{a.file}: error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
