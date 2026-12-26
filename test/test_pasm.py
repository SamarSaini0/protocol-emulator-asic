"""Tests for tools/pasm.py. Run from the repo root:  python -m pytest test/test_pasm.py

The simulation tests load the assembler's output into the real Verilog (needs iverilog).
"""
import pathlib
import shutil
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import pasm  # noqa: E402


# Expected words worked out by hand from the encoding comment in pio_core.v
@pytest.mark.parametrize("text,word", [
    ("jmp 0", 0x0000), ("jmp !x, 3", 0x0043), ("jmp x--, 31", 0x009F), ("jmp x != y, 1", 0x0141),
    ("jmp !pin, 2 [1]", 0x03C2), ("wait 1, ui0", 0x2100), ("wait 0 pin uio1 [2]", 0x2490),
    ("in pins, 1", 0x4001), ("in ui, 16", 0x41D0), ("out pins, 1 [7]", 0x6E01),
    ("out uio, 8", 0x61C8), ("set x, 7 [10]", 0x9447), ("set pindirs, 0b10110", 0x8116),
    ("mov y, !x", 0xA092), ("mov y, ::x", 0xA0A2), ("mov osr, isr", 0xA1CC), ("nop [15]", 0xBE84),
    (".word 0xBEEF", 0xBEEF),
])
def test_encoding(text, word):
    assert pasm.encode(text, {}) == word


def test_every_word_survives_disassembly():
    real = 0
    for w in range(0x10000):
        text = pasm.decode(w)
        real += not text.startswith(".word")
        assert pasm.encode(text, {}) == w
    # per delay value: jmp 8*32, wait 2*15, in 8*16, out 8*16, set 5*32, mov 8*3*8
    assert real == 16 * (256 + 30 + 128 + 128 + 160 + 192)


@pytest.mark.parametrize("src,message", [
    ("nop\n" * 33, "line 33: program is longer than 32"), ("nop [16]", "delay must be 0 to 15"),
    ("nop\njmp nowhere", "line 2: unknown name 'nowhere'"), ("jmp 5", "jmp target"),
    ("set x, 32", "set value"), ("in pins, 0", "bit count"), ("out pins, 17", "bit count"),
    ("a: nop\na: nop", "defined twice"), ("push", "unknown instruction"), ("wait 1, ui7", "ui7"),
    ("wait 1, uo0", "not an input"), (".out_base ui0\nnop", "not an output"), ("", "no instructions"),
    (".clkdiv 0.5\nnop", "clock divider"), (".init out pins, 1\nnop", ".init only"), ("set isr, 1", "not a valid"),
    (".foo\nnop", "unknown directive"), ("mov x", "wrong operands"), ("set x, 1/0", "cannot understand"),
    ("set x, __import__('os')", "cannot understand"),
])
def test_errors(src, message):
    with pytest.raises(pasm.AsmError) as e:
        pasm.assemble(src)
    assert message in str(e.value)


def test_config_registers():
    p = pasm.assemble("""
        .in_base uio0
        .out_base uo2
        .set_base uio1
        .jmp_pin ui3
        .set_count 2
        .in left auto 9
        .out right manual
        .clkdiv 2.5
        nop
        .wrap_target
        nop
        nop
        .wrap
        nop
    """)
    assert p.config() == {1: 2, 2: 128, 3: 0x3928, 4: 0x2609, 5: 1 << 8 | 2 << 3 | 2}


def test_warnings():
    assert "freeze" in pasm.assemble("wait 1, ui0").warnings[0]
    assert "does not fit" in pasm.assemble(".set_count 1\nset pins, 2").warnings[0]
    assert "uo7" in pasm.assemble(".out_base uo7\nout pins, 1").warnings[0]


def test_command_line(tmp_path, capsys):
    src, out = tmp_path / "a.pasm", tmp_path / "a.hex"
    src.write_text(".define N 1\nset x, N")
    assert pasm.main([str(src), "--hex", str(out), "-D", "N=9"]) == 0
    assert out.read_text().split() == ["8049"] + ["0000"] * 31
    assert pasm.main(["--disasm", str(out)]) == 0
    assert "set x, 9" in capsys.readouterr().out
    src.write_text("bogus")
    assert pasm.main([str(src)]) == 1


@pytest.mark.skipif(not shutil.which("iverilog"), reason="iverilog not installed")
@pytest.mark.parametrize("name,defines,plus", [
    ("uart_tx", {}, []), ("uart_rx", {}, []), ("i2c", {}, []),
    *[("spi", {"CPOL": o}, [f"+cpol={o}", f"+cpha={a}"]) for o in (0, 1) for a in (0, 1)],
])
def test_example_on_hardware(tmp_path, name, defines, plus):
    p = pasm.assemble((ROOT / "examples" / f"{name}.pasm").read_text(), defines)
    assert not p.warnings
    (tmp_path / "p.spi").write_text(p.spi_text())
    src = [ROOT / "src" / f for f in ("pio_core.v", "pio_fifo.v", "pio_clkdiv.v", "tt_um_minimal_isa.v")]
    subprocess.run(["iverilog", "-g2012", "-o", tmp_path / "sim", *src, ROOT / "test" / "tb_pasm.v"], check=True)
    r = subprocess.run(["vvp", "sim", "+frames=p.spi", f"+test={name}", *plus],
                       cwd=tmp_path, capture_output=True, text=True, timeout=300)
    print(r.stdout)
    assert r.returncode == 0 and "PASS" in r.stdout and "FAIL" not in r.stdout
