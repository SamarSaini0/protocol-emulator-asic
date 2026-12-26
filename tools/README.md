# pasm v0.1: assembler for the protocol emulator

> **Status: v0.1.** The assembler works for the current ISA, with UART, SPI and I2C examples verified in
> RTL simulation. Chip integration and hardware testing are in progress. Built with AI assistance.

Turns `.pasm` source into the 16-bit words that `src/pio_core.v` executes. Needs Python 3 and nothing else.

```
python tools/pasm.py examples/uart_tx.pasm                      # show a listing
python tools/pasm.py examples/uart_tx.pasm --spi uart.spi       # frames to load the chip
python tools/pasm.py examples/uart_tx.pasm --hex uart.hex       # instruction memory for $readmemh
python tools/pasm.py examples/uart_tx.pasm -D BAUD=9600 --spi uart.spi
python tools/pasm.py --disasm uart.hex
python -m pytest test/test_pasm.py                              # tests
```

## Instructions

Any instruction can end in `[n]` to wait `n` extra ticks (0 to 15).

| Instruction | What it does | Operands |
|---|---|---|
| `jmp [cond,] label` | Jump, always or if `cond` is true | `!x` `x--` `!y` `y--` `x!=y` `pin` `!pin` |
| `wait level, pin` | Stall until the pin is 0 or 1 | `ui0`-`ui6`, `uio0`-`uio7` |
| `in src, bits` | Shift 1-16 bits into ISR | `pins x y null isr osr uio ui` |
| `out dst, bits` | Shift 1-16 bits out of OSR | `pins x y null pindirs pc isr uio` |
| `set dst, value` | Write a constant, 0-31 | `pins x y uio pindirs` |
| `mov dst, src` | Copy. `!src` inverts, `::src` reverses the bits | dst: `pins x y uio pindirs pc isr osr`; src: `pins x y null status pindirs isr osr` |
| `nop` | Do nothing (`mov y, y`) | |
| `.word value` | Raw 16-bit word | |

- `x--` jumps if x is not zero, then decrements. At zero it falls through and x stays 0.
- `x = n` before a `jmp x--` loop runs the loop `n + 1` times.
- `mov pins`, `mov uio` and `mov pindirs` write all 8 pins of a bank.
- `pindirs` only affects uio pins. 1 = output.

## Directives

| Directive | Meaning | Default |
|---|---|---|
| `.program name` | Name shown in the listing | |
| `.define NAME expr` | Constant, can be overridden with `-D` | |
| `.clkdiv expr` | Clock divider, 1 to 65535.996 | 1 |
| `.in_base pin` | First pin for `in pins` / `mov x, pins` | `ui0` |
| `.out_base pin` | First pin for `out pins` / `out pindirs` | `uo0` |
| `.set_base pin` / `.set_count n` | First pin and number of pins (1-5) for `set` | `uo0`, 5 |
| `.jmp_pin pin` | Pin tested by `jmp pin` and `jmp !pin` | `ui0` |
| `.in left\|right auto N` | Shift direction; push ISR to the RX FIFO every N bits | `right auto 16` |
| `.out left\|right auto N` | Shift direction; pull OSR from the TX FIFO every N bits | `right auto 16` |
| `.in` / `.out left\|right manual` | Turn auto push or pull off | |
| `.wrap_target` / `.wrap` | Loop start and end | whole program |
| `.init instr` | Run a `set`, `mov` or `jmp` once before starting | |

Comments start with `;` or `//`. Labels end in `:`. Expressions take `+ - * / % << >> & | ^ ~`,
parentheses, and decimal, `0x` or `0b` numbers.

## Loading the chip

`--spi` writes one 24-bit frame per line, in hex. Send each one MSB first in SPI mode 0, with
`ui7` high for the frame and low between frames (`ui6` = clock, `ui5` = data in, `uo7` = data out).
Keep the SPI clock at or below 1/8 of the chip clock. The frames stop the core, clear the FIFOs,
set all outputs to 0, load the program and settings, run `.init`, and start.

After that:

| Action | Frame |
|---|---|
| Push a word to the program | `A0` + 16-bit word |
| Read a word from the program | `20 0000`, reply in the last 16 bits |
| Read status | `21 0000` |

From Python: `pasm.assemble(text).load_frames()`, `pasm.push_frame(word)`, `pasm.POP_FRAME`.

Both FIFOs hold 4 words. A push to a full TX FIFO is lost, so check status first.
