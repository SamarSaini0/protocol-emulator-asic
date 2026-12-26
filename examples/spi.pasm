; SPI controller, full duplex, MSB first, all four modes.
; Pins: MOSI uo0, SCK uo1, CS uo2 (active low), MISO uio0
; Mode: CPOL picks the idle clock level. MOSI and MISO are both stable around either
;       clock edge, so the same program serves CPHA 0 and CPHA 1.
; Host: push value << (16 - BITS). Each word is one CS-framed transfer.
;       The reply is in the low BITS bits of the RX word. Read it, or the FIFO fills and SPI stops.
.program spi
.define CLOCK 50000000
.define SCK   1000000
.define BITS  8
.define CPOL  0
.define IDLE  CPOL              ; CS low, clock idle
.define ACTIVE CPOL ^ 1         ; CS low, clock active
.define OFF   2 | CPOL          ; CS high, clock idle
.clkdiv CLOCK / (SCK * 8)       ; 8 ticks per bit
.in_base uio0
.out_base uo0
.set_base uo1
.set_count 2
.in left auto BITS
.out left auto BITS
.init set pins, OFF

    set x, BITS - 1
bit:
    out pins, 1                 ; waits here, CS high, when there is no data
    set pins, IDLE [1]
    set pins, ACTIVE [1]
    in pins, 1
    set pins, IDLE
    jmp x--, bit
    set pins, OFF [1]
