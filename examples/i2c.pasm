; I2C controller: write, read, repeated START, ACK/NACK and clock stretching.
; Pins: SDA uio0, SCL uio1, both open drain with external pull-ups.
;       "mov pindirs" writes the whole bank, so leave uio2-uio7 as inputs.
; Host: push one word per byte, sent from the top bit down:
;       bit 15     1 = send START first
;       bits 14:7  data byte, inverted (0xFF inverted = 0x00 to read a byte)
;       bit 6      0 = release SDA for the ACK (writes, or NACK the last read), 1 = ACK a read
;       bits 5:4   11 = send STOP after, 00 = keep the bus
;       Each RX word is (byte << 1) | ack, where ack 0 means acknowledged.
;       Read it every time, or the FIFO fills and the bus stops.
; Repeated START: leave STOP at 00, then set the START bit on the next word.
.program i2c
.define CLOCK 50000000
.define TICK  1000000           ; 11 ticks per bit: 1000000 -> 91 kHz, 4400000 -> 400 kHz
.clkdiv CLOCK / TICK
.in_base uio0
.out_base uio0
.set_base uio1
.set_count 1
.in left auto 9
.out left auto 12

next:
    out y, 1                    ; START flag; waits here for data
    jmp !y, byte
    mov pindirs, null [4]       ; both high (needed for a repeated START)
    mov pindirs, y [4]          ; y = 1: SDA low while SCL is high = START
byte:
    set x, 8                    ; 8 data bits + ACK
bit:
    set pindirs, 1 [2]          ; SCL low
    out pindirs, 1 [2]          ; SDA: 1 = pull low, 0 = release
    set pindirs, 0              ; release SCL
    wait 1, uio1 [1]            ; the target may hold it low
    in pins, 1
    jmp x--, bit
    set pindirs, 1 [2]          ; SCL low
    out y, 1                    ; STOP flag
    out pindirs, 1 [2]          ; SDA low if stopping
    jmp !y, next
    mov pindirs, y [4]          ; SCL high, SDA still low
    mov pindirs, null [5]       ; SDA high = STOP
