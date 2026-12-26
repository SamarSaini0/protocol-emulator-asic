; UART receiver, 8N1, on uio0.
; Host: each RX word holds the byte in its top half: byte = word >> 8
.program uart_rx
.define CLOCK 50000000
.define BAUD  115200
.clkdiv CLOCK / (BAUD * 8)      ; 8 ticks per bit
.in_base uio0
.in right auto 8

start:
    wait 0, uio0                ; start bit
    set x, 7 [10]               ; go to the middle of the first data bit
bit:
    in pins, 1 [6]
    jmp x--, bit
    wait 1, uio0                ; stop bit
