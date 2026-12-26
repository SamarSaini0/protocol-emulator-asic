; UART transmitter, 8N1, on uo0.
; Host: push one word per byte = 0x200 | (byte << 1)   (stop bit, 8 data bits, start bit)
.program uart_tx
.define CLOCK 50000000
.define BAUD  115200
.clkdiv CLOCK / (BAUD * 8)      ; 8 ticks per bit
.out_base uo0
.set_base uo0
.set_count 1
.out right auto 10
.init set pins, 1               ; line idles high

    out pins, 1 [7]             ; waits here, line high, when there is no data
