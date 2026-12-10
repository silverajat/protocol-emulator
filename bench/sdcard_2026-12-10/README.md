# SPI to a real device: reading an SD card's identity (10 Dec 2026)

The LED board's FPGA plays the chip at 27 MHz. One engine runs `spi_byte.pio` (SPI mode 0, chip
select controlled per byte by the host) and `pe.py sdcard --khz 100` walks the SD card's SPI start-up:
CMD0, CMD8, ACMD41, CMD58, then reads the CID and CSD registers. Read-only: no block is read or written.

| | |
|---|---|
| Card | SanDisk microSD in its full-size SD adapter, header pins taped to the adapter's pads |
| Wiring | J3 pin 5 SCK, 6 CS, 7 MOSI (card CMD), 8 MISO (card DAT0, 5 kOhm pull-up), 3.3 V and GND from J2 |
| Result | maker 0x03 SanDisk, OEM "WD", product "SH32G" rev 8.0, serial 567724e6, made 2020-02, 31.9 GB SDHC |

`first_read_console.txt` is the first successful read; `filmed_read_console.txt` is the take in the video
(same card, same serial). The first attempts got no answer (R1 = 0xFF): a loopback test (`--loop`, J3
pin 7 jumpered to pin 8) proved the chip side, so the fault was the taped contacts on the adapter.
