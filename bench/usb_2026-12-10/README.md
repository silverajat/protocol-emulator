# The chip as a USB keyboard on a real laptop (10 Dec 2026)

Low-speed USB (1.5 Mbit/s) was a stretch goal of the challenge, and the chip has no USB hardware.
`usb_dev_rx.pio` (engine 0) and `usb_dev_tx.pio` (engines 1 and 2, driving D+ and D-) make it a USB
HID keyboard; the laptop side (`sw/pemu/usb.py`, `pe.py usbkbd`) answers the host's requests by
pre-loading each packet. The LED board's FPGA plays the chip at 27 MHz.

| | |
|---|---|
| Host | Windows 11 laptop, USB-C port |
| Wiring | cut USB-C cable: D- (white) J3 pin 3, D+ (green) J3 pin 4, CC (blue) 5k to GND, braid to GND, 5 V left unconnected; 1.55k (1k + 330 + 220) from D- to J3 pin 8 (ATTACH: the chip switches its pull-up on); 2k from D+ to GND (overrides the FPGA's weak pull-up on that pin) |
| Result | `first_enumeration_windows.txt`: Windows read the device, configuration, string and HID report descriptors, configured it, and the chip typed "hello from my chip!" into Notepad |
| Phone | `samsung_phone_filmed.txt` (the take in the video): a Samsung phone over USB-C, no adapter. 11 requests, then the chip typed into Samsung Notes; the phone's on-screen keyboard disappears the moment it finds the chip |

What went wrong first, and what it taught:
1. The D+ jumper to J3 pin 4 was missing. `usb_diag.py` (edge recorder on both lines) showed
   clean low-speed traffic on D- and nothing on D+ (`wiring_check_d_plus_missing.txt`).
2. Windows got as far as the configuration descriptor, then the laptop link fell over. The chip
   reported every NAKed IN token so the laptop knew when the host wanted the next packet; Windows
   retries thousands of times a second, more than the board's 1 Mbaud link carries, and the
   ESP32 dropped bytes. Fixes: the link reader now reads in bulk and resynchronises, and the NAK
   reports are gone: the laptop pre-loads the next packet as soon as the last one is sent.
3. After several failed attempts Windows ignored the port until the cable was re-plugged.
