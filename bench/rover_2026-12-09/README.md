# Rover lab session, 9 Dec 2026

Bench: LED board (GW2AR FPGA playing the chip) -> CAN transceiver -> rover steering bus
(CubeMars AK45-36, servo mode, 250 kbit/s, extended frames, driver ID 116). USB-CAN dongle
(UTC-T01, enumerates as PEAK PCAN-USB) with PCAN-View as an independent third-party tool.

| File | What |
|---|---|
| servo_log_first_move.csv | first ever chip-commanded move of the steering motor |
| servo_log_1796795810.csv | hero steering run (position-velocity mode, small back-and-forth) |
| remote_log_1796796041.csv | projector IR remote -> chip -> steering steps |
| emu_log_1796801515.csv | chip as fake motor 117, take 1 (dongle contact dropped mid-run) |
| emu_log_1796801757.csv | chip as fake motor 117, take 2: 4 commands from PCAN-View obeyed, faults at 60/70/80/90 s |
| emu_log_1796802082.csv | take 3 with --mirror 116: commands to fake 117 passed on to the real wheel |
| *_console.txt | console output of takes 2 and 3 |

Scripts are in sw/rover/. Notes: motor reports status every 200 ms; position limited to roughly
0-25 deg by its configuration; the dongle's terminal is a pluggable screw header (dupont jumpers
make intermittent contact, use the screw plug).
| discover_console.txt | unknown-bus discovery: chip finds 250 kbit/s on its own and identifies motor 116 (listen only) |
