# Firmware

`src/` and `include/` are the source. `built/` holds the program compiled from exactly this source on 23 December 2026 (999,177 bytes). It compiled without errors. **It has never run on a real board.**

Easiest way to load it: open this folder in VS Code with the PlatformIO extension, connect the robot by USB-C and press the arrow button.

| File in `built/` | Goes to address |
|---|---|
| `bootloader.bin` | 0x0 |
| `partitions.bin` | 0x8000 |
| `firmware.bin` | 0x10000 |

PlatformIO also adds its own small `boot_app0.bin` at 0xe000, which is not included here. Later updates only need `firmware.bin`, sent from the robot's Set up page.

Rules built in: no commands for half a second means stop, motors let go if one goes missing or reaches 55 °C, he sits down on a low battery. These are meant to reduce damage. They have not been tested on hardware.
