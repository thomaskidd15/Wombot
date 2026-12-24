# Wombot project files

Collected 23 December 2026. **Orders are on hold. Nothing has been bought and no part of this robot has been built.**

Open `INVENTORY.xlsx` to see every file with its version and status, and what is missing.

| Folder | What is in it | Use it? |
|---|---|---|
| `01-circuit-board` | `current-v1.1`: files for JLCPCB, KiCad project, schematic, rule check. `superseded-v1.0`: the board before the low-battery guard. | Only v1.1, and only after someone qualified has reviewed it |
| `02-3d-design` | Source of the 3D model. `current` is the latest. `older` holds earlier stages. | `current` |
| `03-print-files` | 26 STL files and the print list | Yes. Print `horn_test_print_first.stl` first |
| `04-firmware` | Source code, plus the built program | Yes, on a finished board |
| `05-talking` | `brain.py`, which runs on your computer | Yes |
| `06-training` | NVIDIA Isaac Lab project | Never run on a real RTX computer |
| `07-robot-model` | URDF and MuJoCo model of the robot, joint data | Used by 06 and 08 |
| `08-simulation` | Programs, results and logs behind the walk | For reference |
| `09-pictures-video` | Walking test video, board pictures, your uploads. The board pictures show v1.0, before the low-battery guard. | For reference |
| `10-purchasing` | Two separate workbooks: `one robot` (current) and the five-robot list as it was sent, unchanged. | The one-robot list |
| `11-notes-and-tools` | Working notes, scripts that made the files | For reference |
| `BUILD-GUIDE.md` | First draft of the build steps | Read before buying |

## Known limits
- Walking works only in the simulator. Getting up after a fall and rolling over did **not** work there.
- The motor voltage, wire lengths, camera fit and battery fit are worked out on paper. Nobody has measured them.
- The design needs checking by someone qualified in electronics and lithium batteries before any money is spent on the board.
