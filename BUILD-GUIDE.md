# Wombot build guide, first draft

Written on 23 December 2026 from the design files. **Nobody has followed these steps yet.** Expect to correct them as you go.

## Before you start
- Have the circuit board design reviewed by someone qualified in electronics.
- Lithium batteries can burn. Charge on a hard surface that cannot burn, stay in the room, and never use a swollen or damaged pack.
- Never connect a motor straight to the battery. A full pack is 8.4 V and the motor's limit is 7.4 V.
- The battery plug J1 is live whenever a pack is plugged in, even with the switch off.

## 1. Print
1. Print `horn_test_print_first.stl`. Check that a plastic motor horn drops into it. If not, stop and change the size in the 3D design.
2. Print the rest from `print_list.txt`: 0.6 mm nozzle, PLA at 220 °C. The four files that start with `TPU_` need TPU 95A.
3. One white roll can do every PLA part. The eye lenses must be white.

## 2. Check the bare parts
1. Camera: switch everything off and dry-fit it through the board window into J3. The head must be under 9.0 mm wide.
2. Screws: M2 self-tapping, head 4.2 mm wide or less.
3. Charger adapter: check with a multimeter that + goes to + and − to −.

## 3. First power-up, with NO motors plugged in
1. Look the board over for solder bridges.
2. Plug in USB-C only. Load the program from `04-firmware`.
3. Unplug USB. Check the battery's + and − against the marks beside J1. Plug it in and switch on.
4. Measure the middle pin of a left motor plug and a right motor plug. Each should read **5.8 to 6.1 V** when the motors are switched on from the Set up page. If it reads more, unplug and stop.

## 4. Number the motors, one at a time
Connect your phone to the robot's own Wi-Fi and open the Set up page. All 12 motors arrive as number 1, so plug in **one motor at a time**, tap its name and wait for the tick.

| Joint | Left: plug, number | Right: plug, number |
|---|---|---|
| Turn | L1, 1 | R1, 6 |
| Tilt | L2, 2 | R2, 7 |
| Hip | L3, 3 | R3, 8 |
| Knee | L4, 4 | R4, 9 |
| Ankle | L5, 5 | R5, 10 |
| Arm | L6, 11 | R6, 12 |

All six plugs on a side carry the same signals, so a motor works in any of them. The table only keeps the wires tidy. "Left" is the robot's own left.

Run the angle test on one motor first: move from count 205 to 819. About 180° is right. About 108° means the motor is the wrong version.

## 5. Build
1. Plug in all 12 motors with no horns fitted and tap **Centre all motors**.
2. Fit the horns with the legs straight and the arms 30° forward.
3. Screw the motors into the printed parts: 31 screws of M2 × 8 and 26 of M2 × 5. Never use a longer screw at the hips.
4. Build one leg and bend it fully in every direction. The ankle wire must not pull tight.
5. Fit the board, camera, eye lenses, speaker and nose. The speaker on the list has bare 55 mm wires. Try the 1.25 mm lead's plug in J4 first. If it fits, solder that lead to the speaker. Polarity does not matter.
6. Cover the solder tails under J1 with tape. Line the battery bay with 1–2 mm foam.
7. Put the battery in with its wires at the **robot's left end**. From the other end they are too short.

## 6. Set up and first steps
1. On the Set up page: check each joint, use Flip and − / + until it lines up, then Save.
2. Teach him which way is up.
3. Hold him in the air for the first Stand. Keep a hand on STOP and fingers away from the legs.
4. Turn **Get up by himself** OFF. That move did not work in the simulator.
5. Walk on a soft surface, away from table edges.

## Charging
SkyRC B6neo 2: LiPo, 2S, **balance charge, 0.3 A**. Take the battery out of the robot. The black balance wire goes to the side marked −. The limit is 0.45 A unless the label on your own pack says more.
