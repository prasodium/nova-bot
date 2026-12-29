# Jumping quadruped: code for the Arduino UNO Q

Runs the 12-servo MG90S robot: PCA9685 servo driver, MPU6050 motion sensor.
It stands, walks, turns, does tricks, and gets back up after a fall.

**Not yet run on a real robot.** The motion code was tested in a physics simulation, and
the whole sketch compiles for the UNO Q. The wiring code has never talked to real chips.

| File | What it is |
|---|---|
| `quadruped_robot/config.h` | Your robot's settings. The only file to edit |
| `quadruped_robot/quadruped_robot.ino` | Sensor, servos, typed commands |
| `quadruped_robot/robot_core.h` | Balance, walking, getting up |
| `tests/test_core.cpp` | Quick checks on a PC |

"Right" always means the side on **your** right when the robot's nose points at you, as in the 3D design.

## Upload

1. In the Arduino IDE's Boards Manager, install **Arduino Q Boards**. In the Library Manager, install **Arduino_RouterBridge**.
2. Open `quadruped_robot.ino`, choose **Arduino UNO Q** and upload.
3. Open the Serial Monitor with **New Line** selected. Type `help`.

## Power: read this first

- Never power the UNO Q from USB and from the 5 V regulator together. **While USB is in, unplug the 5 V regulator's wire from the board's 5V pin.** Keep its GND wire connected.
- The servos always run from the 6 V regulator, never from the UNO Q.
- `off` or `x` makes every servo soft. Keep the battery plug within reach too.

## First set-up

Do these in order. Go on only when a step works.

1. **Check the chips.** Type `status`. Both should say OK.
2. **Fit the horns, before assembly.** Type `centre 0`. That servo turns to its middle and holds. Fit its horn as the Build it steps show, then do the next channel.
3. **One leg.** With the leg clear of the table, type `set fr knee 60`, then small changes. A joint starts at its standing angle and may jump there, so keep your fingers away.
   - Knee: 0 is straight, a bigger number folds it.
   - Hip: 0 hangs straight down, plus swings the foot to the tail.
   - Roll: 0 is upright, plus moves the foot outward.
   - Wrong way? `flip fr knee`. A few degrees off? `trim fr knee 3`.
4. **All legs, body on a box, feet hanging.** Type `pose`. Trim until all four legs match.
5. **Motion sensor.** Type `imu` and follow it.
6. **Save.** Type `show`, paste the lines into `config.h`, set `CALIBRATED` to `true`, upload.
7. **First stand.** Legs folded, on a soft mat, with room around it. Type `start`.

Then try, in this order: `bow`, `sit`, `go 1`, `left 1`, `back 1`. Tilt it gently by hand.
Lay it on its side, then on its back, on the mat. Try `hop` and `roll` last.

## What it does by itself

- After a fall it folds its legs, waits to lie still, then picks a move to get up.
- If the legs jam, the servos go soft for 3 seconds before it tries again. After 8 tries it gives up.
- If it loses the motion sensor, the servos go soft.
- It turns back to the heading it was holding. There is no compass, so this drifts.

## Test results (simulation only)

Every servo up to 3° off, noisy sensor, servo strength falling with speed, up to 40 s allowed:

| Servos | Back on its feet | Typical time |
|---|---|---|
| 2.2 kgf·cm, as sellers state | 210 of 210 | 3 to 10 s |
| 1.5 kgf·cm, with slower response | 104 of 105 | 3 to 20 s |

Walking goes about 8 cm/s and turning about 65° per second. The hop is tiny: the feet left the floor for 0 to 0.04 s.

## If it misbehaves

| What you see | Try |
|---|---|
| UNO Q restarts when the servos move | Weak 6 V supply, or a missing shared GND |
| Moves less than told | Change `US_PER_DEG` as its note says |
| Servo buzzes at the end of its travel | `off`, then check that joint's horn and trim |
| Tips over as it starts to walk | Trim again, then try `go` on a less slippery floor |
| Flips but doesn't land upright | Check the battery is full, then raise `SLOWER` a little in `robot_core.h` |
