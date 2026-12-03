# Real Steel firmware - v0.1 scaffold (Nov 30, 2026)

One robot, two controllers (left hand drives the left arm, right hand the right arm).

- `robot/` - robot ESP32: servos, punches/blocks, hit switch, radio receiver, Serial Monitor console.
- `controller/` - controller ESP32 + MPU6050: detects guard / high block / high punch / low punch and sends it to the robot. The same sketch goes on both controllers; only `THIS_HAND` differs.
- `pc_tests/` - optional checks that run on a PC (`./run_tests.sh`). Not needed to use the robot.

`protocol.h` (the radio packet) is in both sketch folders. Keep the two copies identical.

## Setup (once)
1. Arduino IDE 2. Under Boards Manager, install **esp32 by Espressif Systems** (4.0.0 is the version that has been compiled for real; 2.x/3.x should work but are untested). Under Library Manager, install **ESP32Servo**.
2. Board: **ESP32 Dev Module** (or "NodeMCU-32S"). Serial Monitor: **115200 baud**, line ending **Newline**.

## What is already decided (from FIRMWARE_NOTES / ROBOT_LAYOUT)
- Servo pins 13 / 14 / 25 / 26, hit switch on GPIO 32 to GND, gyro on SDA 21 / SCL 22.
- Poses (shoulder, elbow): guard (-30, 128), block (118, 62), high punch via (40, 110) → (90, 80) → (112, 0), low punch via (20, 70) → (72, 10).
- Punches always pull back by themselves after a 60 ms pause at full extension.
- Every command is clamped to the joint limits and the forbidden zone (forearm into its own plate).
- Moves are interpolated so the shoulder and elbow arrive together.
- Hit: the count goes up, both arms flinch back to guard, and controller commands are ignored for 0.5 s.
- If a controller goes quiet for 0.5 s, its arm drops to guard.

## Fill in after soldering, in this order

### 1. Robot MAC
Flash `robot/robot.ino` to the robot ESP32. The servos can stay unplugged: they start **limp** (`START_LIMP true`). The Serial Monitor prints:
`ROBOT_MAC[6] = { 0x.., ... };`
Paste that line into `controller/config.h`. The `mac` command prints it again.

### 2. Controllers
In `controller/config.h`, set `THIS_HAND` (`HAND_LEFT` / `HAND_RIGHT`) and flash each controller with its own setting.
- **Gyro direction:** set `AXIS_FINDER 1` and flash. Hold the controller as you would to punch, then point your fist straight at the ceiling. Whichever axis reads about **+1.00 g** goes in `FWD_AXIS` with `FWD_SIGN +1`. If one reads about **-1.00 g** instead, use that axis with `FWD_SIGN -1`. Set `AXIS_FINDER 0` again.
- At power-on, hold each controller still for about 1 s (gyro calibration).
- The robot prints `LEFT controller connected` / `RIGHT controller connected`, and `status` shows packets and losses.

### 3. Servo calibration (robot, servo power ON, common ground)
Type these in the Serial Monitor:
1. `center` then `on`. Every servo goes to 1500 us, which is where the horns were fitted. Nothing should move much.
2. For each joint (`ls`, `le`, `rs`, `re`):
   - Shoulder: `deg ls 0` should leave the upper arm hanging straight down; `deg ls 90` should point it straight forward.
   - Elbow: `deg le 0` should make the forearm straight in line with the upper arm; `deg le 90` a right angle, forearm forward.
   - If it moves the **wrong way**: `dir ls -1` (or `1`) and repeat.
   - If it's a few degrees **off**: `trim ls 40` (about 11.5 us per degree, + or -) and repeat.
   - If a joint answers on the wrong pin, fix `pin` in `JOINTS[]`.
3. `config` prints the joint table. Paste it over `JOINTS[]` in `robot/config.h`.
4. `auto`, then try it: `pose b block`, `pose b guard`, `punch l high`, `punch r low`, `hit`, `status`.
5. Set `START_LIMP false` and reflash, so the robot goes straight to guard at power-on (for the demo).

`deg` and the moves can't break the forbidden-zone rule; `status` shows "clamps" if the safety clamp ever had to act. `us <joint> <pulse>` bypasses the angle maths (raw pulse) but still stays inside 520-2480 us.

### 4. Gesture tuning (controller on USB, `DEBUG_PRINT 1`)
The Serial Monitor shows `pitch`, `fwd` (forward acceleration with gravity removed) and `peak` 10 times a second.
- **Punch:** watch `peak` during real punches and during ordinary movement. Set `PUNCH_G` about halfway between them (default 2.5 g). Each punch prints `>>> PUNCH HIGH/LOW` and flashes the blue LED.
- **High vs low:** comes from `pitch` just before the punch. 15 degrees or more is HIGH (`HIGH_PUNCH_MIN_DEG`).
- **Block:** pitch at least 65 degrees, held still for 150 ms. It ends when pitch drops below 50.
- A second punch within 450 ms is ignored (`PUNCH_COOLDOWN_MS`). Lower it if fast combos get dropped; the robot itself also ignores a punch while that arm is still extended.

## Wiring reminders
- Servo power comes from the 5 V supply, **never** the ESP32's 5V pin. Grounds connected; 470-1000 uF across servo power.
- Hit switch: COM and NO between GPIO 32 and GND.
- Controller: gyro VCC → 3V3, GND → GND, SDA → 21, SCL → 22. Battery + goes through the switch to 5V/VIN.

## Checked so far (on a PC - not on the real boards yet)
- Both sketches compile against stand-in ESP32 headers for board package 2.x and 3.x, with all warnings on. They also compile for real with esp32 board package 4.0.0 + ESP32Servo 3.0.9, with no warnings in our code.
- Motion: 4,320 simulated sequences cover every start pose × every action × 6 timings × 6 servo-speed combinations. No pulse goes out of range, every sequence ends in its hold pose, and the commanded path stays at least 13 degrees clear of the forbidden zone.
- With real servos lagging behind: at least 7.9 degrees clear for plausible speed differences, and still 1.2 degrees clear if the shoulder is 4× slower than the elbow.
- Gestures on synthetic motion: no false punches from 20 s of noise or gentle waving; high/low split at 15 degrees; cooldown works; a block holds while raised and still and ends when lowered. **Real arm motion is messier: expect to tune thresholds.**
