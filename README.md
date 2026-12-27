# hexapod-controller

Firmware for the SWARM hexapod robot. An Arduino Mega 2560 reads keys from a
computer over USB serial. It plans a six-leg tripod walk and drives 18 servo
motors through two PCA9685 boards. The leg sizes and joint positions come from
the CAD model of the robot.

## Parts

- Arduino Mega 2560 (or Mega 2560 R3)
- 2 x PCA9685 16-channel PWM boards
- 18 x SG90 micro servos (6 legs x coxa, femur, tibia)
- 5 to 6 V servo power supply, 5 A or more
- Printed hexapod frame: body, 6 coxa, 6 femur, 6 tibia

## Wiring

| From | To |
| --- | --- |
| Mega pin 20 (SDA) | SDA on both PCA9685 boards |
| Mega pin 21 (SCL) | SCL on both PCA9685 boards |
| Mega 5V | VCC on both PCA9685 boards |
| Mega GND | GND on both PCA9685 boards |
| Servo supply + | V+ on both PCA9685 boards |
| Servo supply - | GND on both PCA9685 boards and on Mega GND |

Board addresses:

| Board | Address | Address pins |
| --- | --- | --- |
| 0 | 0x40 | A0, A1, A2 open |
| 1 | 0x41 | A0 tied to VCC, A1 and A2 open |

Keep the servos off the Mega 5V pin. The motors draw more current than the
Mega can give. Join the servo ground to the Mega ground. Without that common
ground, the servo signals have no reference.

Leave the OE pin open on both boards. It has an internal pull-down, so the
outputs turn on when the board has power.

### Servo channels

Each leg has three servos in this order: coxa (yaw), femur (lift), tibia (knee).

| Board | Channels | Servos |
| --- | --- | --- |
| 0 (0x40) | 0, 1, 2 | leg 0 coxa, femur, tibia |
| 0 (0x40) | 3, 4, 5 | leg 1 |
| 0 (0x40) | 6, 7, 8 | leg 2 |
| 0 (0x40) | 9, 10, 11 | leg 3 |
| 0 (0x40) | 12, 13, 14 | leg 4 |
| 0 (0x40) | 15 | leg 5 coxa |
| 1 (0x41) | 0, 1 | leg 5 femur, tibia |

Legs 0 to 2 sit on the +z side of the tray: 0 front, 1 middle, 2 rear. Legs 3
to 5 sit on the -z side in the same order. Mount positions and azimuths are
in `kinematics.cpp`. The rest foot points come from the forward kinematics at
zero angles, so the numbers are only written in one place.

## Upload

Arduino IDE:

1. Open `hexapod-controller.ino` at the root of the repository.
2. Select Tools > Board > Arduino AVR Boards > Arduino Mega or Mega 2560.
3. Select the port and click Upload.

The sketch needs no extra libraries. It uses the `Wire` library that comes
with the Arduino IDE.

arduino-cli:

```sh
git clone https://github.com/ryanchau20/Hexapod-robot.git hexapod-controller
arduino-cli compile --fqbn arduino:avr:mega hexapod-controller
arduino-cli upload -p COM5 --fqbn arduino:avr:mega hexapod-controller
```

Change `COM5` to your port. arduino-cli needs the sketch folder to have the
same name as the sketch file, so clone the repo into a folder called
`hexapod-controller` as shown above. If you already cloned it as
`Hexapod-robot`, rename that folder to `hexapod-controller`.

## First test

1. Lift the robot so all six legs hang free.
2. Power the Mega and the servo supply.
3. Open the Serial Monitor at 115200 baud. Set the line ending to "No line ending".
4. Send `h`. The help text should appear. At boot, the log shows `ok` or `NOT FOUND` for each PCA9685 board.
5. Send `w`. The legs should start the tripod walk: legs 0, 2 and 4 lift and swing first, then legs 1, 3 and 5 turn.
6. Send `space` or `x` to stop. The legs return to the stance.

At the CAD rest pose, every coxa points along its leg azimuth, every femur sits
23.3 degrees above level, and every tibia hangs straight down. All joint angles
count from there. Send `m` to hold this pose, and mount the horns with the legs
in it.

The robot stands and walks around a stance with the feet closer to the body: 30
mm from the femur servo instead of 55, and 5 mm lower. That is almost half the
load for the femur servos. `STANCE_FEMUR_DEG` and `STANCE_KNEE_DEG` in
`config.h` set it. The code goes to the stance on power-up.

### Calibration

If a joint turns the wrong way, or does not sit level at rest, edit
`config.cpp`:

- `dir`: change `1` to `-1` to reverse that servo.
- `trimDeg`: add or subtract degrees until that joint sits at the rest pose.

The table has one row per leg and three entries per row, in the order coxa,
femur, tibia. Then upload the sketch again. Check each leg one at a time with
the robot lifted.

## Keyboard commands

The Serial Monitor sends one character at a time. Each key toggles its
command. The robot keeps doing the command until you press the key again or
press stop. You can mix commands, for example forward plus turn left.

| Key | Action |
| --- | --- |
| `w` / `s` | Toggle walk forward (+x) / back (-x) |
| `a` / `d` | Toggle strafe left (-z) / right (+z) |
| `q` / `e` | Toggle turn left (+yaw) / right (-yaw) |
| `space` or `x` | Stop all motion |
| `+` or `=` | Faster: cycle time -15% |
| `-` (or `_`) | Slower: cycle time +15% |
| `r` | Stop and return all legs to the stance |
| `g` | Switch between tripod gait (three feet down) and wave gait (five feet down, slower), while standing |
| `m` | Hold the CAD rest pose for mounting the horns. Any other key ends it |
| `h` or `?` | Show the help and the current command |
| `p` | Show the current command |

In the tripod gait the body moves one stride in half a cycle, while one tripod
is down. With the defaults (50 mm stride, 800 ms cycle) that is 125 mm/s. The
cycle time stays between 400 and 1600 ms. The wave gait takes three times as
long for a cycle and moves at 25 mm/s.

## Tuning

Edit `config.h`, then upload again.

| Setting | Default | Meaning |
| --- | ---: | --- |
| `GAIT_PERIOD_MS` | 800 | One full stride cycle, in ms |
| `GAIT_STRIDE_MM` | 50 | Body travel while one foot is on the ground, at full command |
| `GAIT_LIFT_MM` | 30 | Foot lift during swing |
| `GAIT_TURN_DEG` | 12 | Body turn while one foot is on the ground, at turn = 1 |
| `STANCE_FEMUR_DEG`, `STANCE_KNEE_DEG` | -11.5, -15 | Stance, measured from the CAD rest pose |
| `GAIT_RAMP_MS` | 300 | Time to ramp into and out of motion |
| `JOINT_MIN_DEG`, `JOINT_MAX_DEG` | -75, 75 | Software joint stops from rest |
| `SERVO_MIN_US`, `SERVO_MAX_US` | 500, 2500 | Pulse width at the servo limits |
| `CONTROL_PERIOD_MS` | 20 | Control loop period (50 Hz) |

If an axis walks the wrong way after calibration, flip the sign of `strideZ`
or `sweep` in `gait.cpp`, or swap the key letters in `hexapod-controller.ino`.

## How it works

- **Tripod gait**: legs 0, 2, 4 are one tripod and legs 1, 3, 5 are the other. One tripod stands on the ground while the other swings. The two groups are half a cycle apart.
- **Wave gait**: one foot after the other, rear to front, right side and then left. Five feet carry the robot.
- **Foot path**: in stance the foot moves from front to back relative to the body, which pushes the body forward. In swing the foot lifts on a half-sine curve and returns to the front.
- **Turn and strafe**: the same cycle adds a sideways stride and a body rotation about the centre. A planted foot rotates the other way in the body frame.
- **Inverse kinematics**: each foot target goes to `legIK()`, which solves the coxa yaw, femur pitch and knee angle for that leg. The solver takes the 6.408 mm foot offset into account.
- **Output**: the control loop runs at 50 Hz. Each pass updates the gait, converts angles to servo pulse widths and writes 18 channels over I2C at 400 kHz.
- **Ramp**: motion scales up over 300 ms when a command starts and down when it stops, so the feet always glide back to the stance.

## Kinematics data

The numbers come from the robot's CAD model. One CAD model unit is 10 mm (the
CAD assembly is in centimetres). The parts fit real hardware at this scale:

- The tray is 29.5 units long (295 mm) and holds an Arduino Mega (101.5 x 53.3 mm).
- The Mega sits at z = -5.5 units in the CAD. At 10 mm per unit its 53.3 mm width spans z = -8.17 to -2.83, inside the tray wall at z = -8.55. At 5 mm per unit it would stick out of the tray, so the scale must be 8.7 mm per unit or more.
- The coxa is 43 x 34.6 x 16.5 mm, the size needed for an SG90 servo (22.8 x 12.2 x 22.5 mm) and its walls.
- The coxa flange is 0.2 units thick, which is a 2 mm printed wall at 10 mm per unit.

The firmware multiplies the CAD values by `MM_PER_MODEL_UNIT` (10) in
`kinematics.h` and works in mm. If your printed robot has a different scale,
change that one value.

| Item | Value |
| --- | ---: |
| Coxa reach, hip yaw axis to femur pivot, x | 40.60 mm |
| Coxa rise, y | 22.30 mm |
| Femur link in the leg plane | 59.351 mm |
| Femur rest pitch | 23.3254 deg above level |
| Tibia link in the leg plane | 65.177 mm |
| Tibia rest pitch | -89.4857 deg (hangs vertical) |
| Foot lateral offset, leg +z | 6.408 mm |
| Rest ground plane | y = -19.374 mm |
| Max reach from hip axis | 165.127 mm |
| Min reach from femur pivot | 5.826 mm |

| Leg | Mount x | Mount z | Azimuth | Rest foot (x, z) |
| --- | ---: | ---: | ---: | --- |
| 0 | 127.0 | 59.0 | 45 deg | (190.128, 131.191) |
| 1 | -14.0 | 73.0 | 90 deg | (-20.408, 168.685) |
| 2 | -127.0 | 59.0 | 135 deg | (-199.191, 122.128) |
| 3 | 127.0 | -59.0 | -45 deg | (199.191, -122.128) |
| 4 | -14.0 | -73.0 | -90 deg | (-7.592, -168.685) |
| 5 | -127.0 | -59.0 | -135 deg | (-190.128, -131.191) |

All mounts sit at y = 0. The rest foot height is y = -19.374 mm for every leg.

The CAD model has no joint stops, so the software stops in `config.h` are on
the safe side. Set `JOINT_MIN_DEG` and `JOINT_MAX_DEG` to the limits of the
printed frame before you raise them.

## Limits and safety

- Test with the robot lifted first. A wrong servo direction can drive a leg into the frame.
- Use a separate 5 to 6 V supply for the servos with at least 5 A. A weak supply makes the Mega reset when the legs move.
- SG90 servos stall easily. If the body sinks while walking, switch to the wave gait with `g`.
- The robot has no leg sensors and no fall detection. It keeps its own step count and will keep walking if it tips.

## Files

| File | Purpose |
| --- | --- |
| `hexapod-controller.ino` | Main sketch: setup, control loop, serial keys |
| `config.h`, `config.cpp` | Wiring, PCA addresses, calibration table, gait settings |
| `kinematics.h`, `kinematics.cpp` | Leg table, link lengths, forward and inverse kinematics |
| `gait.h`, `gait.cpp` | Tripod gait: foot paths, turn and strafe, motion ramp |
| `pca9685.h`, `pca9685.cpp` | PCA9685 I2C driver for the servo pulses |
| `LICENSE` | MIT licence |

## Licence

MIT. See `LICENSE`.
