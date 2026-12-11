# Project Steady

Project Steady is an experimental cup-holder built around a six-degree-of-freedom Stewart platform. Six servo-driven legs move the upper platform in three directions and rotate it around three axes. The idea is to reduce unwanted movement while still allowing the holder to tilt when the user wants to drink.

The current firmware is an early prototype. It can move to commanded poses and apply basic motion damping, but it does **not yet distinguish Parkinsonian tremor from deliberate movement**. In particular, it does not implement the two-IMU, intent-following control approach that would be needed to preserve a user's intentional tilt reliably. Treat it as a development project, not a finished or clinically validated assistive device.

## What the firmware does

- Solves inverse kinematics for six servo legs from a requested platform pose.
- Accepts pose and test-pattern commands over USB serial.
- Reads one LSM6DS3 IMU for angular rate and acceleration. The firmware currently configures it at I²C address `0x6B`.
- Applies limited, experimental rate damping when `DAMP ON` is selected.
- Reads an NTC thermistor and shows its approximate temperature range on one WS2812/NeoPixel.
- Plays a short hydration reminder every 15 minutes. `TESTREMINDER` starts it immediately.

## How the platform moves

A pose is six values: position `(x, y, z)` in millimetres and orientation `(roll, pitch, yaw)` in degrees. The upper platform's six rod attachment points move with that pose. For each leg, inverse kinematics works out the servo horn angle that lets the fixed-length connecting rod reach its attachment point. The program then sends all six angles to the servos.

In the solver, orientation uses a Z-Y-X rotation order: yaw, then pitch, then roll. The geometry—including the anchor locations, 130 mm rods, and 13.44 mm servo horns—is defined in `src/computations/StewartKinematics.cpp` and `src/main.cpp`. These values need to match the physical build; a small geometry or servo-alignment error can make the calculated pose inaccurate.

The firmware checks whether a pose can be solved and, by default, whether each requested servo angle is between 0° and 180°. Those checks cannot detect every physical collision or unsafe load, so the mechanism still needs careful limits and bench testing.

## What “DAMP” means in this version

The current controller reads angular velocity from one IMU, filters it, ignores very small readings inside a deadband, and uses a PID-style calculation to add a small counter-correction to the target rotation. In simplified form:

```text
correction = clamp(-sign × (Kp × rate + Ki × accumulated_rate + Kd × rate_change), limits)
```

The default roll, pitch, and yaw settings use proportional gain only; their integral and derivative gains start at zero. The motion loop runs about every 20 ms (roughly 50 times per second), while the IMU is configured to sample at 104 Hz.

This is **rate damping**, not a system that estimates the user's intended cup angle. The low-pass filter only smooths gyro readings; it does not reliably separate a person's deliberate movement from tremor. The firmware also has no second IMU measuring the cup-holder platform, so it cannot directly check how much motion remains at the cup. The accelerometer-based translation correction is a short-lived estimate, not a measurement of position; integrating acceleration tends to drift.

For the intended use, a future controller would need to preserve the slower, intentional part of the hand motion while opposing tremor, and use feedback from an IMU on the moving cup holder. If the user holds the handle at a deliberate tilt, that tilt should remain the target rather than being forced level. This behavior is not implemented yet.

## Temperature sensing

The thermistor circuit is a divider: `3.3 V → 10 kΩ fixed resistor → ADC node → 10 kΩ NTC → GND`. The ADC node connects to GPIO0. The code averages 16 ADC readings about twice per second and estimates the NTC resistance and temperature with the beta equation:

```text
R_NTC = R_fixed × ADC / (4095 - ADC)

T_C = 1 / (1/298.15 + ln(R_NTC / R_25) / B) - 273.15
```

Here `R_25 = 10 kΩ` and `B = 3435 K`, as configured in `src/main.cpp`. The NeoPixel fades from blue (cold) through green toward red (warm/hot); purple indicates an invalid reading. This is an approximate sensor reading and depends on how the thermistor is mounted and thermally coupled. It is not a certified drink-temperature or burn-prevention system.

## Wiring

The project includes a visual wiring reference: [wiring_diagram.svg](wiring_diagram.svg). GPIO numbers below are firmware assignments; check the labels on the exact ESP32-C3 DevKitM-1 board before connecting wires.

| Part | ESP32-C3 connection |
| --- | --- |
| Servo 1 signal | GPIO3 |
| Servo 2 signal | GPIO2 |
| Servo 3 signal | GPIO1 |
| Servo 4 signal | GPIO5 |
| Servo 5 signal | GPIO6 |
| Servo 6 signal | GPIO4 |
| LSM6DS3 SDA / SCL | GPIO8 / GPIO9 |
| LSM6DS3 power | 3V3; I²C pull-ups must also go to 3V3 |
| NTC divider midpoint | GPIO0 |
| WS2812 / NeoPixel data | GPIO7 (DIN) |
| Passive piezo buzzer + | GPIO10 |

Power the servos from a separate supply rated for the servos and their combined stall current; do not power them from the ESP32 board. Connect the external supply's ground to ESP32 GND so the PWM signals have a shared reference. The diagram also shows the recommended common ground, NeoPixel supply, data resistor, and bulk capacitor. A 5 V NeoPixel may need a 3.3-to-5 V data-level shifter. Direct GPIO drive of the buzzer assumes a low-current, 3.3 V piezo.

## Build and upload

This is a PlatformIO project using the Arduino framework for the ESP32-C3 DevKitM-1. Open the project folder in VS Code with the PlatformIO extension, or run these commands from this directory:

```sh
pio run
pio run --target upload
pio device monitor --baud 115200
```

The dependencies are listed in `platformio.ini`: SparkFun's LSM6DS3 Arduino library, ESP32Servo, and Adafruit NeoPixel. Set the correct upload port in PlatformIO if it is not detected automatically.

At startup, keep the mechanism still while the firmware calibrates the gyro. The servo outputs remain off until you issue `ARM`. With the mechanism unloaded and clear of obstructions, `ARM` attaches the servo outputs and commands the home pose.

## Serial commands

Send one command per line at 115200 baud. Type `HELP` to print the command list from the firmware.

| Command | Purpose |
| --- | --- |
| `ARM` | Enable servo outputs and move to home. |
| `OFF` | Disable damping and detach the servo outputs. |
| `HOME` | Stop the automatic pattern and command the home pose. |
| `POSE x y z roll pitch yaw` | Command a pose; position is in mm and angles are in degrees. |
| `AUTO` | Run a repeating sequence of translation and rotation test motions. |
| `STOP` | Stop the automatic sequence and hold its current target. |
| `DAMP ON` / `DAMP OFF` | Enable or disable the current single-IMU rate damping. |
| `DAMP STATUS` | Show damping and IMU status. |
| `CALIMU` | Recalibrate gyro bias; keep the platform still for about two seconds. |
| `LIMITS STATUS` | Show whether the software servo-angle check is enabled. |
| `TEMP STATUS` | Print the latest thermistor estimate and raw ADC reading. |
| `TESTREMINDER` | Play the hydration reminder immediately. |
| `PID STATUS` | Print current gains and damping settings. |
| `PID <axis> <P> <I> <D>` | Change gains for `ROLL`, `PITCH`, `YAW`, `SWAY`, `SURGE`, or `HEAVE`. |
| `PID <axis> SIGN -1` or `PID <axis> SIGN 1` | Reverse or restore the correction direction for an axis. |
| `PID MAXROT <degrees>` / `PID MAXTRANS <mm>` | Set the maximum correction, within firmware-enforced bounds. |
| `PID FILTER <seconds>` / `PID DEADBAND <dps>` | Adjust gyro smoothing and the small-rate deadband. |
| `PID RESET` / `PID DEFAULT` | Clear controller state / restore firmware tuning defaults. |

PID changes are held in RAM and are lost when the board restarts. Keep the default servo angle limits enabled during normal development; `LIMITS OFF` disables an important software check.

## Project layout

```text
src/main.cpp                         Startup, serial commands, control loop
src/computations/StewartKinematics.cpp  Stewart-platform inverse kinematics
src/sensors/Lsm6ds3Imu.cpp           LSM6DS3 register-level sensor driver
src/indicators/TemperatureIndicatorAndAlarm.cpp  NTC, NeoPixel, reminder buzzer
include/                              Module interfaces
platformio.ini                       Board, framework, and library settings
wiring_diagram.svg                   Project wiring diagram
```

## Development and testing notes

Start with the platform unloaded, verify servo directions and home alignment, and test small poses before larger ones. Use a dummy load and a spill-safe test setup while tuning. Servo speed, backlash, power dips, linkage flex, sensor mounting, and timing all affect real motion; a mathematically valid pose is not necessarily a safe or reachable physical motion.

Project Steady is not currently a validated medical device. Do not rely on it to prevent spills or injury, and do not use it with a person until its mechanics, power system, control behavior, failure modes, and intended use have been independently evaluated.
