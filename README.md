# ICM-20948 with STM32

Reading the accelerometer and gyroscope of a 9-axis IMU with an STM32F407 over I2C, using the STM32 HAL and no ready-made sensor library. The goal is to go from the first I2C contact to calibrated values and document every step.

**Status:** the accelerometer and gyroscope are read about 80 times per second. The gyroscope is calibrated at startup. The accelerometer uses fixed calibration values measured once with the six-side method. Both sensors are combined into roll and pitch angles. The sensor code is a separate driver.

## Progress

- [x] 168 MHz system clock from the 8 MHz crystal
- [x] I2C1 at 100 kHz
- [x] I2C bus scan: sensor found at `0x69`
- [x] `WHO_AM_I` check: returns `0xEA`
- [x] Wake the sensor
- [x] Read the accelerometer and convert it to g
- [x] Read the gyroscope and convert it to degrees per second
- [x] Gyroscope offset calibration
- [x] Accelerometer offset and scale calibration
- [x] Roll and pitch with a complementary filter
- [x] Correct angles on its side and upside down
- [x] Separate driver: `icm20948.h` and `icm20948.c`

Next version: recover by itself after a broken connection, wider measurement ranges, magnetometer.

## Hardware

| Part | Notes |
|---|---|
| STM32F407G-DISC1 | Discovery board with onboard ST-LINK |
| Adafruit ICM-20948 breakout | 3-5 V supply and logic, onboard level shifting and 10 kΩ I2C pull-ups |
| 4 female-female jumper wires | |

<img src="docs/images/sensor-front.png" width="410" alt="Front of the Adafruit ICM-20948 breakout with pin labels and X/Y axis arrows">

*The sensor used in this project.*

## Wiring

```
ICM-20948      STM32F407G-DISC1
VIN  --------  3V
GND  --------  GND
SCL  --------  PB8
SDA  --------  PB9
```

- Connect the wires with USB unplugged.
- The 5V pins are right next to the 3V pins on the Discovery header. Read the label before connecting.
- Leave `1V8` unconnected. It is an output of the breakout's regulator.

## How to run

1. Clone the repository.
2. In STM32CubeIDE (made with 1.19.0): **File > Import > Existing Projects into Workspace**, then select the `firmware` folder. Leave **Copy projects into workspace** unchecked.
3. Build and start a debug session.
4. The green LED (PD12) turns on if the sensor is identified. The red LED (PD14) turns on if it is not.
5. Keep the board still while the orange LED (PD13) is on, about 2 seconds. The gyroscope is being calibrated.
6. The accelerometer values in `main.c` belong to my sensor. Repeat the [calibration](#accelerometer-calibration) for yours.

## Using the driver

Copy [`icm20948.h`](firmware/Core/Inc/icm20948.h) and [`icm20948.c`](firmware/Core/Src/icm20948.c) into an STM32F4 HAL project with I2C enabled:

```c
#include "icm20948.h"

ICM20948_t imu;

/* once, after MX_I2C1_Init() */
if (ICM20948_Init(&imu, &hi2c1, ICM20948_ADDR_ADR_OPEN) == HAL_OK)
{
  ICM20948_CalibrateGyro(&imu);   /* keep the sensor still, about 2 seconds */
}

/* in the main loop, about every 10 ms */
if (ICM20948_Read(&imu) == HAL_OK)
{
  ICM20948_UpdateAngles(&imu);
}
```

| Value | Unit | Meaning |
|---|---|---|
| `imu.roll_deg`, `imu.pitch_deg` | degrees | Filtered angles |
| `imu.gyro_dps` | degrees per second | Rotation speed on x, y and z |
| `imu.accel_g` | g | Acceleration on x, y and z, including gravity |

Set `imu.accel_offset` and `imu.accel_scale` after `ICM20948_Init` to use your own accelerometer calibration, as in `main.c`.

Limits of this version:

- If the connection breaks while running, `ICM20948_Read` returns an error, but the driver does not restart the sensor.
- The ranges are fixed at ±2 g and ±250 dps. Faster movement is cut off at these values.
- The gyroscope calibration does not notice if the sensor is moving.

## Results

### Variable names in the screenshots

The screenshots below are from before the code was moved into the driver. The measurements are still valid, only the names changed:

| In the screenshots | In the driver |
|---|---|
| `accel_x_g` | `imu.accel_g.x` |
| `gyro_x_dps` | `imu.gyro_dps.x` |
| `gyro_x_offset` | `imu.gyro_offset.x` |
| `accel_x_offset`, `accel_x_scale` | `imu.accel_offset.x`, `imu.accel_scale.x` |
| `accel_side_g`, `accel_sides_done` | `accel_cal.side_g`, `accel_cal.sides_done` |
| `roll_deg`, `accel_roll_deg` | `imu.roll_deg`, `imu.accel_roll_deg` |
| `dt_s` | `imu.dt_s` |
| `found_count`, `found_addr`, `who_am_i`, `accel_x_raw`, `cal_count`, `gyro_x_avg`, `accel_total_g` | Not available, used only during development |

The y, z and pitch variables follow the same pattern.

### Finding the sensor

The first version tried every address from `0x08` to `0x77`, then read the `WHO_AM_I` register. The scan is no longer in the code. The driver still checks `WHO_AM_I`.

![Debugger showing one device at address 105, status HAL_OK, WHO_AM_I 234](docs/images/who-am-i-result.png)

*Older variable names, see [the table](#variable-names-in-the-screenshots).*

| Variable | Value | Meaning |
|---|---|---|
| `found_count` | 1 | One device answered |
| `found_addr[0]` | 105 = `0x69` | Its 7-bit I2C address |
| `icm_status` | `HAL_OK` | The read succeeded |
| `who_am_i` | 234 = `0xEA` | Matches the ICM-20948 identity value |

### Acceleration

The sensor starts in sleep mode, so the firmware clears the `SLEEP` bit in `PWR_MGMT_1` first. It then reads six bytes starting at `ACCEL_XOUT_H` and combines them into three signed 16-bit values. At the default range of ±2 g, 16384 counts equal 1 g.

![Debugger showing raw and converted acceleration on three axes](docs/images/accel-result.png)

*Older variable names, see [the table](#variable-names-in-the-screenshots).*

| Axis | Raw | In g | Meaning |
|---|---|---|---|
| X | 3364 | 0.205 | The board is tilted by about 11° |
| Y | -136 | about 0 | Horizontal |
| Z | -16740 | -1.022 | The board is lying upside down |

An axis reads +1 g when its arrow points up, 0 when it is horizontal and -1 g when it points down. The debugger samples each variable at a slightly different moment, so a raw value and its converted value can differ slightly.

### Gyroscope calibration

A gyroscope should read 0 when the board is not moving, but it shows a small constant error, the offset. At startup the firmware averages 500 readings while the board is still and subtracts that average from every later reading:

```c
imu->gyro_dps.y = raw[1] / GYRO_LSB_PER_DPS - imu->gyro_offset.y;
```

Average readings with the board still:

| Axis | Before (`offset`) | After (`avg`, 50 readings) |
|---|---|---|
| X | 0.59 dps | 0.08 dps |
| Y | 1.19 dps | 0.02 dps |
| Z | 0.40 dps | 0.02 dps |

![Debugger showing the three gyroscope offsets and the averages after calibration](docs/images/gyro-calibration.png)

*Older variable names, see [the table](#variable-names-in-the-screenshots).*

These offsets belong to one sensor on one day. They change with temperature and from sensor to sensor, so the firmware measures them again at every startup.

### Accelerometer calibration

When the board is still, the accelerometer measures only gravity. The axis that points straight up should read exactly +1 g, and -1 g when it points straight down. Measuring both directions of all three axes gives the error of each axis:

```
offset = (up + down) / 2
scale  = (up - down) / 2
corrected = (measured - offset) / scale
```

Steps:

1. Hold the sensor still with one axis pointing up or down.
2. Press the blue button (PA0). The blue LED (PD15) is on while the firmware averages 200 readings.
3. Repeat for all six sides, in any order. `accel_cal.sides_done` has one bit for each side and reaches 63 at the end. The blue LED then stays on.
4. Copy `imu.accel_offset` and `imu.accel_scale` into `ACCEL_OFFSET_G` and `ACCEL_SCALE` in `main.c`. They are lost at reset otherwise.

If the red LED turns on, the side was not saved. Either the sensor was tilted by more than about 8°, or it could not be read.

| Axis | Up | Down | Offset | Scale |
|---|---|---|---|---|
| X | 0.9796 g | -1.0153 g | -0.0178 g | 0.9975 |
| Y | 0.9722 g | -1.0271 g | -0.0275 g | 0.9997 |
| Z | 0.9761 g | -1.0429 g | -0.0334 g | 1.0095 |

![Debugger showing the six measured sides with the calculated offsets and scales](docs/images/accel-calibration.png)

*Older variable names, see [the table](#variable-names-in-the-screenshots).*

To check the result, I restarted the board with the values stored in the code and looked at the total acceleration. It should be 1 g in any position when the board is still.

| Position | Before | After |
|---|---|---|
| Chip facing down | 1.04 g | 1.000 g |
| Chip facing up | 0.98 g | 1.008 g |

![Debugger showing a total acceleration of 1.0001 g after calibration](docs/images/accel-calibration-check.png)

*Older variable names, see [the table](#variable-names-in-the-screenshots).*

The "after" values are single readings, so they move slightly with sensor noise. I turned the sensor by hand, so small tilt errors are included in the calibration.

### Roll and pitch

When the board is still, the direction of gravity gives the tilt:

```c
accel_roll_deg  = atan2f(y, z) * RAD_TO_DEG;
accel_pitch_deg = atan2f(-x, sqrtf(y * y + z * z)) * RAD_TO_DEG;
```

This angle does not drift, but every movement of the board disturbs it. The gyroscope is the opposite: it reacts well to movement, but its small remaining error adds up over time. A complementary filter combines them:

```
angle = 0.98 * (angle + gyro * dt) + 0.02 * accel_angle
```

`dt` is measured with `HAL_GetTick()` and is about 12 ms.

Two details keep the angles correct when the sensor is on its side or upside down:

- The gyroscope axes turn with the sensor, so its readings are converted to roll and pitch rates with the current roll angle. On its side, for example, a pitch movement appears on the gyroscope's z axis instead of y.
- +179° and -179° are only 2° apart. The filter always corrects roll by the short way instead of averaging the two numbers.

| Test | Accelerometer only | Filter |
|---|---|---|
| Held at about 46° roll | 45.98° | 46.50° |
| Same position, pitch | 10.90° | 11.65° |
| On its side, roll | -90.83° | -90.44° |
| Upside down, roll | -179.79° | 179.85° (0.36° apart) |
| Upside down, pitch | 26.96° | 27.41° |
| Slid quickly on the table without tilting | roll jumped to about 20° | about 0° to 2° |

![Debugger showing accelerometer and filtered roll and pitch while the board is tilted](docs/images/roll-pitch-filter.png)

*Older variable names, see [the table](#variable-names-in-the-screenshots).*

![Debugger showing accelerometer roll at -179.79 and filtered roll at 179.85 degrees while the board is upside down](docs/images/roll-pitch-upside-down.png)

*Older variable names, see [the table](#variable-names-in-the-screenshots).*

The values of the sliding test were read from the debugger by eye, so they are approximate.

Known limit: when the x axis points straight up or down (pitch near ±90°), roll is not defined. This comes from describing the position with roll and pitch angles, not from the sensor.

## References

- TDK InvenSense, ICM-20948 datasheet, document DS-000189, revision 1.5
- Adafruit, ICM-20948 breakout: [pinouts](https://learn.adafruit.com/adafruit-tdk-invensense-icm-20948-9-dof-imu/pinouts)
- STMicroelectronics, UM1472, STM32F4DISCOVERY user manual: [PDF](https://www.st.com/resource/en/user_manual/um1472-discovery-kit-with-stm32f407vg-mcu-stmicroelectronics.pdf)

The code in `firmware/Drivers` belongs to STMicroelectronics and Arm and keeps its own license files.
