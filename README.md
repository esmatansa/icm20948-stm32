# ICM-20948 with STM32

Reading a 9-axis IMU (accelerometer, gyroscope, magnetometer) with an STM32F407 over I2C, using the STM32 HAL and no ready-made sensor library. The goal is to go from the first I2C contact to calibrated values and document every step.

**Status:** the sensor is found on the bus and its identity is verified. Measurements are not read yet.

## Progress

- [x] 168 MHz system clock from the 8 MHz crystal
- [x] I2C1 at 100 kHz
- [x] I2C bus scan: sensor found at `0x69`
- [x] `WHO_AM_I` check: returns `0xEA`
- [ ] Wake the sensor and read raw accelerometer and gyroscope data
- [ ] Convert raw data to g and degrees per second
- [ ] Calibration and offsets, with before and after measurements
- [ ] Magnetometer

## Hardware

| Part | Notes |
|---|---|
| STM32F407G-DISC1 | Discovery board with onboard ST-LINK |
| Adafruit ICM-20948 breakout | 3-5 V supply and logic, onboard level shifting and 10 kΩ I2C pull-ups |
| 4 female-female jumper wires | |

<img src="docs/images/sensor-front.png" width="340" alt="Front of the ICM-20948 breakout with pin labels"> <img src="docs/images/sensor-back.png" width="318" alt="Back of the ICM-20948 breakout">

## Wiring

![Wiring: VIN to 3V, GND to GND, SCL to PB8, SDA to PB9](docs/images/wiring.svg)

| ICM-20948 | STM32F407G-DISC1 | Purpose |
|---|---|---|
| VIN | 3V | Power |
| GND | GND | Common ground |
| SCL | PB8 | I2C1 clock |
| SDA | PB9 | I2C1 data |

- Connect the wires with USB unplugged.
- The 5V pins are right next to the 3V pins on the Discovery header. Read the label before connecting.
- Leave `1V8` unconnected. It is an output of the breakout's regulator.

## How to run

1. Clone the repository.
2. In STM32CubeIDE (made with 1.19.0): **File > Import > Existing Projects into Workspace**, then select the `firmware` folder. Leave **Copy projects into workspace** unchecked.
3. Build and start a debug session.
4. The green LED (PD12) turns on if the sensor is identified. The red LED (PD14) turns on if it is not.

## Result

At startup the firmware tries every address from `0x08` to `0x77`, then reads the `WHO_AM_I` register.

![Debugger showing one device at address 105, status HAL_OK, WHO_AM_I 234](docs/images/who-am-i-result.png)

| Variable | Value | Meaning |
|---|---|---|
| `found_count` | 1 | One device answered |
| `found_addr[0]` | 105 = `0x69` | Its 7-bit I2C address |
| `icm_status` | `HAL_OK` | The read succeeded |
| `who_am_i` | 234 = `0xEA` | Matches the ICM-20948 identity value |

## References

- TDK InvenSense, ICM-20948 datasheet, document DS-000189, revision 1.5
- Adafruit, ICM-20948 breakout: [pinouts](https://learn.adafruit.com/adafruit-tdk-invensense-icm-20948-9-dof-imu/pinouts)
- STMicroelectronics, UM1472, STM32F4DISCOVERY user manual: [PDF](https://www.st.com/resource/en/user_manual/um1472-discovery-kit-with-stm32f407vg-mcu-stmicroelectronics.pdf)

The code in `firmware/Drivers` belongs to STMicroelectronics and Arm and keeps its own license files.
