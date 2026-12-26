/* ICM-20948 accelerometer and gyroscope driver over I2C, using the STM32 HAL. */
#ifndef ICM20948_H
#define ICM20948_H

#include "stm32f4xx_hal.h"

#define ICM20948_ADDR_ADR_OPEN    0x69U   /* 7-bit address, ADR jumper open (default) */
#define ICM20948_ADDR_ADR_CLOSED  0x68U

#define ICM20948_SIDE_COUNT  6U
#define ICM20948_SIDES_ALL   0x3FU   /* 0011 1111: all six sides measured */

/* One value for each axis */
typedef struct
{
  float x;
  float y;
  float z;
} ICM20948_Vector_t;

/* Everything that belongs to one sensor */
typedef struct
{
  I2C_HandleTypeDef *hi2c;
  uint16_t address;                 /* shifted left by one, the form HAL expects */

  ICM20948_Vector_t accel_offset;   /* in g */
  ICM20948_Vector_t accel_scale;    /* 1.0 means no correction */
  ICM20948_Vector_t gyro_offset;    /* in dps */

  ICM20948_Vector_t accel_g;        /* calibrated */
  ICM20948_Vector_t gyro_dps;       /* calibrated */

  float accel_roll_deg;             /* accelerometer only */
  float accel_pitch_deg;
  float roll_deg;                   /* filtered, -180 to +180 */
  float pitch_deg;                  /* filtered, -90 to +90 */
  float dt_s;                       /* time between the last two angle updates */
  uint32_t last_tick_ms;
} ICM20948_t;

/* Progress of the six-side accelerometer calibration, start with all zeros */
typedef struct
{
  float side_g[ICM20948_SIDE_COUNT];   /* averages: +X -X +Y -Y +Z -Z */
  uint8_t sides_done;                  /* one bit for each measured side */
} ICM20948_AccelCal_t;

typedef enum
{
  ICM20948_SIDE_SAVED = 0,
  ICM20948_SIDE_TILTED,    /* no axis is vertical enough */
  ICM20948_SIDE_NO_DATA    /* the sensor could not be read */
} ICM20948_SideResult_t;

/* Checks WHO_AM_I and wakes the sensor. address_7bit is one of the ICM20948_ADDR values. */
HAL_StatusTypeDef ICM20948_Init(ICM20948_t *imu, I2C_HandleTypeDef *hi2c, uint8_t address_7bit);

/* Averages the gyroscope for about 2 seconds. The sensor must not move. */
HAL_StatusTypeDef ICM20948_CalibrateGyro(ICM20948_t *imu);

/* Reads both sensors into accel_g and gyro_dps. */
HAL_StatusTypeDef ICM20948_Read(ICM20948_t *imu);

/* Updates roll and pitch. Call it after every successful ICM20948_Read. */
void ICM20948_UpdateAngles(ICM20948_t *imu);

/* Measures the side that is vertical now, takes about 2 seconds.
   After the sixth side it writes accel_offset and accel_scale. */
ICM20948_SideResult_t ICM20948_MeasureAccelSide(ICM20948_t *imu, ICM20948_AccelCal_t *cal);

#endif /* ICM20948_H */
