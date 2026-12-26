#include "icm20948.h"
#include <math.h>   /* fabsf, sqrtf, atan2f, sinf, cosf, tanf */

/* Registers, user bank 0 */
#define REG_WHO_AM_I       0x00U
#define REG_PWR_MGMT_1     0x06U
#define REG_ACCEL_XOUT_H   0x2DU
#define REG_GYRO_XOUT_H    0x33U

#define WHO_AM_I_VALUE     0xEAU
#define SLEEP_BIT          (1U << 6)    /* 0100 0000 */

#define ACCEL_LSB_PER_G    16384.0f     /* sensitivity at +-2 g */
#define GYRO_LSB_PER_DPS   131.0f       /* sensitivity at +-250 dps */

#define I2C_TIMEOUT_MS     100U
#define POWER_UP_DELAY_MS  100U
#define WAKE_DELAY_MS      50U          /* gyro needs about 35 ms to start */

#define GYRO_CAL_SAMPLES   500U
#define GYRO_CAL_DELAY_MS  2U

#define ACCEL_CAL_SAMPLES     200U
#define ACCEL_CAL_DELAY_MS    5U
#define ACCEL_CAL_SETTLE_MS   500U      /* wait until the button press stops shaking the board */
#define ACCEL_CAL_MAX_TILT_G  0.15f     /* the two horizontal axes must stay below this */

#define RAD_TO_DEG            57.29578f /* 180 / pi */
#define FILTER_GYRO_WEIGHT    0.98f     /* the accelerometer gets the remaining 0.02 */
#define FILTER_MAX_DT_S       0.1f      /* after a longer gap, restart from the accelerometer angle */
#define FILTER_MAX_PITCH_DEG  80.0f     /* closer to 90, tan() grows without limit */

/* Private functions ---------------------------------------------------------*/

/* Reads three signed 16-bit values (x, y, z) that start at reg */
static HAL_StatusTypeDef read_axes(ICM20948_t *imu, uint8_t reg, int16_t raw[3])
{
  uint8_t bytes[6];   /* XH XL YH YL ZH ZL */

  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(imu->hi2c, imu->address, reg, I2C_MEMADD_SIZE_8BIT,
                                              bytes, sizeof(bytes), I2C_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    raw[0] = (int16_t)((bytes[0] << 8) | bytes[1]);
    raw[1] = (int16_t)((bytes[2] << 8) | bytes[3]);
    raw[2] = (int16_t)((bytes[4] << 8) | bytes[5]);
  }
  return status;
}

/* Brings an angle back into the -180 to +180 range */
static float wrap_180(float angle_deg)
{
  if (angle_deg > 180.0f)
  {
    angle_deg -= 360.0f;
  }
  else if (angle_deg < -180.0f)
  {
    angle_deg += 360.0f;
  }
  return angle_deg;
}

/* Public functions ----------------------------------------------------------*/

HAL_StatusTypeDef ICM20948_Init(ICM20948_t *imu, I2C_HandleTypeDef *hi2c, uint8_t address_7bit)
{
  *imu = (ICM20948_t){0};
  imu->hi2c = hi2c;
  imu->address = (uint16_t)(address_7bit << 1);
  imu->accel_scale = (ICM20948_Vector_t){1.0f, 1.0f, 1.0f};

  HAL_Delay(POWER_UP_DELAY_MS);

  uint8_t who_am_i = 0;
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(imu->hi2c, imu->address, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                                              &who_am_i, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    return status;
  }
  if (who_am_i != WHO_AM_I_VALUE)
  {
    return HAL_ERROR;   /* another device answered */
  }

  /* Wake the sensor: clear only the sleep bit, keep the others */
  uint8_t pwr = 0;
  status = HAL_I2C_Mem_Read(imu->hi2c, imu->address, REG_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT,
                            &pwr, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    return status;
  }
  pwr &= (uint8_t)~SLEEP_BIT;
  status = HAL_I2C_Mem_Write(imu->hi2c, imu->address, REG_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT,
                             &pwr, 1, I2C_TIMEOUT_MS);
  HAL_Delay(WAKE_DELAY_MS);
  return status;
}

HAL_StatusTypeDef ICM20948_CalibrateGyro(ICM20948_t *imu)
{
  int32_t sum[3] = {0, 0, 0};
  int16_t raw[3];
  uint16_t count = 0;

  for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++)
  {
    if (read_axes(imu, REG_GYRO_XOUT_H, raw) == HAL_OK)
    {
      sum[0] += raw[0];
      sum[1] += raw[1];
      sum[2] += raw[2];
      count++;
    }
    HAL_Delay(GYRO_CAL_DELAY_MS);
  }
  if (count == 0)   /* never divide by zero */
  {
    return HAL_ERROR;
  }
  imu->gyro_offset.x = ((float)sum[0] / count) / GYRO_LSB_PER_DPS;
  imu->gyro_offset.y = ((float)sum[1] / count) / GYRO_LSB_PER_DPS;
  imu->gyro_offset.z = ((float)sum[2] / count) / GYRO_LSB_PER_DPS;
  return HAL_OK;
}

HAL_StatusTypeDef ICM20948_Read(ICM20948_t *imu)
{
  int16_t raw[3];

  HAL_StatusTypeDef status = read_axes(imu, REG_ACCEL_XOUT_H, raw);
  if (status != HAL_OK)
  {
    return status;
  }
  imu->accel_g.x = (raw[0] / ACCEL_LSB_PER_G - imu->accel_offset.x) / imu->accel_scale.x;
  imu->accel_g.y = (raw[1] / ACCEL_LSB_PER_G - imu->accel_offset.y) / imu->accel_scale.y;
  imu->accel_g.z = (raw[2] / ACCEL_LSB_PER_G - imu->accel_offset.z) / imu->accel_scale.z;

  status = read_axes(imu, REG_GYRO_XOUT_H, raw);
  if (status != HAL_OK)
  {
    return status;
  }
  imu->gyro_dps.x = raw[0] / GYRO_LSB_PER_DPS - imu->gyro_offset.x;
  imu->gyro_dps.y = raw[1] / GYRO_LSB_PER_DPS - imu->gyro_offset.y;
  imu->gyro_dps.z = raw[2] / GYRO_LSB_PER_DPS - imu->gyro_offset.z;
  return HAL_OK;
}

void ICM20948_UpdateAngles(ICM20948_t *imu)
{
  const ICM20948_Vector_t *a = &imu->accel_g;
  const ICM20948_Vector_t *g = &imu->gyro_dps;

  /* Tilt from the direction of gravity, valid only when the board is not accelerating */
  imu->accel_roll_deg = atan2f(a->y, a->z) * RAD_TO_DEG;
  imu->accel_pitch_deg = atan2f(-a->x, sqrtf(a->y * a->y + a->z * a->z)) * RAD_TO_DEG;

  uint32_t now_ms = HAL_GetTick();
  imu->dt_s = (now_ms - imu->last_tick_ms) / 1000.0f;
  imu->last_tick_ms = now_ms;

  if (imu->dt_s > FILTER_MAX_DT_S)
  {
    imu->roll_deg = imu->accel_roll_deg;
    imu->pitch_deg = imu->accel_pitch_deg;
    return;
  }

  /* The gyroscope axes turn with the sensor: convert to roll and pitch rates */
  float roll_sin = sinf(imu->roll_deg / RAD_TO_DEG);
  float roll_cos = cosf(imu->roll_deg / RAD_TO_DEG);
  float pitch_rate_dps = g->y * roll_cos - g->z * roll_sin;
  float roll_rate_dps = g->x;
  if (fabsf(imu->pitch_deg) < FILTER_MAX_PITCH_DEG)   /* roll is not defined near +-90 pitch */
  {
    roll_rate_dps += (g->y * roll_sin + g->z * roll_cos) * tanf(imu->pitch_deg / RAD_TO_DEG);
  }

  /* Gyroscope step, then a small correction towards the accelerometer by the short way */
  float roll = wrap_180(imu->roll_deg + roll_rate_dps * imu->dt_s);
  imu->roll_deg = wrap_180(roll + (1.0f - FILTER_GYRO_WEIGHT) * wrap_180(imu->accel_roll_deg - roll));
  float pitch = imu->pitch_deg + pitch_rate_dps * imu->dt_s;
  imu->pitch_deg = pitch + (1.0f - FILTER_GYRO_WEIGHT) * (imu->accel_pitch_deg - pitch);
}

ICM20948_SideResult_t ICM20948_MeasureAccelSide(ICM20948_t *imu, ICM20948_AccelCal_t *cal)
{
  int32_t sum[3] = {0, 0, 0};
  int16_t raw[3];
  float avg[3];
  uint16_t count = 0;

  HAL_Delay(ACCEL_CAL_SETTLE_MS);
  for (uint16_t i = 0; i < ACCEL_CAL_SAMPLES; i++)
  {
    if (read_axes(imu, REG_ACCEL_XOUT_H, raw) == HAL_OK)
    {
      sum[0] += raw[0];
      sum[1] += raw[1];
      sum[2] += raw[2];
      count++;
    }
    HAL_Delay(ACCEL_CAL_DELAY_MS);
  }
  if (count == 0)
  {
    return ICM20948_SIDE_NO_DATA;
  }
  for (uint8_t i = 0; i < 3; i++)
  {
    avg[i] = ((float)sum[i] / count) / ACCEL_LSB_PER_G;
  }

  /* The vertical axis is the one with the largest reading */
  uint8_t axis = 0;
  if (fabsf(avg[1]) > fabsf(avg[axis])) { axis = 1; }
  if (fabsf(avg[2]) > fabsf(avg[axis])) { axis = 2; }

  if (fabsf(avg[(axis + 1) % 3]) > ACCEL_CAL_MAX_TILT_G ||
      fabsf(avg[(axis + 2) % 3]) > ACCEL_CAL_MAX_TILT_G)
  {
    return ICM20948_SIDE_TILTED;
  }

  uint8_t side = axis * 2;        /* +X = 0, +Y = 2, +Z = 4 */
  if (avg[axis] < 0.0f)
  {
    side++;                       /* -X = 1, -Y = 3, -Z = 5 */
  }
  cal->side_g[side] = avg[axis];
  cal->sides_done |= (uint8_t)(1U << side);

  if (cal->sides_done == ICM20948_SIDES_ALL)
  {
    imu->accel_offset.x = (cal->side_g[0] + cal->side_g[1]) / 2.0f;
    imu->accel_offset.y = (cal->side_g[2] + cal->side_g[3]) / 2.0f;
    imu->accel_offset.z = (cal->side_g[4] + cal->side_g[5]) / 2.0f;
    imu->accel_scale.x = (cal->side_g[0] - cal->side_g[1]) / 2.0f;
    imu->accel_scale.y = (cal->side_g[2] - cal->side_g[3]) / 2.0f;
    imu->accel_scale.z = (cal->side_g[4] - cal->side_g[5]) / 2.0f;
  }
  return ICM20948_SIDE_SAVED;
}
