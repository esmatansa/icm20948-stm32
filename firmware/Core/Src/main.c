/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>   /* fabsf, sqrtf, atan2f, sinf, cosf, tanf */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define I2C_ADDR_FIRST       0x08U
#define I2C_ADDR_LAST        0x77U
#define I2C_SCAN_TRIALS      2U
#define I2C_SCAN_TIMEOUT_MS  10U
#define I2C_MAX_FOUND        8U


#define ICM20948_ADDR            (0x69U << 1)   /* 0xD2, form that HAL expects */
#define ICM20948_REG_WHO_AM_I    0x00U
#define ICM20948_WHO_AM_I_VALUE  0xEAU
#define ICM20948_TIMEOUT_MS      100U


#define ICM20948_REG_PWR_MGMT_1  0x06U
#define ICM20948_SLEEP_BIT       (1U << 6)   /* 0100 0000 */
#define ICM20948_WAKE_DELAY_MS   50U         /* gyro needs about 35 ms to start */

#define ICM20948_REG_ACCEL_XOUT_H  0x2DU
#define ICM20948_ACCEL_BYTES       6U
#define ICM20948_READ_PERIOD_MS    10U

#define ICM20948_ACCEL_LSB_PER_G  16384.0f   /* sensitivity at +-2 g */

#define ICM20948_REG_GYRO_XOUT_H   0x33U
#define ICM20948_GYRO_BYTES        6U
#define ICM20948_GYRO_LSB_PER_DPS  131.0f   /* sensitivity at +-250 dps */

#define GYRO_CAL_SAMPLES   500U
#define GYRO_CAL_DELAY_MS  2U
#define GYRO_CHECK_SAMPLES 500U   /* about 6 s at 80 reads per second */

#define ACCEL_CAL_SAMPLES    200U
#define ACCEL_CAL_DELAY_MS   5U
#define ACCEL_CAL_SETTLE_MS  500U    /* wait until the button press stops shaking the board */
#define ACCEL_CAL_MAX_TILT_G 0.15f   /* the two horizontal axes must stay below this */
#define ACCEL_SIDE_COUNT     6U
#define ACCEL_SIDES_ALL      0x3FU   /* 0011 1111: all six sides measured */

#define RAD_TO_DEG           57.29578f   /* 180 / pi */

#define FILTER_GYRO_WEIGHT   0.98f   /* the accelerometer gets the remaining 0.02 */
#define FILTER_MAX_DT_S      0.1f    /* after a longer gap, restart from the accelerometer angle */
#define FILTER_MAX_PITCH_DEG 80.0f   /* closer to 90, tan() grows without limit */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */

volatile uint8_t found_addr[I2C_MAX_FOUND];   /* addresses that answered */
volatile uint8_t found_count = 0;             /* how many answered */

uint8_t who_am_i = 0;                       /* the byte we read */
HAL_StatusTypeDef icm_status = HAL_ERROR;   /* did the read succeed? */

uint8_t pwr_before = 0;   /* register value before waking */
uint8_t pwr_new = 0;      /* value we will write */
uint8_t pwr_after = 0;    /* read back to verify */

uint8_t accel_bytes[ICM20948_ACCEL_BYTES];   /* XH XL YH YL ZH ZL */
int16_t accel_x_raw = 0;
int16_t accel_y_raw = 0;
int16_t accel_z_raw = 0;

float accel_x_g = 0.0f;
float accel_y_g = 0.0f;
float accel_z_g = 0.0f;


uint8_t gyro_bytes[ICM20948_GYRO_BYTES];   /* XH XL YH YL ZH ZL */
int16_t gyro_x_raw = 0;
int16_t gyro_y_raw = 0;
int16_t gyro_z_raw = 0;
float gyro_x_dps = 0.0f;
float gyro_y_dps = 0.0f;
float gyro_z_dps = 0.0f;

float gyro_x_offset = 0.0f;   /* in dps */
float gyro_y_offset = 0.0f;
float gyro_z_offset = 0.0f;
uint16_t cal_count = 0;       /* successful samples */

float gyro_x_sum = 0.0f;      /* running totals for the check */
float gyro_y_sum = 0.0f;
float gyro_z_sum = 0.0f;
float gyro_x_avg = 0.0f;      /* should be close to 0 when still */
float gyro_y_avg = 0.0f;
float gyro_z_avg = 0.0f;
uint16_t check_count = 0;

float accel_side_g[ACCEL_SIDE_COUNT] = {0.0f};   /* averages: +X -X +Y -Y +Z -Z */
uint8_t accel_sides_done = 0;                    /* one bit for each measured side */
float accel_x_offset = -0.0178f;   /* in g, from the six-side calibration of this sensor */
float accel_y_offset = -0.0275f;
float accel_z_offset = -0.0334f;
float accel_x_scale = 0.9975f;     /* 1.0 means no correction */
float accel_y_scale = 0.9997f;
float accel_z_scale = 1.0095f;
float accel_total_g = 0.0f;    /* should be 1.0 when still, in any position */

float accel_roll_deg = 0.0f;    /* rotation around the x axis, -180 to +180 */
float accel_pitch_deg = 0.0f;   /* x axis up or down, -90 to +90 */

float roll_deg = 0.0f;          /* gyroscope and accelerometer combined */
float pitch_deg = 0.0f;
float dt_s = 0.0f;              /* measured time between two gyroscope reads */
uint32_t last_tick_ms = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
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

/* Measures the side that faces up now. After six sides, computes offset and scale. */
static void accel_measure_side(void)
{
  int32_t sum[3] = {0, 0, 0};
  float avg[3];
  uint16_t count = 0;

  HAL_GPIO_WritePin(led3_GPIO_Port, led3_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(led4_GPIO_Port, led4_Pin, GPIO_PIN_SET);     /* blue: measuring */
  HAL_Delay(ACCEL_CAL_SETTLE_MS);

  for (uint16_t i = 0; i < ACCEL_CAL_SAMPLES; i++)
  {
    if (HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, ICM20948_REG_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, accel_bytes, ICM20948_ACCEL_BYTES, ICM20948_TIMEOUT_MS) == HAL_OK)
    {
      sum[0] += (int16_t)((accel_bytes[0] << 8) | accel_bytes[1]);
      sum[1] += (int16_t)((accel_bytes[2] << 8) | accel_bytes[3]);
      sum[2] += (int16_t)((accel_bytes[4] << 8) | accel_bytes[5]);
      count++;
    }
    HAL_Delay(ACCEL_CAL_DELAY_MS);
  }
  HAL_GPIO_WritePin(led4_GPIO_Port, led4_Pin, GPIO_PIN_RESET);

  if (count == 0)
  {
    HAL_GPIO_WritePin(led3_GPIO_Port, led3_Pin, GPIO_PIN_SET);   /* red: no data */
    return;
  }
  for (uint8_t i = 0; i < 3; i++)
  {
    avg[i] = ((float)sum[i] / count) / ICM20948_ACCEL_LSB_PER_G;
  }

  /* The vertical axis is the one with the largest reading */
  uint8_t axis = 0;
  if (fabsf(avg[1]) > fabsf(avg[axis])) { axis = 1; }
  if (fabsf(avg[2]) > fabsf(avg[axis])) { axis = 2; }

  if (fabsf(avg[(axis + 1) % 3]) > ACCEL_CAL_MAX_TILT_G ||
      fabsf(avg[(axis + 2) % 3]) > ACCEL_CAL_MAX_TILT_G)
  {
    HAL_GPIO_WritePin(led3_GPIO_Port, led3_Pin, GPIO_PIN_SET);   /* red: too tilted, try again */
    return;
  }

  uint8_t side = axis * 2;        /* +X = 0, +Y = 2, +Z = 4 */
  if (avg[axis] < 0.0f)
  {
    side++;                       /* -X = 1, -Y = 3, -Z = 5 */
  }
  accel_side_g[side] = avg[axis];
  accel_sides_done |= (1U << side);

  if (accel_sides_done == ACCEL_SIDES_ALL)
  {
    accel_x_offset = (accel_side_g[0] + accel_side_g[1]) / 2.0f;
    accel_y_offset = (accel_side_g[2] + accel_side_g[3]) / 2.0f;
    accel_z_offset = (accel_side_g[4] + accel_side_g[5]) / 2.0f;
    accel_x_scale = (accel_side_g[0] - accel_side_g[1]) / 2.0f;
    accel_y_scale = (accel_side_g[2] - accel_side_g[3]) / 2.0f;
    accel_z_scale = (accel_side_g[4] - accel_side_g[5]) / 2.0f;
    HAL_GPIO_WritePin(led4_GPIO_Port, led4_Pin, GPIO_PIN_SET);   /* blue stays on: finished */
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */


  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(100);   /* sensor needs up to 100 ms after power-up */

  for (uint8_t addr = I2C_ADDR_FIRST; addr <= I2C_ADDR_LAST; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), I2C_SCAN_TRIALS, I2C_SCAN_TIMEOUT_MS) == HAL_OK)
    {
      if (found_count < I2C_MAX_FOUND)   /* do not write past the array */
      {
        found_addr[found_count] = addr;
        found_count++;
      }
    }
  }



  icm_status = HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, ICM20948_REG_WHO_AM_I,
                                I2C_MEMADD_SIZE_8BIT, &who_am_i, 1, ICM20948_TIMEOUT_MS);

  if (icm_status == HAL_OK  && who_am_i == ICM20948_WHO_AM_I_VALUE)
  {
    HAL_GPIO_WritePin(led1_GPIO_Port, led1_Pin, GPIO_PIN_SET);   /* green: found */
  }
  else
  {
    HAL_GPIO_WritePin(led3_GPIO_Port, led3_Pin, GPIO_PIN_SET);   /* red: problem */
  }


  icm_status = HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, ICM20948_REG_PWR_MGMT_1,
                                I2C_MEMADD_SIZE_8BIT, &pwr_before, 1, ICM20948_TIMEOUT_MS);
  if (icm_status == HAL_OK)
  {
    pwr_new = pwr_before;
    pwr_new &= ~ICM20948_SLEEP_BIT;   /* clear the sleep bit in pwr_new */
    icm_status = HAL_I2C_Mem_Write(&hi2c1, ICM20948_ADDR, ICM20948_REG_PWR_MGMT_1,
                                   I2C_MEMADD_SIZE_8BIT, &pwr_new, 1, ICM20948_TIMEOUT_MS);
  }
  if (icm_status == HAL_OK)
  {
    HAL_Delay(ICM20948_WAKE_DELAY_MS);
    icm_status = HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, ICM20948_REG_PWR_MGMT_1,
                                  I2C_MEMADD_SIZE_8BIT, &pwr_after, 1, ICM20948_TIMEOUT_MS);
  }

  /* Gyro calibration: average the readings while the board is still */
  int32_t sum_x = 0;
  int32_t sum_y = 0;
  int32_t sum_z = 0;

  HAL_GPIO_WritePin(led2_GPIO_Port, led2_Pin, GPIO_PIN_SET);     /* orange: do not move */
  for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++)
  {
    if (HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, ICM20948_REG_GYRO_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, gyro_bytes, ICM20948_GYRO_BYTES, ICM20948_TIMEOUT_MS) == HAL_OK)
    {
      sum_x += (int16_t)((gyro_bytes[0] << 8) | gyro_bytes[1]);
      sum_y += (int16_t)((gyro_bytes[2] << 8) | gyro_bytes[3]);
      sum_z += (int16_t)((gyro_bytes[4] << 8) | gyro_bytes[5]);
      cal_count++;
    }
    HAL_Delay(GYRO_CAL_DELAY_MS);
  }
  if (cal_count > 0)   /* never divide by zero */
  {
    gyro_x_offset = ((float)sum_x / cal_count) / ICM20948_GYRO_LSB_PER_DPS;
    gyro_y_offset = ((float)sum_y / cal_count) / ICM20948_GYRO_LSB_PER_DPS;
    gyro_z_offset = ((float)sum_z / cal_count) / ICM20948_GYRO_LSB_PER_DPS;
  }
  HAL_GPIO_WritePin(led2_GPIO_Port, led2_Pin, GPIO_PIN_RESET);   /* done */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET)   /* blue button pressed */
    {
      accel_measure_side();
    }

    icm_status = HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, ICM20948_REG_ACCEL_XOUT_H,
                                  I2C_MEMADD_SIZE_8BIT, accel_bytes, ICM20948_ACCEL_BYTES, ICM20948_TIMEOUT_MS);
    if (icm_status == HAL_OK)
    {
      accel_x_raw = (int16_t)((accel_bytes[0] << 8) | accel_bytes[1]);
      accel_y_raw = (int16_t)((accel_bytes[2] << 8) | accel_bytes[3]);
      accel_z_raw = (int16_t)((accel_bytes[4] << 8) | accel_bytes[5]);

      accel_x_g = (accel_x_raw / ICM20948_ACCEL_LSB_PER_G - accel_x_offset) / accel_x_scale;
      accel_y_g = (accel_y_raw / ICM20948_ACCEL_LSB_PER_G - accel_y_offset) / accel_y_scale;
      accel_z_g = (accel_z_raw / ICM20948_ACCEL_LSB_PER_G - accel_z_offset) / accel_z_scale;
      accel_total_g = sqrtf(accel_x_g * accel_x_g + accel_y_g * accel_y_g + accel_z_g * accel_z_g);

      /* Tilt from the direction of gravity, valid only when the board is not accelerating */
      accel_roll_deg = atan2f(accel_y_g, accel_z_g) * RAD_TO_DEG;
      accel_pitch_deg = atan2f(-accel_x_g, sqrtf(accel_y_g * accel_y_g + accel_z_g * accel_z_g)) * RAD_TO_DEG;
    }

    icm_status = HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, ICM20948_REG_GYRO_XOUT_H,
                                  I2C_MEMADD_SIZE_8BIT, gyro_bytes, ICM20948_GYRO_BYTES, ICM20948_TIMEOUT_MS);
    if (icm_status == HAL_OK)
    {
      gyro_x_raw = (int16_t)((gyro_bytes[0] << 8) | gyro_bytes[1]);
      gyro_y_raw = (int16_t)((gyro_bytes[2] << 8) | gyro_bytes[3]);
      gyro_z_raw = (int16_t)((gyro_bytes[4] << 8) | gyro_bytes[5]);

      gyro_x_dps = gyro_x_raw / ICM20948_GYRO_LSB_PER_DPS - gyro_x_offset;
      gyro_y_dps = gyro_y_raw / ICM20948_GYRO_LSB_PER_DPS - gyro_y_offset;
      gyro_z_dps = gyro_z_raw / ICM20948_GYRO_LSB_PER_DPS - gyro_z_offset;

      uint32_t now_ms = HAL_GetTick();
      dt_s = (now_ms - last_tick_ms) / 1000.0f;
      last_tick_ms = now_ms;

      /* Complementary filter. Roll is not defined when the x axis points straight up or down. */
      if (dt_s > FILTER_MAX_DT_S)
      {
        roll_deg = accel_roll_deg;
        pitch_deg = accel_pitch_deg;
      }
      else
      {
        /* The gyroscope axes turn with the sensor: convert to roll and pitch rates */
        float roll_sin = sinf(roll_deg / RAD_TO_DEG);
        float roll_cos = cosf(roll_deg / RAD_TO_DEG);
        float pitch_rate_dps = gyro_y_dps * roll_cos - gyro_z_dps * roll_sin;
        float roll_rate_dps = gyro_x_dps;
        if (fabsf(pitch_deg) < FILTER_MAX_PITCH_DEG)
        {
          roll_rate_dps += (gyro_y_dps * roll_sin + gyro_z_dps * roll_cos) * tanf(pitch_deg / RAD_TO_DEG);
        }

        /* Gyroscope step, then a small correction towards the accelerometer by the short way */
        roll_deg = wrap_180(roll_deg + roll_rate_dps * dt_s);
        roll_deg = wrap_180(roll_deg + (1.0f - FILTER_GYRO_WEIGHT) * wrap_180(accel_roll_deg - roll_deg));
        pitch_deg += pitch_rate_dps * dt_s;
        pitch_deg += (1.0f - FILTER_GYRO_WEIGHT) * (accel_pitch_deg - pitch_deg);
      }

      /* Calibration check: average of the corrected values */
      gyro_x_sum += gyro_x_dps;
      gyro_y_sum += gyro_y_dps;
      gyro_z_sum += gyro_z_dps;
      check_count++;
      if (check_count >= GYRO_CHECK_SAMPLES)
      {
        gyro_x_avg = gyro_x_sum / check_count;
        gyro_y_avg = gyro_y_sum / check_count;
        gyro_z_avg = gyro_z_sum / check_count;
        gyro_x_sum = 0.0f;
        gyro_y_sum = 0.0f;
        gyro_z_sum = 0.0f;
        check_count = 0;
      }
    }
    HAL_Delay(ICM20948_READ_PERIOD_MS);   /* about 80 reads per second with the I2C time */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_I2C_SPI_GPIO_Port, CS_I2C_SPI_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, led1_Pin|led2_Pin|led3_Pin|led4_Pin
                          |Audio_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : CS_I2C_SPI_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CS_I2C_SPI_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PDM_OUT_Pin */
  GPIO_InitStruct.Pin = PDM_OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PDM_OUT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : I2S3_WS_Pin */
  GPIO_InitStruct.Pin = I2S3_WS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(I2S3_WS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SPI1_SCK_Pin SPI1_MISO_Pin SPI1_MOSI_Pin */
  GPIO_InitStruct.Pin = SPI1_SCK_Pin|SPI1_MISO_Pin|SPI1_MOSI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : BOOT1_Pin */
  GPIO_InitStruct.Pin = BOOT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CLK_IN_Pin */
  GPIO_InitStruct.Pin = CLK_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(CLK_IN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : led1_Pin led2_Pin led3_Pin led4_Pin
                           Audio_RST_Pin */
  GPIO_InitStruct.Pin = led1_Pin|led2_Pin|led3_Pin|led4_Pin
                          |Audio_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : I2S3_MCK_Pin I2S3_SCK_Pin I2S3_SD_Pin */
  GPIO_InitStruct.Pin = I2S3_MCK_Pin|I2S3_SCK_Pin|I2S3_SD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : VBUS_FS_Pin */
  GPIO_InitStruct.Pin = VBUS_FS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(VBUS_FS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : OTG_FS_ID_Pin OTG_FS_DM_Pin OTG_FS_DP_Pin */
  GPIO_InitStruct.Pin = OTG_FS_ID_Pin|OTG_FS_DM_Pin|OTG_FS_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_OverCurrent_Pin */
  GPIO_InitStruct.Pin = OTG_FS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
