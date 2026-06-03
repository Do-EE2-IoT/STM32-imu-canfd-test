#include "imu.h"

#include <stddef.h>

#define MPU6050_ADDR_7BIT      0x68U
#define MPU6050_ADDR_HAL       (MPU6050_ADDR_7BIT << 1)

#define MPU6050_REG_SMPLRT_DIV 0x19U
#define MPU6050_REG_CONFIG     0x1AU
#define MPU6050_REG_GYRO_CFG   0x1BU
#define MPU6050_REG_ACCEL_CFG  0x1CU
#define MPU6050_REG_ACCEL_XOUT 0x3BU
#define MPU6050_REG_PWR_MGMT_1 0x6BU
#define MPU6050_REG_WHO_AM_I   0x75U

#define MPU6050_I2C_TIMEOUT_MS 100U

static I2C_HandleTypeDef hi2c1;

static HAL_StatusTypeDef Imu_I2C1_Init(void);
static HAL_StatusTypeDef Imu_WriteReg(uint8_t reg, uint8_t value);
static HAL_StatusTypeDef Imu_ReadReg(uint8_t reg, uint8_t *value);
static HAL_StatusTypeDef Imu_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len);
static int16_t Imu_MakeInt16(uint8_t msb, uint8_t lsb);

HAL_StatusTypeDef Imu_Init(void)
{
  HAL_StatusTypeDef status;
  uint8_t who_am_i = 0U;

  status = Imu_I2C1_Init();
  if (status != HAL_OK)
  {
    return status;
  }

  status = HAL_I2C_IsDeviceReady(&hi2c1, MPU6050_ADDR_HAL, 3U, MPU6050_I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    return status;
  }

  status = Imu_ReadReg(MPU6050_REG_WHO_AM_I, &who_am_i);
  if (status != HAL_OK)
  {
    return status;
  }

  if (who_am_i != MPU6050_ADDR_7BIT)
  {
    return HAL_ERROR;
  }

  status = Imu_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x00U);
  if (status != HAL_OK)
  {
    return status;
  }

  HAL_Delay(100U);

  status = Imu_WriteReg(MPU6050_REG_SMPLRT_DIV, 0x07U);
  if (status != HAL_OK)
  {
    return status;
  }

  status = Imu_WriteReg(MPU6050_REG_CONFIG, 0x03U);
  if (status != HAL_OK)
  {
    return status;
  }

  status = Imu_WriteReg(MPU6050_REG_GYRO_CFG, 0x00U);
  if (status != HAL_OK)
  {
    return status;
  }

  return Imu_WriteReg(MPU6050_REG_ACCEL_CFG, 0x00U);
}

HAL_StatusTypeDef Imu_Read(Imu_Data_t *data)
{
  uint8_t raw[14];
  HAL_StatusTypeDef status;

  if (data == NULL)
  {
    return HAL_ERROR;
  }

  status = Imu_ReadRegs(MPU6050_REG_ACCEL_XOUT, raw, sizeof(raw));
  if (status != HAL_OK)
  {
    return status;
  }

  data->accel_x_raw = Imu_MakeInt16(raw[0], raw[1]);
  data->accel_y_raw = Imu_MakeInt16(raw[2], raw[3]);
  data->accel_z_raw = Imu_MakeInt16(raw[4], raw[5]);
  data->gyro_x_raw = Imu_MakeInt16(raw[8], raw[9]);
  data->gyro_y_raw = Imu_MakeInt16(raw[10], raw[11]);
  data->gyro_z_raw = Imu_MakeInt16(raw[12], raw[13]);

  data->accel_x_mg = ((int32_t)data->accel_x_raw * 1000L) / 16384L;
  data->accel_y_mg = ((int32_t)data->accel_y_raw * 1000L) / 16384L;
  data->accel_z_mg = ((int32_t)data->accel_z_raw * 1000L) / 16384L;
  data->gyro_x_mdps = ((int32_t)data->gyro_x_raw * 1000L) / 131L;
  data->gyro_y_mdps = ((int32_t)data->gyro_y_raw * 1000L) / 131L;
  data->gyro_z_mdps = ((int32_t)data->gyro_z_raw * 1000L) / 131L;

  return HAL_OK;
}

static HAL_StatusTypeDef Imu_I2C1_Init(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_I2C123;
  PeriphClkInitStruct.I2c123ClockSelection = RCC_I2C123CLKSOURCE_D2PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    return HAL_ERROR;
  }

  __HAL_RCC_I2C1_CLK_ENABLE();

  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10C0ECFFU;
  hi2c1.Init.OwnAddress1 = 0U;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0U;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0U);
}

static HAL_StatusTypeDef Imu_WriteReg(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT,
                           &value, 1U, MPU6050_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef Imu_ReadReg(uint8_t reg, uint8_t *value)
{
  return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT,
                          value, 1U, MPU6050_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef Imu_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT,
                          data, len, MPU6050_I2C_TIMEOUT_MS);
}

static int16_t Imu_MakeInt16(uint8_t msb, uint8_t lsb)
{
  return (int16_t)(((uint16_t)msb << 8) | lsb);
}
