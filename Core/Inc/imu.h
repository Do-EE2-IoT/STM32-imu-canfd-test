#ifndef IMU_H
#define IMU_H

#include "main.h"
#include <stdint.h>

typedef struct
{
  int16_t accel_x_raw;
  int16_t accel_y_raw;
  int16_t accel_z_raw;
  int16_t gyro_x_raw;
  int16_t gyro_y_raw;
  int16_t gyro_z_raw;
  int32_t accel_x_mg;
  int32_t accel_y_mg;
  int32_t accel_z_mg;
  int32_t gyro_x_mdps;
  int32_t gyro_y_mdps;
  int32_t gyro_z_mdps;
} Imu_Data_t;

HAL_StatusTypeDef Imu_Init(void);
HAL_StatusTypeDef Imu_Read(Imu_Data_t *data);

#endif /* IMU_H */
