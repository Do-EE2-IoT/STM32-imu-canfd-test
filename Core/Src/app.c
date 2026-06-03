#include "app.h"

#include "canfd_proto.h"
#include "debug_log.h"
#include "imu.h"

#define APP_IMU_PERIOD_MS 3000U

static uint32_t imu_last_tick;
static uint8_t imu_ready;

void App_Init(void)
{
  DebugLog_Init(115200U);
  log_printf("\nBoot\n");
  (void)CanfdProto_InitInternalLoopback();

  if (Imu_Init() == HAL_OK)
  {
    imu_ready = 1U;
    log_printf("MPU6050 ready at 0x68\n");
  }
  else
  {
    imu_ready = 0U;
    log_printf("MPU6050 init failed\n");
  }

  imu_last_tick = HAL_GetTick();
}

void App_Run(void)
{
  uint32_t now = HAL_GetTick();
  Imu_Data_t imu_data;

  CanfdProto_Task();

  if ((now - imu_last_tick) < APP_IMU_PERIOD_MS)
  {
    return;
  }

  imu_last_tick = now;
  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

  if (imu_ready == 0U)
  {
    if (Imu_Init() == HAL_OK)
    {
      imu_ready = 1U;
      log_printf("MPU6050 ready at 0x68\n");
    }
    else
    {
      log_printf("MPU6050 not ready\n");
    }
    return;
  }

  if (Imu_Read(&imu_data) != HAL_OK)
  {
    imu_ready = 0U;
    log_printf("MPU6050 read failed\n");
    return;
  }

  log_printf("ACC mg x=%ld y=%ld z=%ld | GYRO mdps x=%ld y=%ld z=%ld\n",
             (long)imu_data.accel_x_mg, (long)imu_data.accel_y_mg, (long)imu_data.accel_z_mg,
             (long)imu_data.gyro_x_mdps, (long)imu_data.gyro_y_mdps, (long)imu_data.gyro_z_mdps);
}
