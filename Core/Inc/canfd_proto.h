#ifndef CANFD_PROTO_H
#define CANFD_PROTO_H

#include "main.h"
#include <stdint.h>

#define CANFD_PROTO_DLC_BYTES      12U
#define CANFD_PROTO_MOTOR_MIN_ID   1U
#define CANFD_PROTO_MOTOR_MAX_ID   6U

typedef enum
{
  CANFD_PROTO_CMD_PING = 0xF0U,
  CANFD_PROTO_CMD_HANDSHAKE = 0xF2U,
  CANFD_PROTO_CMD_CALIB_ENCODER = 0xF4U,
  CANFD_PROTO_CMD_SETUP_LIMITS = 0xF5U,
  CANFD_PROTO_CMD_MOTOR_ENABLE = 0xFCU,
  CANFD_PROTO_CMD_MOTOR_DISABLE = 0xFDU
} CanfdProto_Command_t;

HAL_StatusTypeDef CanfdProto_InitInternalLoopback(void);
void CanfdProto_Task(void);

HAL_StatusTypeDef CanfdProto_SendPing(uint8_t motor_id);
HAL_StatusTypeDef CanfdProto_SendHandshake(uint8_t motor_id);
HAL_StatusTypeDef CanfdProto_SendSetupLimits(uint8_t motor_id);
HAL_StatusTypeDef CanfdProto_SendCalibEncoder(uint8_t motor_id);
HAL_StatusTypeDef CanfdProto_SendMotorEnable(uint8_t motor_id);
HAL_StatusTypeDef CanfdProto_SendMotorDisable(uint8_t motor_id);
HAL_StatusTypeDef CanfdProto_SendPdSoftZero(uint8_t motor_id);
HAL_StatusTypeDef CanfdProto_SendPdStandardZero(uint8_t motor_id);

#endif /* CANFD_PROTO_H */
