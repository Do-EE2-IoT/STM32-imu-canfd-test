#include "canfd_proto.h"

#include "debug_log.h"
#include <string.h>

#define CANFD_PROTO_TEST_PERIOD_MS 1000U
#define CANFD_PROTO_RX_TIMEOUT_MS  20U

typedef struct
{
  const char *name;
  uint8_t motor_id;
  const uint8_t *payload;
} CanfdProto_TestFrame_t;

extern FDCAN_HandleTypeDef hfdcan1;

static const uint8_t canfd_ping[CANFD_PROTO_DLC_BYTES] =
{
  0xF0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
  0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xF0U
};

static const uint8_t canfd_handshake[CANFD_PROTO_DLC_BYTES] =
{
  0xF0U, 0x09U, 0x00U, 0x00U, 0x00U, 0x00U,
  0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xF2U
};

static const uint8_t canfd_calib_encoder[CANFD_PROTO_DLC_BYTES] =
{
  0xF0U, 0x04U, 0x4CU, 0x00U, 0x00U, 0x00U,
  0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xF4U
};

static const uint8_t canfd_motor_enable[CANFD_PROTO_DLC_BYTES] =
{
  0xF0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
  0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xFCU
};

static const uint8_t canfd_motor_disable[CANFD_PROTO_DLC_BYTES] =
{
  0xF0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
  0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xFDU
};

static const uint8_t canfd_setup_limits[CANFD_PROTO_MOTOR_MAX_ID][CANFD_PROTO_DLC_BYTES] =
{
  {0xF0U, 0x86U, 0x5BU, 0x74U, 0x77U, 0x80U, 0xACU, 0x00U, 0x00U, 0x00U, 0x00U, 0xF5U},
  {0xF0U, 0x8EU, 0xDEU, 0x60U, 0xA4U, 0x80U, 0xACU, 0x00U, 0x00U, 0x00U, 0x00U, 0xF5U},
  {0xF0U, 0x91U, 0xB3U, 0x80U, 0x14U, 0x80U, 0xACU, 0x00U, 0x00U, 0x00U, 0x00U, 0xF5U},
  {0xF0U, 0x8BU, 0x99U, 0x79U, 0xA5U, 0x80U, 0xACU, 0x00U, 0x00U, 0x00U, 0x00U, 0xF5U},
  {0xF0U, 0x9FU, 0x5CU, 0x71U, 0x23U, 0x80U, 0xACU, 0x00U, 0x00U, 0x00U, 0x00U, 0xF5U},
  {0xF0U, 0x7FU, 0xECU, 0x6EU, 0x4DU, 0x80U, 0xACU, 0x00U, 0x00U, 0x00U, 0x00U, 0xF5U}
};

static const uint8_t canfd_pd_soft_zero[CANFD_PROTO_DLC_BYTES] =
{
  0x00U, 0x80U, 0x00U, 0x7FU, 0xFEU, 0x00U,
  0x32U, 0x00U, 0x64U, 0x7FU, 0xFFU, 0x00U
};

static const uint8_t canfd_pd_standard_zero[CANFD_PROTO_DLC_BYTES] =
{
  0x00U, 0x80U, 0x00U, 0x7FU, 0xFEU, 0x01U,
  0x2CU, 0x02U, 0x58U, 0x7FU, 0xFFU, 0x00U
};

static const CanfdProto_TestFrame_t canfd_test_frames[] =
{
  {"PING", 1U, canfd_ping},
  {"HANDSHAKE", 1U, canfd_handshake},
  {"SETUP_LIMITS_M1", 1U, canfd_setup_limits[0]},
  {"CALIB_ENCODER", 1U, canfd_calib_encoder},
  {"MOTOR_ENABLE", 1U, canfd_motor_enable},
  {"PD_SOFT_ZERO", 1U, canfd_pd_soft_zero},
  {"PD_STANDARD_ZERO", 1U, canfd_pd_standard_zero},
  {"MOTOR_DISABLE", 1U, canfd_motor_disable},
  {"SETUP_LIMITS_M2", 2U, canfd_setup_limits[1]},
  {"SETUP_LIMITS_M3", 3U, canfd_setup_limits[2]},
  {"SETUP_LIMITS_M4", 4U, canfd_setup_limits[3]},
  {"SETUP_LIMITS_M5", 5U, canfd_setup_limits[4]},
  {"SETUP_LIMITS_M6", 6U, canfd_setup_limits[5]}
};

static uint32_t canfd_last_test_tick;
static uint32_t canfd_test_index;
static uint8_t canfd_ready;

static HAL_StatusTypeDef CanfdProto_ReconfigureFdcan1(void);
static HAL_StatusTypeDef CanfdProto_SendFrame(const char *name, uint8_t motor_id, const uint8_t *payload);
static HAL_StatusTypeDef CanfdProto_ReadLoopback(const char *name, uint8_t motor_id, const uint8_t *expected);
static void CanfdProto_LogFrame(const char *prefix, uint32_t can_id, const uint8_t *data, uint8_t len);
static uint8_t CanfdProto_IsValidMotorId(uint8_t motor_id);

HAL_StatusTypeDef CanfdProto_InitInternalLoopback(void)
{
  HAL_StatusTypeDef status;

  status = CanfdProto_ReconfigureFdcan1();
  if (status != HAL_OK)
  {
    canfd_ready = 0U;
    log_printf("CANFD loopback init failed: %lu\n", (unsigned long)HAL_FDCAN_GetError(&hfdcan1));
    return status;
  }

  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    canfd_ready = 0U;
    log_printf("CANFD global filter failed\n");
    return HAL_ERROR;
  }

  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    canfd_ready = 0U;
    log_printf("CANFD start failed: %lu\n", (unsigned long)HAL_FDCAN_GetError(&hfdcan1));
    return HAL_ERROR;
  }

  canfd_ready = 1U;
  canfd_test_index = 0U;
  canfd_last_test_tick = HAL_GetTick();
  log_printf("CANFD internal loopback ready\n");
  return HAL_OK;
}

void CanfdProto_Task(void)
{
  uint32_t now = HAL_GetTick();
  const CanfdProto_TestFrame_t *test_frame;

  if (canfd_ready == 0U)
  {
    return;
  }

  if ((now - canfd_last_test_tick) < CANFD_PROTO_TEST_PERIOD_MS)
  {
    return;
  }

  canfd_last_test_tick = now;
  test_frame = &canfd_test_frames[canfd_test_index];
  (void)CanfdProto_SendFrame(test_frame->name, test_frame->motor_id, test_frame->payload);

  canfd_test_index++;
  if (canfd_test_index >= (sizeof(canfd_test_frames) / sizeof(canfd_test_frames[0])))
  {
    canfd_test_index = 0U;
  }
}

HAL_StatusTypeDef CanfdProto_SendPing(uint8_t motor_id)
{
  return CanfdProto_SendFrame("PING", motor_id, canfd_ping);
}

HAL_StatusTypeDef CanfdProto_SendHandshake(uint8_t motor_id)
{
  return CanfdProto_SendFrame("HANDSHAKE", motor_id, canfd_handshake);
}

HAL_StatusTypeDef CanfdProto_SendSetupLimits(uint8_t motor_id)
{
  if (CanfdProto_IsValidMotorId(motor_id) == 0U)
  {
    return HAL_ERROR;
  }

  return CanfdProto_SendFrame("SETUP_LIMITS", motor_id, canfd_setup_limits[motor_id - 1U]);
}

HAL_StatusTypeDef CanfdProto_SendCalibEncoder(uint8_t motor_id)
{
  return CanfdProto_SendFrame("CALIB_ENCODER", motor_id, canfd_calib_encoder);
}

HAL_StatusTypeDef CanfdProto_SendMotorEnable(uint8_t motor_id)
{
  return CanfdProto_SendFrame("MOTOR_ENABLE", motor_id, canfd_motor_enable);
}

HAL_StatusTypeDef CanfdProto_SendMotorDisable(uint8_t motor_id)
{
  return CanfdProto_SendFrame("MOTOR_DISABLE", motor_id, canfd_motor_disable);
}

HAL_StatusTypeDef CanfdProto_SendPdSoftZero(uint8_t motor_id)
{
  return CanfdProto_SendFrame("PD_SOFT_ZERO", motor_id, canfd_pd_soft_zero);
}

HAL_StatusTypeDef CanfdProto_SendPdStandardZero(uint8_t motor_id)
{
  return CanfdProto_SendFrame("PD_STANDARD_ZERO", motor_id, canfd_pd_standard_zero);
}

static HAL_StatusTypeDef CanfdProto_ReconfigureFdcan1(void)
{
  (void)HAL_FDCAN_Stop(&hfdcan1);
  (void)HAL_FDCAN_DeInit(&hfdcan1);

  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_NO_BRS;
  hfdcan1.Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 16U;
  hfdcan1.Init.NominalSyncJumpWidth = 1U;
  hfdcan1.Init.NominalTimeSeg1 = 2U;
  hfdcan1.Init.NominalTimeSeg2 = 2U;
  hfdcan1.Init.DataPrescaler = 4U;
  hfdcan1.Init.DataSyncJumpWidth = 1U;
  hfdcan1.Init.DataTimeSeg1 = 2U;
  hfdcan1.Init.DataTimeSeg2 = 2U;
  hfdcan1.Init.MessageRAMOffset = 0U;
  hfdcan1.Init.StdFiltersNbr = 0U;
  hfdcan1.Init.ExtFiltersNbr = 0U;
  hfdcan1.Init.RxFifo0ElmtsNbr = 8U;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_12;
  hfdcan1.Init.RxFifo1ElmtsNbr = 0U;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_12;
  hfdcan1.Init.RxBuffersNbr = 0U;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_12;
  hfdcan1.Init.TxEventsNbr = 0U;
  hfdcan1.Init.TxBuffersNbr = 0U;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 8U;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_12;

  return HAL_FDCAN_Init(&hfdcan1);
}

static HAL_StatusTypeDef CanfdProto_SendFrame(const char *name, uint8_t motor_id, const uint8_t *payload)
{
  FDCAN_TxHeaderTypeDef tx_header = {0};
  HAL_StatusTypeDef status;

  if ((payload == NULL) || (CanfdProto_IsValidMotorId(motor_id) == 0U))
  {
    return HAL_ERROR;
  }

  tx_header.Identifier = motor_id;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_12;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_FD_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0U;

  CanfdProto_LogFrame("CANFD TX", motor_id, payload, CANFD_PROTO_DLC_BYTES);
  log_printf("CANFD TX CMD=%s ID=0x%03lX\n", name, (unsigned long)motor_id);

  status = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, (uint8_t *)payload);
  if (status != HAL_OK)
  {
    log_printf("CANFD TX failed CMD=%s err=%lu\n", name, (unsigned long)HAL_FDCAN_GetError(&hfdcan1));
    return status;
  }

  return CanfdProto_ReadLoopback(name, motor_id, payload);
}

static HAL_StatusTypeDef CanfdProto_ReadLoopback(const char *name, uint8_t motor_id, const uint8_t *expected)
{
  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[CANFD_PROTO_DLC_BYTES] = {0};
  uint32_t start_tick = HAL_GetTick();

  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) == 0U)
  {
    if ((HAL_GetTick() - start_tick) >= CANFD_PROTO_RX_TIMEOUT_MS)
    {
      log_printf("CANFD RX timeout CMD=%s ID=0x%03lX\n", name, (unsigned long)motor_id);
      return HAL_TIMEOUT;
    }
  }

  if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
  {
    log_printf("CANFD RX read failed CMD=%s err=%lu\n", name, (unsigned long)HAL_FDCAN_GetError(&hfdcan1));
    return HAL_ERROR;
  }

  CanfdProto_LogFrame("CANFD RX", rx_header.Identifier, rx_data, CANFD_PROTO_DLC_BYTES);

  if ((rx_header.Identifier == motor_id) &&
      (rx_header.DataLength == FDCAN_DLC_BYTES_12) &&
      (memcmp(rx_data, expected, CANFD_PROTO_DLC_BYTES) == 0))
  {
    log_printf("CANFD LOOPBACK MATCH CMD=%s\n", name);
    return HAL_OK;
  }

  log_printf("CANFD LOOPBACK MISMATCH CMD=%s rx_id=0x%03lX dlc=%lu\n",
             name, (unsigned long)rx_header.Identifier, (unsigned long)rx_header.DataLength);
  return HAL_ERROR;
}

static void CanfdProto_LogFrame(const char *prefix, uint32_t can_id, const uint8_t *data, uint8_t len)
{
  uint8_t i;

  log_printf("%s ID=0x%03lX DLC=%u DATA=", prefix, (unsigned long)can_id, len);
  for (i = 0U; i < len; i++)
  {
    log_printf("%02X", data[i]);
    if ((i + 1U) < len)
    {
      log_printf(" ");
    }
  }
  log_printf("\n");
}

static uint8_t CanfdProto_IsValidMotorId(uint8_t motor_id)
{
  return ((motor_id >= CANFD_PROTO_MOTOR_MIN_ID) && (motor_id <= CANFD_PROTO_MOTOR_MAX_ID)) ? 1U : 0U;
}
