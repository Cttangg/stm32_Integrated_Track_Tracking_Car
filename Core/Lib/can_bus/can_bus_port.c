#include "can_bus_port.h"
#include "can_bus_config.h"
#include <string.h>
extern CAN_HandleTypeDef hcan;
int CanBusPort_Check(void)
{
  uint32_t btr, divisor;
  if (hcan.Instance != CAN1 || HAL_CAN_GetState(&hcan) != HAL_CAN_STATE_READY)
  {
    return -1;
  }
  btr = CAN1->BTR;
  divisor = ((btr & CAN_BTR_BRP) + 1U) *
      (3U + ((btr & CAN_BTR_TS1) >> 16U) + ((btr & CAN_BTR_TS2) >> 20U));
  return HAL_RCC_GetPCLK1Freq() == divisor * CAN_BUS_BITRATE &&
      hcan.Init.Mode == CAN_MODE_NORMAL && hcan.Init.AutoBusOff == ENABLE &&
      hcan.Init.AutoRetransmission == ENABLE ? 0 : -1;
}
int CanBusPort_Filter(uint8_t bank, uint16_t id, uint16_t mask, bool enabled)
{
  CAN_FilterTypeDef f = {0};
  f.FilterBank = bank;
  f.FilterMode = CAN_FILTERMODE_IDMASK;
  f.FilterScale = CAN_FILTERSCALE_32BIT;
  f.FilterIdHigh = (uint32_t)id << 5U;
  f.FilterMaskIdHigh = (uint32_t)mask << 5U;
  /* IDE=0、RTR=0：明确排除扩展帧及远程帧。 */
  f.FilterMaskIdLow = 6U;
  f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  f.FilterActivation = enabled ? ENABLE : DISABLE;
  return HAL_CAN_ConfigFilter(&hcan, &f) == HAL_OK ? 0 : -1;
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  if (can != &hcan)
  {
    return;
  }
  /* 每次最多取硬件 FIFO 深度，避免连续流量长时间占用中断。 */
  for (uint8_t n = 0U; n < 3U && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0); n++)
  {
    CAN_RxHeaderTypeDef h;
    CanBus_Frame f = {0};
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &h, f.data) != HAL_OK)
    {
      break;
    }
    if (h.IDE != CAN_ID_STD || h.RTR != CAN_RTR_DATA || h.DLC > 8U)
    {
      continue;
    }
    f.id = (uint16_t)h.StdId;
    f.length = (uint8_t)h.DLC;
    f.timestamp_ms = HAL_GetTick();
    CanBus_OnRx(&f);
  }
}
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *can) { if (can == &hcan) { CanBus_OnTx(0U, true); } }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *can) { if (can == &hcan) { CanBus_OnTx(1U, true); } }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *can) { if (can == &hcan) { CanBus_OnTx(2U, true); } }
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *can) { if (can == &hcan) { CanBus_OnAbort(0U); } }
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *can) { if (can == &hcan) { CanBus_OnAbort(1U); } }
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *can) { if (can == &hcan) { CanBus_OnAbort(2U); } }
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can)
{
  if (can == &hcan)
  {
    CanBus_OnError(HAL_CAN_GetError(can));
    (void)HAL_CAN_ResetError(can);
  }
}
