#include "can_bus.h"
#include "can_bus_config.h"
#include "can_bus_port.h"
#include <stddef.h>
#include <string.h>
extern CAN_HandleTypeDef hcan;
#define NOTIFICATIONS (CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_BUSOFF | CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE | CAN_IT_LAST_ERROR_CODE | CAN_IT_ERROR)
_Static_assert(CAN_BUS_RX_QUEUE_SIZE >= 2U && CAN_BUS_RX_QUEUE_SIZE <= 255U &&
               (CAN_BUS_RX_QUEUE_SIZE & (CAN_BUS_RX_QUEUE_SIZE - 1U)) == 0U &&
               CAN_BUS_TX_QUEUE_SIZE >= 2U && CAN_BUS_TX_QUEUE_SIZE <= 255U &&
               (CAN_BUS_TX_QUEUE_SIZE & (CAN_BUS_TX_QUEUE_SIZE - 1U)) == 0U,
               "Invalid CAN queues");
#define CAN_RX_MASK (CAN_BUS_RX_QUEUE_SIZE - 1U)
#define CAN_TX_MASK (CAN_BUS_TX_QUEUE_SIZE - 1U)
static CanBus_Frame g_rx[CAN_BUS_RX_QUEUE_SIZE], g_tx[CAN_BUS_TX_QUEUE_SIZE];
static uint8_t g_rx_head, g_rx_tail, g_tx_head, g_tx_tail;
static struct { uint32_t started; uint8_t state; } g_slots[3];
static CanBus_Stats g_stats;
static volatile bool g_running;
static bool g_initialized;
static bool foreground(void)
{
  return __get_IPSR() == 0U && __get_PRIMASK() == 0U;
}
static uint32_t lock(void)
{
  uint32_t saved = __get_PRIMASK(); __disable_irq(); return saved;
}
CanBus_Result CanBus_Init(void)
{
  if (!foreground())
  {
    return CAN_BUS_ERR_CONTEXT;
  }
  if (g_running)
  {
    return CAN_BUS_ERR_STATE;
  }
  g_initialized = false;
  if (CanBusPort_Check() != 0)
  {
    return CAN_BUS_ERR_HARDWARE;
  }
  for (uint8_t i = 0U; i < 14U; i++)
  {
    if (CanBusPort_Filter(i, 0U, 0U, false) != 0)
    {
      return CAN_BUS_ERR_HARDWARE;
    }
  }
  if (CanBusPort_Filter(0U, 0U, 0U, true) != 0)
  {
    return CAN_BUS_ERR_HARDWARE;
  }
  memset(&g_stats, 0, sizeof(g_stats));
  memset(g_slots, 0, sizeof(g_slots));
  g_rx_head = g_rx_tail = g_tx_head = g_tx_tail = 0U;
  g_initialized = true;
  return CAN_BUS_OK;
}
CanBus_Result CanBus_Start(void)
{
  if (!foreground())
  {
    return CAN_BUS_ERR_CONTEXT;
  }
  if (!g_initialized || g_running)
  {
    return CAN_BUS_ERR_STATE;
  }
  if (HAL_CAN_Start(&hcan) != HAL_OK)
  {
    return CAN_BUS_ERR_HARDWARE;
  }
  g_running = true;
  if (HAL_CAN_ActivateNotification(&hcan, NOTIFICATIONS) != HAL_OK)
  {
    g_running = false;
    (void)HAL_CAN_DeactivateNotification(&hcan, NOTIFICATIONS);
    (void)HAL_CAN_Stop(&hcan);
    return CAN_BUS_ERR_HARDWARE;
  }
  return CAN_BUS_OK;
}
CanBus_Result CanBus_Stop(void)
{
  uint32_t saved;
  if (!foreground())
  {
    return CAN_BUS_ERR_CONTEXT;
  }
  if (!g_initialized)
  {
    return CAN_BUS_ERR_STATE;
  }
  if (!g_running)
  {
    return CAN_BUS_OK;
  }
  saved = lock();
  g_running = false;
  __HAL_CAN_DISABLE_IT(&hcan, NOTIFICATIONS);
  __set_PRIMASK(saved);
  (void)HAL_CAN_AbortTxRequest(&hcan, 7U);
  if (HAL_CAN_Stop(&hcan) != HAL_OK)
  {
    g_initialized = false;
    return CAN_BUS_ERR_HARDWARE;
  }
  saved = lock();
  g_stats.tx_dropped += (uint32_t)((g_tx_head - g_tx_tail) & CAN_TX_MASK);
  for (uint8_t i = 0U; i < 3U; i++)
  {
    if (g_slots[i].state)
    {
      g_stats.tx_dropped++;
    }
  }
  memset(g_slots, 0, sizeof(g_slots));
  g_tx_head = g_tx_tail = g_rx_head = g_rx_tail = 0U;
  __set_PRIMASK(saved);
  /* 清理旧完成标志，避免重启后将旧事务回调关联到新邮箱。 */
  CAN1->TSR = CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2;
  return CAN_BUS_OK;
}
CanBus_Result CanBus_SetFilter(uint8_t bank, uint16_t id, uint16_t mask, bool enabled)
{
  if (!foreground())
  {
    return CAN_BUS_ERR_CONTEXT;
  }
  if (bank >= 14U || id > 0x7FFU || mask > 0x7FFU)
  {
    return CAN_BUS_ERR_PARAM;
  }
  if (!g_initialized || g_running)
  {
    return CAN_BUS_ERR_STATE;
  }
  return CanBusPort_Filter(bank, id, mask, enabled) == 0 ? CAN_BUS_OK : CAN_BUS_ERR_HARDWARE;
}
CanBus_Result CanBus_Send(uint16_t id, const uint8_t *data, uint8_t length)
{
  uint8_t next;
  if (!foreground())
  {
    return CAN_BUS_ERR_CONTEXT;
  }
  if (id > 0x7FFU || length > 8U || (length && data == NULL))
  {
    return CAN_BUS_ERR_PARAM;
  }
  if (!g_running)
  {
    return CAN_BUS_ERR_STATE;
  }
  next = (uint8_t)((g_tx_head + 1U) & CAN_TX_MASK);
  if (next == g_tx_tail)
  {
    return CAN_BUS_ERR_FULL;
  }
  g_tx[g_tx_head].timestamp_ms = 0U;
  g_tx[g_tx_head].id = id;
  g_tx[g_tx_head].length = length;
  if (length)
  {
    memcpy(g_tx[g_tx_head].data, data, length);
  }
  g_tx_head = next;
  return CAN_BUS_OK;
}
bool CanBus_Read(CanBus_Frame *out)
{
  uint32_t saved;
  if (out == NULL)
  {
    return false;
  }
  saved = lock();
  if (g_rx_tail == g_rx_head)
  {
    __set_PRIMASK(saved); return false;
  }
  *out = g_rx[g_rx_tail];
  g_rx_tail = (uint8_t)((g_rx_tail + 1U) & CAN_RX_MASK);
  __set_PRIMASK(saved);
  return true;
}
void CanBus_Task(void)
{
  uint32_t now;
  if (!foreground() || !g_running)
  {
    return;
  }
  now = HAL_GetTick();
  for (uint8_t i = 0U; i < 3U; i++)
  {
    uint32_t saved = lock();
    if (g_slots[i].state != 0U)
    {
      uint32_t rqcp_mask = CAN_TSR_RQCP0 << (i * 8U);
      if (!HAL_CAN_IsTxMessagePending(&hcan, 1U << i))
      {
        /* 硬件邮箱已空且无未决 RQCP 中断（如 Bus-Off 自动恢复或空邮箱 Abort），回收槽位防止永久死锁。 */
        if ((CAN1->TSR & rqcp_mask) == 0U)
        {
          if (g_slots[i].state == 2U)
          {
            g_stats.tx_aborted++;
          }
          else
          {
            g_stats.tx_failed++;
          }
          g_slots[i].state = 0U;
        }
      }
      else if (g_slots[i].state == 1U &&
               (uint32_t)(now - g_slots[i].started) >= CAN_BUS_TX_TIMEOUT_MS)
      {
        if (HAL_CAN_AbortTxRequest(&hcan, 1U << i) == HAL_OK)
        {
          g_slots[i].state = 2U;
          g_stats.tx_timeouts++;
        }
      }
    }
    __set_PRIMASK(saved);
  }
  if ((CAN1->ESR & CAN_ESR_BOFF) != 0U)
  {
    return;
  }
  /* 每次最多填充三个邮箱，实际完成由 IRQ 回调确认。 */
  for (uint8_t budget = 0U; budget < 3U && g_tx_head != g_tx_tail; budget++)
  {
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox = 0U, saved;
    uint8_t index;
    header.StdId = g_tx[g_tx_tail].id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = g_tx[g_tx_tail].length;
    saved = lock();
    /* 未收到终态回调的槽不重用，即使其硬件 TME 已置位。 */
    for (index = 0U; index < 3U; index++)
    {
      if (g_slots[index].state && !HAL_CAN_IsTxMessagePending(&hcan, 1U << index))
      {
        break;
      }
    }
    if (index != 3U || HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U)
    {
      __set_PRIMASK(saved);
      break;
    }
    if (HAL_CAN_AddTxMessage(&hcan, &header, g_tx[g_tx_tail].data, &mailbox) != HAL_OK)
    {
      __set_PRIMASK(saved);
      break;
    }
    index = mailbox == CAN_TX_MAILBOX0 ? 0U : (mailbox == CAN_TX_MAILBOX1 ? 1U : 2U);
    g_slots[index].started = now;
    g_slots[index].state = 1U;
    g_stats.tx_submitted++;
    g_tx_tail = (uint8_t)((g_tx_tail + 1U) & CAN_TX_MASK);
    __set_PRIMASK(saved);
  }
}
void CanBus_OnRx(const CanBus_Frame *frame)
{
  uint8_t next;
  if (!g_running)
  {
    return;
  }
  next = (uint8_t)((g_rx_head + 1U) & CAN_RX_MASK);
  if (next == g_rx_tail)
  {
    g_stats.rx_dropped++; return;
  }
  g_rx[g_rx_head] = *frame;
  __DMB();
  g_rx_head = next;
  g_stats.rx_frames++;
}
void CanBus_OnTx(uint8_t mailbox, bool success)
{
  if (!g_running || mailbox >= 3U || !g_slots[mailbox].state)
  {
    return;
  }
  g_slots[mailbox].state = 0U;
  if (success)
  {
    g_stats.tx_completed++;
  }
  else
  {
    g_stats.tx_failed++;
  }
}
void CanBus_OnAbort(uint8_t mailbox)
{
  if (!g_running || mailbox >= 3U || !g_slots[mailbox].state)
  {
    return;
  }
  g_slots[mailbox].state = 0U;
  g_stats.tx_aborted++;
}
void CanBus_OnError(uint32_t error)
{
  if (!g_running)
  {
    return;
  }
  g_stats.last_error = error;
  g_stats.error_count++;
  for (uint8_t i = 0U; i < 3U; i++)
  {
    uint32_t failures = (HAL_CAN_ERROR_TX_ALST0 | HAL_CAN_ERROR_TX_TERR0) << (i * 2U);
    if ((error & failures) && !HAL_CAN_IsTxMessagePending(&hcan, 1U << i))
    {
      CanBus_OnTx(i, false);
    }
  }
}
void CanBus_GetStats(CanBus_Stats *out)
{
  uint32_t saved, esr;
  if (out == NULL)
  {
    return;
  }
  saved = lock();
  *out = g_stats;
  esr = hcan.Instance == CAN1 ? CAN1->ESR : 0U;
  out->running = g_running;
  out->tec = (uint8_t)(esr >> 16U);
  out->rec = (uint8_t)(esr >> 24U);
  out->bus_off = (esr & CAN_ESR_BOFF) != 0U;
  out->error_passive = (esr & CAN_ESR_EPVF) != 0U;
  out->error_warning = (esr & CAN_ESR_EWGF) != 0U;
  __set_PRIMASK(saved);
}
