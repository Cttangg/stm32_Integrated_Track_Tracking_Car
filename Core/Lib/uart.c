/**
 ******************************************************************************
 * @file    uart.c
 * @brief   STM32 调试串口实现 — DMA 循环接收块搬运 + TX 环形连续段零拷贝发送
 ******************************************************************************
 */
#include "uart.h"
#include <string.h>

extern UART_HandleTypeDef huart1;

#define UART_RX_DMA_SIZE    64U
#define UART_RX_RING_SIZE   256U
#define UART_RX_RING_MASK   (UART_RX_RING_SIZE - 1U)
#define UART_TX_RING_SIZE   1024U
#define UART_TX_RING_MASK   (UART_TX_RING_SIZE - 1U)
#define UART_FRAME_MAX      2U
#define UART_RX_TASK_BUDGET 128U

_Static_assert((UART_RX_DMA_SIZE & (UART_RX_DMA_SIZE - 1U)) == 0U, "DMA size must be power of 2");
_Static_assert((UART_RX_RING_SIZE & UART_RX_RING_MASK) == 0U, "RX ring size must be power of 2");
_Static_assert((UART_TX_RING_SIZE & UART_TX_RING_MASK) == 0U, "TX ring size must be power of 2");

typedef struct
{
  uint8_t rx_dma_buf[UART_RX_DMA_SIZE];
  uint8_t rx_buf[UART_RX_RING_SIZE];
  uint8_t tx_buf[UART_TX_RING_SIZE];
  uint8_t frame_buf[UART_FRAME_BUF_SIZE];

  volatile uint16_t rx_write;
  volatile uint16_t rx_read;
  volatile uint16_t rx_last_pos;
  volatile uint16_t tx_write;
  volatile uint16_t tx_read;
  volatile uint16_t tx_dma_len;

  uint16_t frame_idx;
  uint16_t rx_rearm_attempts;
  uint32_t rx_rearm_at_ms;
  uint32_t tx_retry_at_ms;

  UART_Frame *frame_list;
  UART_Frame frame_pool[UART_FRAME_MAX];
  UART_Stats stats;

  uint8_t opened;
  uint8_t frame_used;
  volatile uint8_t tx_busy;
  volatile uint8_t tx_recover_pending;
  volatile uint8_t rx_rearm_pending;
  volatile uint8_t rx_at_boundary;
} UART_Instance;

static UART_Instance g_uart;

static inline uint16_t ring_avail(uint16_t write, uint16_t read, uint16_t mask)
{
  __DMB();
  return (uint16_t)((write - read) & mask);
}

static uint16_t rx_ring_write_isr(const uint8_t *src, uint16_t len)
{
  uint16_t w = g_uart.rx_write;
  uint16_t r = g_uart.rx_read;
  uint16_t free_space = (uint16_t)(UART_RX_RING_MASK - ((w - r) & UART_RX_RING_MASK));
  uint16_t first;

  if (len > free_space)
  {
    len = free_space;
    g_uart.stats.rx_overflow++;
  }
  if (len == 0U)
  {
    return 0U;
  }

  first = (uint16_t)(UART_RX_RING_SIZE - w);
  if (len <= first)
  {
    memcpy(&g_uart.rx_buf[w], src, len);
  }
  else
  {
    memcpy(&g_uart.rx_buf[w], src, first);
    memcpy(g_uart.rx_buf, src + first, (uint16_t)(len - first));
  }
  __DMB();
  g_uart.rx_write = (uint16_t)((w + len) & UART_RX_RING_MASK);
  g_uart.stats.rx_bytes += len;
  return len;
}

/* 仅在主循环调用：直接以 TX 环形缓冲物理连续段启动 DMA，零二次拷贝 */
static void tx_kick(void)
{
  uint16_t r, w, contig;

  if (!g_uart.opened || g_uart.tx_busy)
  {
    return;
  }
  if (g_uart.tx_retry_at_ms != 0U &&
      (int32_t)(HAL_GetTick() - g_uart.tx_retry_at_ms) < 0)
  {
    return;
  }

  r = g_uart.tx_read;
  w = g_uart.tx_write;
  __DMB();
  if (r == w)
  {
    return;
  }

  contig = (w > r) ? (uint16_t)(w - r) : (uint16_t)(UART_TX_RING_SIZE - r);
  g_uart.tx_dma_len = contig;
  g_uart.tx_busy = 1U;
  __DMB();

  if (HAL_UART_Transmit_DMA(&huart1, &g_uart.tx_buf[r], contig) != HAL_OK)
  {
    g_uart.tx_dma_len = 0U;
    g_uart.tx_busy = 0U;
    g_uart.tx_retry_at_ms = HAL_GetTick() + 1U;
    return;
  }
  g_uart.tx_retry_at_ms = 0U;
}

static void frame_feed(uint8_t byte)
{
  UART_Frame *f;

  if (g_uart.frame_idx < UART_FRAME_BUF_SIZE)
  {
    g_uart.frame_buf[g_uart.frame_idx++] = byte;
  }
  else
  {
    g_uart.frame_idx = 0U;
    return;
  }

  for (f = g_uart.frame_list; f != NULL; f = f->next)
  {
    uint8_t hl = f->header_len;

    if (hl == 0U)
    {
      if (f->callback != NULL)
      {
        f->callback(UART_P1, &byte, 1U);
      }
      continue;
    }
    if (hl > 4U || g_uart.frame_idx < hl)
    {
      continue;
    }

    if (f->state == 0U)
    {
      uint16_t s = (uint16_t)(g_uart.frame_idx - hl);
      if (memcmp(&g_uart.frame_buf[s], f->header, hl) != 0)
      {
        continue;
      }
      if (s > 0U)
      {
        memmove(g_uart.frame_buf, &g_uart.frame_buf[s], hl);
        g_uart.frame_idx = hl;
      }
      f->state = 1U;
      f->last_tick = HAL_GetTick();
    }

    if (f->state == 1U)
    {
      uint16_t el;
      if (f->get_length != NULL)
      {
        uint16_t need = (uint16_t)f->length_offset + f->length_size;
        if (f->length_size == 0U || g_uart.frame_idx < need)
        {
          continue;
        }
        el = f->get_length(g_uart.frame_buf);
      }
      else
      {
        el = hl;
      }
      if (el == 0U || el > f->max_len || el < hl)
      {
        f->state = 0U;
        continue;
      }
      f->expected_len = el;
      f->state = 2U;
    }

    if (f->state == 2U && g_uart.frame_idx >= f->expected_len)
    {
      uint8_t ok = (f->check != NULL) ? f->check(g_uart.frame_buf, f->expected_len) : 1U;
      if (ok && f->callback != NULL)
      {
        f->callback(UART_P1, g_uart.frame_buf, f->expected_len);
      }
      f->state = 0U;
    }
  }

  if (g_uart.frame_idx >= UART_FRAME_BUF_SIZE)
  {
    g_uart.frame_idx = 0U;
  }
}

void UART_Init(void)
{
  memset(&g_uart, 0, sizeof(g_uart));
}

UART_Status UART_Open(UART_Port port)
{
  if (port != UART_P1)
  {
    return UART_ERR_PARAM;
  }
  if (g_uart.opened)
  {
    return UART_ERR_BUSY;
  }

  memset(&g_uart, 0, sizeof(g_uart));
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g_uart.rx_dma_buf, UART_RX_DMA_SIZE) != HAL_OK)
  {
    return UART_ERR_BUSY;
  }

  g_uart.opened = 1U;
  return UART_OK;
}

UART_Status UART_Close(UART_Port port)
{
  if (port != UART_P1)
  {
    return UART_ERR_PARAM;
  }
  if (!g_uart.opened)
  {
    return UART_ERR_NOTOPEN;
  }
  (void)HAL_UART_Abort(&huart1);
  g_uart.opened = 0U;
  g_uart.tx_busy = 0U;
  g_uart.tx_dma_len = 0U;
  g_uart.rx_rearm_pending = 0U;
  g_uart.rx_write = g_uart.rx_read = 0U;
  g_uart.tx_write = g_uart.tx_read = 0U;
  return UART_OK;
}

UART_Status UART_Send(UART_Port port, const uint8_t *data, uint16_t len, uint16_t *written)
{
  uint16_t w, r, free_space, count, first;

  if (port != UART_P1 || data == NULL || len == 0U)
  {
    return UART_ERR_PARAM;
  }
  if (!g_uart.opened)
  {
    return UART_ERR_NOTOPEN;
  }

  w = g_uart.tx_write;
  r = g_uart.tx_read;
  __DMB();
  free_space = (uint16_t)(UART_TX_RING_MASK - ((w - r) & UART_TX_RING_MASK));
  count = (len > free_space) ? free_space : len;
  if (count < len)
  {
    g_uart.stats.tx_overflow++;
  }

  if (count > 0U)
  {
    first = (uint16_t)(UART_TX_RING_SIZE - w);
    if (count <= first)
    {
      memcpy(&g_uart.tx_buf[w], data, count);
    }
    else
    {
      memcpy(&g_uart.tx_buf[w], data, first);
      memcpy(g_uart.tx_buf, data + first, (uint16_t)(count - first));
    }
    __DMB();
    g_uart.tx_write = (uint16_t)((w + count) & UART_TX_RING_MASK);
  }

  if (written != NULL)
  {
    *written = count;
  }
  tx_kick();
  return (count == len) ? UART_OK : UART_ERR_FULL;
}

uint8_t UART_IsSending(UART_Port port)
{
  if (port != UART_P1 || !g_uart.opened)
  {
    return 0U;
  }
  return (uint8_t)(g_uart.tx_busy ||
                   ring_avail(g_uart.tx_write, g_uart.tx_read, UART_TX_RING_MASK) > 0U);
}

uint16_t UART_Available(UART_Port port)
{
  if (port != UART_P1 || !g_uart.opened)
  {
    return 0U;
  }
  return ring_avail(g_uart.rx_write, g_uart.rx_read, UART_RX_RING_MASK);
}

uint16_t UART_Read(UART_Port port, uint8_t *buf, uint16_t max_len)
{
  uint16_t r, avail, count, first;

  if (port != UART_P1 || !g_uart.opened || buf == NULL || max_len == 0U)
  {
    return 0U;
  }

  r = g_uart.rx_read;
  avail = ring_avail(g_uart.rx_write, r, UART_RX_RING_MASK);
  count = (avail < max_len) ? avail : max_len;
  if (count == 0U)
  {
    return 0U;
  }

  first = (uint16_t)(UART_RX_RING_SIZE - r);
  if (count <= first)
  {
    memcpy(buf, &g_uart.rx_buf[r], count);
  }
  else
  {
    memcpy(buf, &g_uart.rx_buf[r], first);
    memcpy(buf + first, g_uart.rx_buf, (uint16_t)(count - first));
  }
  __DMB();
  g_uart.rx_read = (uint16_t)((r + count) & UART_RX_RING_MASK);
  return count;
}

UART_Status UART_RegisterFrame(UART_Port port, UART_Frame *frame)
{
  UART_Frame *slot;

  if (port != UART_P1 || frame == NULL)
  {
    return UART_ERR_PARAM;
  }
  if (!g_uart.opened)
  {
    return UART_ERR_NOTOPEN;
  }
  if (frame->header_len > 4U || frame->max_len > UART_FRAME_BUF_SIZE)
  {
    return UART_ERR_PARAM;
  }
  if (frame->header_len != 0U && frame->max_len < frame->header_len)
  {
    return UART_ERR_PARAM;
  }
  if (frame->get_length != NULL)
  {
    uint16_t need = (uint16_t)frame->length_offset + frame->length_size;
    if (frame->length_size == 0U || frame->length_size > 4U ||
        need > UART_FRAME_BUF_SIZE || need > frame->max_len)
    {
      return UART_ERR_PARAM;
    }
  }
  if (g_uart.frame_used >= UART_FRAME_MAX)
  {
    return UART_ERR_BUSY;
  }

  slot = &g_uart.frame_pool[g_uart.frame_used++];
  *slot = *frame;
  if (slot->timeout_ms == 0U)
  {
    slot->timeout_ms = 100U;
  }
  slot->state = 0U;
  slot->expected_len = 0U;
  slot->next = g_uart.frame_list;
  g_uart.frame_list = slot;
  return UART_OK;
}

void UART_Task(void)
{
  uint32_t now;
  UART_Frame *f;

  if (!g_uart.opened)
  {
    return;
  }

  now = HAL_GetTick();

  /* 仅当已注册帧协议时才消费 RX 环形缓冲，保留无协议场景下 UART_Read 的可用性 */
  if (g_uart.frame_list != NULL)
  {
    uint16_t r = g_uart.rx_read;
    uint16_t avail = ring_avail(g_uart.rx_write, r, UART_RX_RING_MASK);
    uint16_t budget = (avail > UART_RX_TASK_BUDGET) ? UART_RX_TASK_BUDGET : avail;

    if (budget > 0U)
    {
      for (uint16_t i = 0U; i < budget; i++)
      {
        frame_feed(g_uart.rx_buf[(r + i) & UART_RX_RING_MASK]);
      }
      __DMB();
      g_uart.rx_read = (uint16_t)((r + budget) & UART_RX_RING_MASK);
    }

    for (f = g_uart.frame_list; f != NULL; f = f->next)
    {
      if (f->state != 0U && (uint32_t)(now - f->last_tick) > f->timeout_ms)
      {
        f->state = 0U;
      }
    }
  }

  if (g_uart.tx_recover_pending)
  {
    if (HAL_UART_AbortTransmit(&huart1) == HAL_OK)
    {
      g_uart.tx_read = (uint16_t)((g_uart.tx_read + g_uart.tx_dma_len) & UART_TX_RING_MASK);
      g_uart.tx_dma_len = 0U;
      g_uart.tx_busy = 0U;
      g_uart.tx_recover_pending = 0U;
      g_uart.tx_retry_at_ms = 0U;
    }
  }

  if (g_uart.rx_rearm_pending && (int32_t)(now - g_uart.rx_rearm_at_ms) >= 0)
  {
    HAL_StatusTypeDef st = HAL_ERROR;
    if (HAL_UART_AbortReceive(&huart1) == HAL_OK)
    {
      uint32_t primask = __get_PRIMASK();
      __disable_irq();
      st = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g_uart.rx_dma_buf, UART_RX_DMA_SIZE);
      if (st == HAL_OK)
      {
        g_uart.rx_last_pos = 0U;
        g_uart.rx_at_boundary = 0U;
      }
      __set_PRIMASK(primask);
    }
    if (st == HAL_OK)
    {
      g_uart.rx_rearm_pending = 0U;
      g_uart.rx_rearm_attempts = 0U;
      g_uart.rx_rearm_at_ms = 0U;
    }
    else
    {
      if (g_uart.rx_rearm_attempts < 0xFFFFU)
      {
        g_uart.rx_rearm_attempts++;
      }
      g_uart.rx_rearm_at_ms = now + ((g_uart.rx_rearm_attempts > 5U) ? 50U : 2U);
    }
  }

  tx_kick();
}

const UART_Stats *UART_GetStats(UART_Port port)
{
  if (port != UART_P1)
  {
    return NULL;
  }
  return &g_uart.stats;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  uint16_t lpos, ndtr, live;

  (void)Size;
  if (huart != &huart1 || !g_uart.opened || huart->hdmarx == NULL)
  {
    return;
  }

  lpos = g_uart.rx_last_pos;
  ndtr = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
  live = (uint16_t)((UART_RX_DMA_SIZE - ndtr) & (UART_RX_DMA_SIZE - 1U));

  if (live == lpos)
  {
    if (huart->RxEventType == HAL_UART_RXEVENT_TC && live == 0U && !g_uart.rx_at_boundary)
    {
      (void)rx_ring_write_isr(g_uart.rx_dma_buf, UART_RX_DMA_SIZE);
      g_uart.rx_at_boundary = 1U;
    }
    return;
  }

  if (live > lpos)
  {
    (void)rx_ring_write_isr(&g_uart.rx_dma_buf[lpos], (uint16_t)(live - lpos));
  }
  else
  {
    (void)rx_ring_write_isr(&g_uart.rx_dma_buf[lpos], (uint16_t)(UART_RX_DMA_SIZE - lpos));
    if (live > 0U)
    {
      (void)rx_ring_write_isr(g_uart.rx_dma_buf, live);
    }
  }
  g_uart.rx_last_pos = live;
  g_uart.rx_at_boundary = (uint8_t)(live == 0U);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  uint16_t done;

  if (huart != &huart1 || !g_uart.opened)
  {
    return;
  }
  done = g_uart.tx_dma_len;
  g_uart.tx_read = (uint16_t)((g_uart.tx_read + done) & UART_TX_RING_MASK);
  g_uart.stats.tx_bytes += done;
  g_uart.tx_dma_len = 0U;
  __DMB();
  g_uart.tx_busy = 0U;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  uint32_t err;
  uint8_t dma_err, rx_active, tx_active;

  if (huart != &huart1)
  {
    return;
  }

  err = huart->ErrorCode;
  g_uart.stats.uart_errors++;
  if (!g_uart.opened)
  {
    return;
  }

  dma_err = (uint8_t)((err & HAL_UART_ERROR_DMA) != 0U);
  rx_active = (uint8_t)((!dma_err) &&
                        (huart->RxState == HAL_UART_STATE_BUSY_RX ||
                         huart->RxState == HAL_UART_STATE_BUSY_TX_RX) &&
                        (huart->Instance->CR3 & USART_CR3_DMAR) != 0U &&
                        huart->hdmarx != NULL &&
                        huart->hdmarx->State == HAL_DMA_STATE_BUSY);
  tx_active = (uint8_t)((!dma_err) &&
                        (huart->gState == HAL_UART_STATE_BUSY_TX ||
                         huart->gState == HAL_UART_STATE_BUSY_TX_RX) &&
                        ((((huart->Instance->CR3 & USART_CR3_DMAT) != 0U) &&
                          huart->hdmatx != NULL &&
                          huart->hdmatx->State == HAL_DMA_STATE_BUSY) ||
                         ((huart->Instance->CR1 & USART_CR1_TCIE) != 0U)));

  if (!rx_active)
  {
    if (!g_uart.rx_rearm_pending)
    {
      g_uart.rx_rearm_attempts = 0U;
    }
    g_uart.rx_rearm_pending = 1U;
    g_uart.rx_rearm_at_ms = HAL_GetTick() + 2U;
  }

  if (!tx_active && (g_uart.tx_busy || g_uart.tx_dma_len != 0U))
  {
    g_uart.tx_recover_pending = 1U;
  }
}
