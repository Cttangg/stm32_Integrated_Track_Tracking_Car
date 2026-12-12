/* 模拟 HAL 中断回调，测试真实 OLED 状态机和端口层；不替代板上时序验证。 */
#include "main.h"
#include "oled.h"
#include "oled_config.h"
#include "oled_port.h"
#include "oled_font.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

I2C_HandleTypeDef hi2c1 = {I2C1, {I2C_ADDRESSINGMODE_7BIT}, HAL_I2C_STATE_READY, 0};
uint32_t test_ipsr, test_primask, test_bus_busy;
static uint32_t now;
static uint8_t irq_enabled[2] = {1, 1};
static uint8_t *pending;
static uint16_t pending_length;
static uint8_t frames[512][129];
static uint16_t lengths[512];
static unsigned frame_count, reset_count;

uint32_t HAL_GetTick(void) { return now; }
void HAL_NVIC_DisableIRQ(int irq) { irq_enabled[irq] = 0; }
void HAL_NVIC_EnableIRQ(int irq) { irq_enabled[irq] = 1; }
void HAL_NVIC_ClearPendingIRQ(int irq) { (void)irq; }
uint32_t NVIC_GetEnableIRQ(int irq) { return irq_enabled[irq]; }
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *handle)
{
  handle->State = HAL_I2C_STATE_READY;
  irq_enabled[0] = irq_enabled[1] = 1;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *handle)
{
  pending = NULL;
  test_bus_busy = 0;
  handle->State = 0;
  reset_count++;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Master_Transmit_IT(I2C_HandleTypeDef *handle, uint16_t address,
                                           uint8_t *data, uint16_t length)
{
  assert(address == 0x78U && data != NULL && length <= 129U && pending == NULL);
  pending = data; /* 保留真实指针，直到回调时才读取，检测过早复用缓冲。 */
  pending_length = length;
  handle->State = 2;
  return HAL_OK;
}

static void complete(void)
{
  assert(pending != NULL && frame_count < 512U);
  memcpy(frames[frame_count], pending, pending_length);
  lengths[frame_count++] = pending_length;
  pending = NULL;
  hi2c1.State = HAL_I2C_STATE_READY;
  HAL_I2C_MasterTxCpltCallback(&hi2c1);
}

static void pump(void)
{
  unsigned budget = 500U;
  while (OLED_IsBusy() && budget-- != 0U)
  {
    now++;
    if (pending != NULL) { complete(); }
    OLED_Task();
  }
  assert(!OLED_IsBusy() && OLED_GetLastError() == OLED_OK);
}

int main(void)
{
  unsigned first;
  uint8_t saved[129];
  char text[] = "A";
  assert(OLED_CLS() == OLED_ERR_NOT_READY);
  assert(OLED_Init() == OLED_OK && OLED_IsBusy() && !OLED_IsReady());
  now = 199U;
  OLED_Task();
  assert(pending == NULL);
  now = 200U;
  OLED_Task();
  assert(pending != NULL);
  memcpy(saved, pending, pending_length);
  assert(OLED_ShowFourLines("x", "y", "z", NULL) == OLED_ERR_BUSY);
  assert(memcmp(saved, pending, pending_length) == 0);
  pump();
  assert(OLED_IsReady() && frame_count == 18U);
  assert(frames[0][0] == 0x00U && frames[0][2] == 0x20U && frames[0][3] == 0x02U);
  assert(frames[0][5] == (OLED_ROTATE_180 ? 0xC0U : 0xC8U));
  assert(frames[0][11] == (OLED_ROTATE_180 ? 0xA0U : 0xA1U));
  for (unsigned i = 0; i < 8; i++)
  {
    assert(lengths[1U + i * 2U] == 4U);
    assert(frames[1U + i * 2U][1] == 0xB0U + i);
    assert(lengths[2U + i * 2U] == 129U && frames[2U + i * 2U][0] == 0x40U);
    for (unsigned j = 1; j < 129U; j++) { assert(frames[2U + i * 2U][j] == 0U); }
  }
  assert(frames[17][1] == 0xAFU);

  /* 输入字符串在请求返回后即可修改；发送中的帧仍归驱动所有。 */
  first = frame_count;
  assert(OLED_ShowString(2, 1, text, 2) == OLED_OK);
  text[0] = 'B';
  OLED_Task();
  memcpy(saved, pending, pending_length);
  OLED_Task();
  assert(memcmp(saved, pending, pending_length) == 0);
  pump();
  assert(frame_count == first + 4U);
  assert(frames[first][1] == 0xB2U && frames[first][2] == 0U);
  assert(frames[first + 2U][1] == 0xB3U);
  assert(memcmp(&frames[first + 1U][1], &F8X16[('A' - ' ') * 16], 8) == 0);

  first = frame_count;
  assert(OLED_ShowChar(8, 21, 'A', 1) == OLED_OK);
  pump();
  assert(lengths[first + 1U] == 7U);
  assert(memcmp(&frames[first + 1U][1], F6x8['A' - ' '], 6U) == 0);
  assert(OLED_ShowChar(9, 1, 'A', 1) == OLED_ERR_PARAM);
  assert(OLED_ShowChar(1, 0, 'A', 2) == OLED_ERR_PARAM);
  assert(OLED_ShowSignedNum(1, 1, INT32_MIN, 10, 1) == OLED_OK);
  pump();
  assert(OLED_ShowFourLines("A", NULL, "\xFF", "0123456789abcdefEXTRA") == OLED_OK);
  pump();

  /* 临时 BUSY 保留请求，数据页被拒绝后重试不能跳过半个字模。 */
  first = frame_count;
  assert(OLED_ShowString(1, 1, "A", 2) == OLED_OK);
  OLED_Task();
  complete();
  test_bus_busy = 1U;
  OLED_Task();
  assert(OLED_IsBusy() && OLED_IsReady() && pending == NULL);
  now += 2U;
  test_bus_busy = 0U;
  pump();
  assert(frame_count == first + 4U);
  assert(memcmp(&frames[first + 1U][1], &F8X16[('A' - ' ') * 16], 8U) == 0);
  assert(memcmp(&frames[first + 3U][1], &F8X16[('A' - ' ') * 16 + 8], 8U) == 0);

  /* 开关屏命令也进入同一个异步状态机。 */
  assert(OLED_OFF() == OLED_OK);
  test_bus_busy = 1U;
  OLED_Task();
  assert(OLED_IsBusy() && pending == NULL);
  test_bus_busy = 0U;
  pump();
  assert(OLED_ON() == OLED_OK);
  pump();

  /* BUSY 持续超过上限时结束任务，不无限重试。 */
  assert(OLED_CLS() == OLED_OK);
  test_bus_busy = 1U;
  OLED_Task();
  now += 20U;
  OLED_Task();
  assert(!OLED_IsBusy() && !OLED_IsReady() && OLED_GetLastError() == OLED_ERR_TIMEOUT);
  test_bus_busy = 0U;
  assert(OLED_Init() == OLED_OK);
  pump();

  /* 禁止 ISR/关中断上下文启动或推进显示事务。 */
  test_ipsr = 1U;
  assert(OLED_CLS() == OLED_ERR_CONTEXT);
  test_ipsr = 0U;
  test_primask = 1U;
  assert(OLED_CLS() == OLED_ERR_CONTEXT);
  test_primask = 0U;

  /* NACK 不继续发送后续页，需显式重新初始化。 */
  assert(OLED_CLS() == OLED_OK);
  OLED_Task();
  first = frame_count;
  pending = NULL;
  hi2c1.State = HAL_I2C_STATE_READY;
  hi2c1.ErrorCode = HAL_I2C_ERROR_AF;
  HAL_I2C_ErrorCallback(&hi2c1);
  OLED_Task();
  assert(!OLED_IsBusy() && !OLED_IsReady());
  assert(OLED_GetLastError() == OLED_ERR_NACK && frame_count == first);
  assert(OLED_Init() == OLED_OK);
  pump();

  /* 回调缺失必须有限超时，取消旧指针，再允许恢复。 */
  assert(OLED_CLS() == OLED_OK);
  OLED_Task();
  now += 21U;
  OLED_Task();
  assert(!OLED_IsBusy() && !OLED_IsReady() && pending == NULL);
  assert(OLED_GetLastError() == OLED_ERR_TIMEOUT && reset_count != 0U);
  assert(OLED_Init() == OLED_OK);
  pump();

  /* 初始化等待支持毫秒计数回绕。 */
  now = UINT32_MAX - 100U;
  assert(OLED_Init() == OLED_OK);
  pump();
  puts("PASS: OLED async frames, buffer ownership, fonts, errors, timeout and tick wrap");
  return 0;
}
