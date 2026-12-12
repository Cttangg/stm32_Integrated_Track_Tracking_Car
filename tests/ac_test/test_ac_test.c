#include "ac_test.h"
#include "ac_test_config.h"
#include "heading_hold.h"
#include "line_track.h"
#include "imu_attitude.h"
#include "icm45686.h"
#include "motor.h"
#include "debug_serial.h"
#include "uart.h"
#include "key.h"
#include "indicator.h"
#include "display.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t now;
static uint8_t gray;
static ImuAttitude_Sample attitude;
static int32_t targets[2];
static unsigned stops;
static const char *rx;
static char tx[4096];
static size_t tx_length;
static bool key_pending;
static unsigned displayed_task;

uint32_t HAL_GetTick(void) { return now; }
uint8_t Grayscale_Read(void) { return gray; }
bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  *out = attitude;
  return attitude.valid;
}
Motor_Result Motor_SetSpeed(Motor_Id id, int32_t value)
{
  if (value < -100000 || value > 100000) return MOTOR_ERR_PARAM;
  targets[id] = value;
  return MOTOR_OK;
}
void Motor_StopAll(void) { targets[0] = targets[1] = 0; ++stops; }
Motor_Result Motor_SetOutput(Motor_Id id, int16_t value)
{
  targets[id] = value;
  return MOTOR_OK;
}
Motor_Result Motor_SetSpeedGains(Motor_Id id, int32_t p, int32_t i)
{
  (void)id; (void)p; (void)i;
  return MOTOR_OK;
}
Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *out)
{
  memset(out, 0, sizeof(*out));
  out->target_milli = targets[id];
  return MOTOR_OK;
}
int16_t Motor_GetOutput(Motor_Id id) { (void)id; return 0; }
int8_t Motor_GetDirection(Motor_Id id) { (void)id; return 1; }
bool Key_ReadEvent(Key_Event *out)
{
  if (!key_pending) return false;
  key_pending = false;
  out->key = KEY_ID_3;
  out->type = KEY_EVENT_PRESSED;
  return true;
}
void Display_OnKeyPressed(Key_Id key) { displayed_task = (unsigned)key + 1U; }
void LED_Set(bool enabled) { (void)enabled; }
void Buzzer_Set(bool enabled) { (void)enabled; }
Icm45686_Result Icm45686_GetLatest(Icm45686_Sample *out)
{
  (void)out;
  return ICM45686_NO_DATA;
}
uint16_t UART_Read(UART_Port port, uint8_t *out, uint16_t capacity)
{
  (void)port;
  if (rx == NULL) return 0U;
  size_t count = strlen(rx);
  if (count > capacity) count = capacity;
  memcpy(out, rx, count);
  rx += count;
  return (uint16_t)count;
}
UART_Status UART_Send(UART_Port port, const uint8_t *data, uint16_t length, uint16_t *written)
{
  (void)port;
  assert(tx_length + length < sizeof(tx));
  memcpy(tx + tx_length, data, length);
  tx_length += length;
  tx[tx_length] = '\0';
  *written = length;
  return UART_OK;
}

static AcTest_Status status(void)
{
  AcTest_Status out;
  AcTest_GetStatus(&out);
  return out;
}
static void step(uint8_t bits)
{
  ++now;
  gray = bits;
  attitude.timestamp_ms = now;
  LineTrack_Tick1ms();
  AcTest_Task();
  LineTrack_Task();
  HeadingHold_Task();
}
static void reset(void)
{
  AcTest_Release();
  HeadingHold_Stop();
  LineTrack_Stop();
  memset(&attitude, 0, sizeof(attitude));
  attitude.valid = attitude.calibrated = attitude.heading_continuous = true;
  attitude.yaw_rate_valid = true;
  attitude.yaw_deg = 10.0f;
  for (unsigned i = 0U; i < 3U; ++i) step(0U);
  targets[0] = targets[1] = 0;
  stops = 0U;
  tx_length = 0U;
  rx = NULL;
  DebugSerial_Init();
}
static void command(const char *text)
{
  rx = text;
  do { DebugSerial_Task(); } while (*rx != '\0');
  rx = NULL;
}

static void test_start_and_capture(void)
{
  reset();
  attitude.calibrated = false;
  assert(!AcTest_Start(300, -39));
  assert(targets[0] == 0 && targets[1] == 0);
  attitude.calibrated = true;
  gray = 1U;
  assert(!AcTest_Start(300, -39));
  gray = 0U;
  assert(!AcTest_Start(199, -39));
  assert(AcTest_Start(300, -39));
  assert(!AcTest_Start(300, -39));
  assert(status().heading.error_01deg == -390);
  for (unsigned i = 0U; i < 5U; ++i) step(0U);
  assert(targets[0] > targets[1]); /* 右转：左轮快。 */
  attitude.yaw_deg = -29.0f; /* 相对初始10度右转39度。 */
  for (unsigned i = 0U; i < 5U; ++i) step(0U);
  assert(status().state == AC_TEST_RUNNING);
  step(0U); /* 状态快照读取上一拍航向结果。 */
  assert(status().heading.error_01deg == 0);
  step(1U);
  assert(status().state == AC_TEST_RUNNING); /* 单拍反光毛刺不停车。 */
  step(0U);
  step(0U);
  step(0x80U);
  step(0x80U);
  assert(status().state == AC_TEST_LINE_REACHED);
  assert(status().bitmap == 0x80U && stops == 1U);
  assert(targets[0] == 0 && targets[1] == 0);
  uint32_t frozen = status().elapsed_ms;
  for (unsigned i = 0U; i < 20U; ++i) step(0U);
  assert(status().elapsed_ms == frozen && targets[0] == 0 && targets[1] == 0);
}

static void test_timeout_fault_and_wrap(void)
{
  reset();
  now = UINT32_MAX - 100U;
  attitude.timestamp_ms = now;
  assert(AcTest_Start(300, -39));
  now += AC_TEST_TIMEOUT_MS;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && stops == 1U);
  assert(status().elapsed_ms == AC_TEST_TIMEOUT_MS);
  reset();
  assert(AcTest_Start(300, -39));
  attitude.heading_continuous = false;
  for (unsigned i = 0U; i < 6U; ++i) step(0U);
  assert(status().state == AC_TEST_FAULT);
  assert(targets[0] == 0 && targets[1] == 0);
}

static void test_serial_and_control_ownership(void)
{
  reset();
  command("ac\n");
  assert(status().state == AC_TEST_RUNNING);
  assert(status().heading.base_mmps == AC_TEST_CRUISE_MMPS);
  command("go 100\n");
  command("head 100\n");
  command("speed 1 100001\n");
  assert(status().state == AC_TEST_RUNNING);
  command("head 400 10\n");
  assert(status().state == AC_TEST_CANCELLED);
  step(0U);
  assert(targets[0] > 0 && targets[1] > 0);
  command("stop\n");
  command("ac 300 -39\n");
  assert(status().state == AC_TEST_RUNNING);
  command("scope 5\n");
  key_pending = true;
  DebugSerial_Task();
  assert(displayed_task == 3U);
  assert(strstr(tx, "key id=3 pressed\n") != NULL);
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  DebugSerial_Task();
  assert(strstr(tx, "fw:") != NULL);
  unsigned commas = 0U;
  for (const char *p = strstr(tx, "fw:"); *p != '\n'; ++p) commas += *p == ',';
  assert(commas == 6U); /* 固定7字段。 */
  command("stop\n");
  assert(status().state == AC_TEST_CANCELLED);
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  assert(targets[0] == 0 && targets[1] == 0);
  command("ac 300 -39\n");
  command("go 300\n");
  assert(status().state == AC_TEST_CANCELLED);
  command("stop\n");
  command("ac 300 -39\n");
  command("speed 1 5000\n");
  assert(status().state == AC_TEST_CANCELLED);
  step(0U);
  assert(targets[0] == 5000);
  command("stop\n");
  command("ac 300 -39\n");
  command("motor 1 100\n");
  assert(status().state == AC_TEST_CANCELLED);
  step(0U);
  assert(targets[0] == 100);
}

int main(void)
{
  test_start_and_capture();
  test_timeout_fault_and_wrap();
  test_serial_and_control_ownership();
  puts("AC capture and serial integration tests passed");
  return 0;
}
