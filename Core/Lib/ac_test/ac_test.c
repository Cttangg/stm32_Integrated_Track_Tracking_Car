#include "ac_test.h"
#include "ac_test_config.h"
#include "chassis.h"
#include "grayscale.h"
#include "line_track.h"
#include "main.h"
#include <stddef.h>

static AcTest_Status g_status;
static uint32_t g_start_ms;

static void finish(AcTest_State state)
{
  HeadingHold_Stop();
  Chassis_Stop();
  g_status.state = (uint8_t)state;
}

bool AcTest_Start(int32_t cruise_mmps, int32_t rel_deg)
{
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  if (g_status.state == AC_TEST_RUNNING || !Grayscale_IsAllWhite(line.bitmap) ||
      !Grayscale_IsAllWhite(Grayscale_Read()))
  {
    return false;
  }
  if (!HeadingHold_Start(cruise_mmps, rel_deg))
  {
    return false;
  }
  LineTrack_Stop();
  g_start_ms = HAL_GetTick();
  g_status.elapsed_ms = 0U;
  g_status.bitmap = 0U;
  HeadingHold_GetStatus(&g_status.heading);
  g_status.state = AC_TEST_RUNNING;
  return true;
}

void AcTest_Task(void)
{
  if (g_status.state != AC_TEST_RUNNING)
  {
    return;
  }
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  g_status.bitmap = line.bitmap;
  g_status.elapsed_ms = HAL_GetTick() - g_start_ms;
  /* 复用始终运行的1ms灰度表决，无起步盲区，也不要求全黑才停止。 */
  if (!Grayscale_IsAllWhite(g_status.bitmap))
  {
    finish(AC_TEST_LINE_REACHED);
    return;
  }
  HeadingHold_GetStatus(&g_status.heading);
  if (g_status.heading.state != HEADING_HOLD_RUNNING)
  {
    finish(AC_TEST_FAULT);
  }
  else if (g_status.elapsed_ms >= AC_TEST_TIMEOUT_MS)
  {
    finish(AC_TEST_TIMEOUT);
  }
}

void AcTest_Release(void)
{
  if (g_status.state == AC_TEST_RUNNING)
  {
    g_status.elapsed_ms = HAL_GetTick() - g_start_ms;
    g_status.state = AC_TEST_CANCELLED;
  }
}

void AcTest_GetStatus(AcTest_Status *out)
{
  if (out != NULL)
  {
    *out = g_status;
  }
}
