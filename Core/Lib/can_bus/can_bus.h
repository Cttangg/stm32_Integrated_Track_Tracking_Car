#ifndef CAN_BUS_H
#define CAN_BUS_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef enum
{
  CAN_BUS_OK = 0, CAN_BUS_ERR_PARAM = -1, CAN_BUS_ERR_STATE = -2,
  CAN_BUS_ERR_FULL = -3, CAN_BUS_ERR_HARDWARE = -4, CAN_BUS_ERR_CONTEXT = -5
} CanBus_Result;
typedef struct
{
  uint32_t timestamp_ms;
  uint16_t id;
  uint8_t length;
  uint8_t data[8];
} CanBus_Frame;
typedef struct
{
  uint32_t rx_frames, rx_dropped, tx_submitted, tx_completed;
  uint32_t tx_failed, tx_timeouts, tx_aborted, tx_dropped;
  uint32_t error_count, last_error;
  uint8_t tec, rec;
  bool bus_off, error_passive, error_warning, running;
} CanBus_Stats;
/* 前台显式调用；Init 默认接收所有标准数据帧，不会启动 CAN。 */
CanBus_Result CanBus_Init(void);
CanBus_Result CanBus_Start(void);
CanBus_Result CanBus_Stop(void);
/* 仅停止时配置；bank 0～13，mask 对应位为 1 表示必须匹配。
 * Init 的 bank0 为 id=0、mask=0；设窄过滤器前需修改/禁用此全收 bank。
 */
CanBus_Result CanBus_SetFilter(uint8_t bank, uint16_t id, uint16_t mask, bool enabled);
/* 标准数据帧，最多 8 字节；成功仅表示入队，完成状态由统计查询。 */
CanBus_Result CanBus_Send(uint16_t id, const uint8_t *data, uint8_t length);
bool CanBus_Read(CanBus_Frame *out);
void CanBus_Task(void);
void CanBus_GetStats(CanBus_Stats *out);
#ifdef __cplusplus
}
#endif
#endif
