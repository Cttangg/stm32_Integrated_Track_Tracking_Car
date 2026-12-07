#ifndef CAN_BUS_PORT_H
#define CAN_BUS_PORT_H
#include "can_bus.h"
#include "main.h"
int CanBusPort_Check(void);
int CanBusPort_Filter(uint8_t bank, uint16_t id, uint16_t mask, bool enabled);
void CanBus_OnRx(const CanBus_Frame *frame);
void CanBus_OnTx(uint8_t mailbox, bool success);
void CanBus_OnAbort(uint8_t mailbox);
void CanBus_OnError(uint32_t error);
#endif
