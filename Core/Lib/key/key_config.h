#ifndef KEY_CONFIG_H
#define KEY_CONFIG_H

/* bit0～bit3 对应 KEY1～KEY4：0 表示低电平有效（默认内部上拉），1 表示高电平有效。 */
#define KEY_ACTIVE_HIGH_MASK 0x00U
#define KEY_DEBOUNCE_MS      20U
#define KEY_EVENT_QUEUE_SIZE 8U

#endif
