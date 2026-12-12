#ifndef AC_TEST_CONFIG_H
#define AC_TEST_CONFIG_H

/* 初始车头沿AB朝B。按题图AC方向约为 -atan(80/100)=-38.66度；
 * 现有航向入口使用整数度，先取-39度。前进转向存在横向偏移，不能视为精确到C。 */
#define AC_TEST_REL_DEG (-39)
#define AC_TEST_CRUISE_MMPS 300
#define AC_TEST_TIMEOUT_MS 10000U

#endif
