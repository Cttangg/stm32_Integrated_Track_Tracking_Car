# Repository Guidelines

## 工程与版本边界

本工程为 STM32F103C8T6（Cortex-M3）双电机循迹小车，使用 C11、STM32Cube HAL 和 CMake。本目录 `D:\stm32project\stm32_Integrated_Track_Tracking_Car` 有独立 `.git/`，默认分支 `main`；目前未配置远程。操作前确认 `git rev-parse --show-toplevel`，避免操作父仓库或其他工程。

父级指南中的 F407 内存布局、Bootloader 地址和历史绝对路径不能直接套用于本工程；以本工程 `.ioc`、链接配置和实际硬件为依据。

## 目录组织与模块职责

参考父目录 `stm32_CAN_UPPERMACHINE_f407ver/` 的组织方式，逐步建立以下布局；规划目录不代表功能已经实现。

- `Core/Src/`、`Core/Inc/`：CubeMX 初始化、系统及中断代码，保留必要的应用接入调用。
- `Core/Lib/uart.c/.h`：已从参考上位机工程迁移的调试串口库，仅注册 USART1；RX DMA 循环、TX DMA 普通模式，主循环调用 `UART_Task()`，帧回调在主循环执行。
- `Core/Lib/motor/`：两路 PWM、方向及正交编码器。
- `Core/Lib/grayscale/`：已封装八路灰度读取、逐通道翻转和全黑/全白判断，无额外初始化或采样缓冲。
- `Core/Lib/key/`、`indicator/`：规划的按键、LED 与蜂鸣器模块。
- `Core/Lib/oled/`：已接入异步 I2C 中断 OLED 驱动，主循环运行 `OLED_Task()`；一次一个请求，BUSY 时重试。沿用 TI 的 128×64、0x3C 默认配置，详见 `docs/OLED_I2C中断迁移.md`。
- `Core/Lib/imu/`：已接入 ICM45686，SysTick 每 5 ms 在中断内直接读 SPI；整数单位换算，尚未接入姿态滤波。厂家原始源码保存在 `imu/vendor/ICM45686_SPI/`，只编译其中两个核心 C 文件；使用说明见 `docs/ICM45686驱动迁移.md`。
- `Core/Lib/motion/`、`task/`：后续闭环、底盘控制及循迹状态机。
- `docs/`、`tests/`、`tools/`：按需添加设计说明、主机测试和辅助脚本。
- `Drivers/`：供应商 HAL/CMSIS；`build/`：已忽略的构建产物。

模块用 `*_port.c/.h` 封装引脚、HAL 句柄及硬件操作，用 `*_config.h` 管理极性、方向、通道映射等配置。根 `CMakeLists.txt` 显式注册新增源码与包含路径。

## 已确认的外设绑定

| 设备 | 外设与引脚 |
|---|---|
| 调试串口 | USART1：PA9 TX、PA10 RX；用户已重新配置 DMA 和外部中断，迁移前重新核对最新生成代码 |
| OLED | I2C1：PB6 SCL、PB7 SDA；已生成 400 kHz，EV/ER IRQ 优先级 1/0；HAL 中断发送已接入，0.96 寸，控制器及地址待板上确认 |
| ICM45686 陀螺仪 | SPI2：PB12 IMU_CS、PB13 SCK、PB14 MISO、PB15 MOSI；已生成模式 3、1.125 MHz、软件 NSS，PB12 输出默认高；200 Hz ODR，SysTick 每 5 ms 直接采样 |
| 电机 1 | PWM1＝PB9/TIM4 CH4，DIR1＝PA8；编码器 PA0/PA1＝TIM2 CH1/CH2 |
| 电机 2 | PWM2＝PB8/TIM4 CH3，DIR2＝PB5；编码器 PA6/PA7＝TIM3 CH1/CH2 |
| 蜂鸣器、指示灯 | BUZZER＝PB3，LED＝PB4 |
| KEY1～KEY4 | PC13、PC14、PC15、PA15 |
| PIN0～PIN7 灰度 | PB11、PB10、PB1、PB0、PA5、PA4、PA3、PA2；车头从左到右为 PIN0～PIN7，bit0 为最左侧；默认黑高白低，翻转掩码见 `grayscale_config.h` |
| CAN1 | PA11 RX、PA12 TX；用途和参数待讨论 |
| TIM1 | 用途待确认 |

不要推定电机左右对应、编码器正方向、尚未确认的输入/输出有效电平或传感器型号。引脚分配不代表对应定时器、DMA、中断或设备驱动已经配置完成。实现前检查最新 `.ioc`、初始化、MSP 和中断代码。

## 构建与验证

将 CMake 3.22+、Ninja 和 `arm-none-eabi-*` 加入 `PATH`；工具可在 `%LOCALAPPDATA%\stm32cube\bundles\` 查找。在本目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

产物为 `build/Debug/stm32_Integrated_Track_Tracking_Car.elf`；Release 使用同名预设。`.clangd` 使用 `build/Debug` 编译数据库。主机测试使用 GCC：`powershell -File tests/imu/run_tests.ps1`、`powershell -File tests/oled/run_tests.ps1`，未设覆盖率门槛。代码改动完成后执行适当构建；外设改动记录板上接线、验证步骤和结果，明确尚未完成的验证。

## 编码与 CubeMX 维护

使用两个空格缩进、独立行花括号；私有函数使用 `static`，宏采用大写下划线。文档、注释和提交说明使用中文。当前没有独立格式化或 lint 配置，关注编译器警告。

生成文件中的自定义代码仅放入 `/* USER CODE BEGIN/END */` 区域。通过 `.ioc` 维护外设与链接器设置，避免直接修改供应商代码或生成的 `cmake/stm32cubemx/CMakeLists.txt`。厂家驱动按用户后续说明迁移。

## 提交与评审

提交使用 `feat:`、`fix:`、`refactor:`、`docs:`、`chore:` 加中文说明。每次提交聚焦一个问题，排除构建产物；不在父仓库暂存本工程或创建 gitlink，除非明确要求配置子模块。合并请求说明目的、影响模块、构建与硬件验证结果，按需关联问题并附接线或波形图。
