# STM32 循迹小车固件工程

基于 **STM32F103C8T6**（Cortex-M3 @ 72 MHz，64 KB Flash / 20 KB RAM）、STM32Cube HAL 与 C11 构建的双电机循迹小车固件工程。

当前版本已完成基础外设驱动与**双路独立速度 PI 闭环**整合（双电机 PWM/编码器/速度 PI、串口指令与 VOFA+ 遥测、CAN1 通用驱动、声光指示、ICM45686 六轴 IMU、异步 OLED、四路按键与八路灰度传感器）；姿态解算、循迹转向外环及任务状态机将在后续阶段接入。

---

## 目录与模块架构

各驱动模块统一采用分层设计：`*.c/.h` 实现设备逻辑与状态机，`*_port.c/.h` 封装寄存器/HAL 访问，`*_config.h` 管理极性、周期与地址等编译期参数。

| 路径 | 状态 | 职责与运行机制 |
| --- | --- | --- |
| `Core/Lib/motor/` | 已接入 | **双电机、编码器与速度 PI**：TIM4 20 kHz PWM + 2 ms 换向死区保护；TIM2/TIM3 四倍频硬件计数；TIM1 每 0.5 ms（2 kHz，最高优先级）采样累加 64 位总里程与 2 ms/20 ms 滑动窗口，1 kHz 执行纯 32 位硬件算术增量式速度 PI |
| `Core/Lib/debug/` | 已接入 | **串口调试与遥测**：支持 `stop`、`motor`、`speed`、`pi`、`scope`、`led`、`buzzer` 指令；20 Hz 综合遥测或 200 Hz 单电机 5 ms 示波模式（VOFA+ `FireWater` 格式） |
| `Core/Lib/uart.c/.h` | 已接入 | **USART1 调试串口**：RX DMA 循环接收 + 块拷贝入环，TX 512 B 环形连续段零拷贝 DMA 直发，主循环 `UART_Task()` 统一推进 |
| `Core/Lib/can_bus/` | 已实现 | **通用 CAN1 驱动**：500 kbps，标准数据帧收发软队列、14 组掩码过滤器、3 邮箱超时中止与孤儿槽位防死锁回收（按需调用 `MX_CAN_Init()` 启动） |
| `Core/Lib/imu/` | 已接入 | **ICM45686 六轴 IMU**：SPI2 寄存器级高速读写，SysTick 每 5 ms（200 Hz）采样并完成整型物理量换算（mg / mdps / m℃），主循环通过 `Icm45686_GetLatest()` 短临界区读取快照 |
| `Core/Lib/oled/` | 已接入 | **0.96 寸 OLED 显示**：I2C1 400 kHz 中断异步分页状态机，带 BUSY 自动有限重试，仅占 129 B 页帧与 64 B 文本缓冲，主循环运行 `OLED_Task()` |
| `Core/Lib/key/` | 已接入 | **四路按键输入**：KEY1～KEY3 双边沿 EXTI 唤醒 + KEY4 轮询，SysTick 1 ms 倒计时消抖（空闲零关中断快速路径）与事件队列 |
| `Core/Lib/grayscale/` | 已接入 | **八路灰度传感器**：基于 Cortex-M3 `RBIT` 单周期硬件位反转指令无分支提取 8 路探头位图，支持通道极性翻转掩码与全黑/全白内联判别 |
| `Core/Lib/indicator/` | 已接入 | **声光指示器**：板载 LED 与有源蜂鸣器寄存器级非阻塞开关控制 |
| `Core/Src/`、`Core/Inc/` | 已生成 | CubeMX 系统时钟（72 MHz）、外设初始化及中断入口（自定义代码严格位于 `USER CODE` 区） |
| `tests/`、`docs/` | 已配套 | 基于原生 GCC 的主机端 HAL 桩单元测试（IMU / OLED / UART）、硬件绑定与驱动迁移说明 |

---

## 外设与中断优先级速查

| 外设模块 | MCU 资源与引脚绑定 | 中断优先级 / 调度配置 |
| --- | --- | --- |
| 双电机与编码器 | 电机 1：PB9 (`TIM4_CH4`)、PA8 (`DIR1`)、PA0/PA1 (`TIM2`)<br>电机 2：PB8 (`TIM4_CH3`)、PB5 (`DIR2`)、PA6/PA7 (`TIM3`) | `TIM1_UP_IRQn`（**优先级 0**，2 kHz 采样 / 1 kHz 速度 PI），20 kHz PWM |
| 调试串口 | `USART1`：PA9 (TX)、PA10 (RX) | `DMA1_Ch4/5` + `USART1_IRQn`（**优先级 1**），`UART_Task()` / `DebugSerial_Task()` |
| OLED 屏幕 | `I2C1`：PB6 (SCL)、PB7 (SDA)，默认地址 `0x3C` | `I2C1_EV/ER_IRQn`（**优先级 2**），`OLED_Task()` |
| 四路按键 | KEY1～3：PC13、PC14、PC15；KEY4：PA15 | `EXTI15_10_IRQn`（**优先级 3**）+ `SysTick` 1 ms 消抖 |
| CAN 总线 | `CAN1`：PA11 (RX)、PA12 (TX)，500 kbps | `CAN1_TX/RX0/SCE_IRQn`（**优先级 4**），`CanBus_Task()` |
| ICM45686 | `SPI2`：PB12 (CS)、PB13 (SCK)、PB14 (MISO)、PB15 (MOSI) | `SysTick`（**优先级 15**）每 5 ms 采样，DWT 微秒超时保护 |
| 八路灰度 | PIN0～7（左→右）：PB11、PB10、PB1、PB0、PA5、PA4、PA3、PA2 | GPIO 输入直读（bit0 对应车头最左侧 PIN0） |
| 声光指示 | `BUZZER`：PB3，`LED`：PB4 | GPIO 推挽输出，上电默认关闭 |

---

## 构建与资源占用

### 1. 编译构建

确保 `cmake`（3.22+）、`ninja` 与 `arm-none-eabi-gcc` 已加入 `PATH`（STM32Cube 工具链通常位于 `%LOCALAPPDATA%\stm32cube\bundles\`），在工程根目录执行：

```powershell
# Debug 构建（-O2 -g3，生成 compile_commands.json 供 clangd 索引）
cmake --preset Debug
cmake --build --preset Debug

# Release 构建（-Os -g0 体积与效率优化）
cmake --preset Release
cmake --build --preset Release
```

构建产物位于 `build/<Preset>/stm32_Integrated_Track_Tracking_Car.elf`（Flash 起始地址 `0x08000000`）。

### 2. 当前静态资源占用

| 构建预设 | Flash 占用 (64 KB) | RAM 占用 (20 KB) |
| --- | ---: | ---: |
| `Debug` (`-O2 -g3`) | 31,580 B (48.19%) | 4,328 B (21.13%) |
| `Release` (`-Os -g0`) | 28,304 B (43.19%) | 4,320 B (21.09%) |

---

## 主机端单元测试

使用原生 `gcc` 编译运行模块状态机与边界条件测试（不会触发烧录或硬件动作）：

```powershell
powershell -ExecutionPolicy Bypass -File tests/imu/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/oled/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/uart/run_tests.ps1
```

> 主机测试通过模拟寄存器与 HAL 回调验证协议状态机、数值换算、超时恢复及计数器回绕，上板后仍需结合真实总线波形与硬件时序验证。

---

## 开发维护与文档索引

- **CubeMX 维护边界**：引脚与外设参数通过 `stm32_Integrated_Track_Tracking_Car.ioc` 修改，手写代码仅放置在 `/* USER CODE BEGIN/END */` 区域内，不直接修改 `Drivers/`、`Core/Lib/imu/vendor/` 或 `cmake/stm32cubemx/`。
- **新增源码注册**：新增模块源码与头文件路径在根目录 `CMakeLists.txt` 中显式声明。
- **详细设计文档**：
  - [外设列表与绑定关系](docs/外设列表与绑定关系.md)
  - [ICM45686 驱动迁移说明](docs/ICM45686驱动迁移.md)
  - [ICM45686 SPI 配置对比](docs/ICM45686_SPI配置对比.md)
  - [OLED I2C 中断驱动迁移说明](docs/OLED_I2C中断迁移.md)
  - [仓库协作与编码指南](AGENTS.md)

### 子模块同步说明

本工程可作为独立 Git 仓库维护，也可由父级集合仓库以 Git Submodule 方式引用。同步时先在本仓库内完成提交与推送，再在父仓库更新子模块指针：

```powershell
# 首次完整克隆父级集合仓库
git clone --recurse-submodules https://github.com/Cttangg/stm32project.git

# 在已有集合仓库中初始化并拉取子模块
git submodule update --init --recursive
```
