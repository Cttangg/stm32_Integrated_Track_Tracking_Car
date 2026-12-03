# STM32 循迹小车

基于 STM32F103C8T6、STM32Cube HAL 和 C11 的双电机循迹小车固件工程。当前版本已接入调试串口、八路灰度、按键、OLED 和 ICM45686；应用主循环维护 UART/OLED，运动闭环及循迹任务尚未接入。

## 目录

| 路径 | 内容 |
| --- | --- |
| `Core/Lib/uart.c/.h` | USART1 DMA 调试串口 |
| `Core/Lib/grayscale/` | 八路灰度读取、极性配置与黑白判断 |
| `Core/Lib/key/` | 按键及硬件适配 |
| `Core/Lib/oled/` | I2C 中断异步 OLED 驱动及字库 |
| `Core/Lib/imu/` | ICM45686 SPI 驱动及厂家参考源码 |
| `Core/Src/`、`Core/Inc/` | CubeMX 初始化、主循环与中断 |
| `Drivers/` | STM32 HAL 与 CMSIS |
| `tests/`、`docs/` | 主机测试、外设绑定与迁移说明 |

## 构建

将 CMake 3.22+、Ninja 和 Arm GNU 工具链 `arm-none-eabi-*` 加入 PATH，在本目录运行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

生成 `build/Debug/stm32_Integrated_Track_Tracking_Car.elf`。Release 使用对应的 `Release` 预设；`.clangd` 使用 Debug 编译数据库。当前链接地址为 `0x08000000`，Flash 64 KB、RAM 20 KB，以本工程配置为准。

## 测试

需要原生 GCC，在工程根目录执行：

```powershell
powershell -File tests/imu/run_tests.ps1
powershell -File tests/oled/run_tests.ps1
```

测试使用 HAL 桩验证驱动行为，不能代替真实传感器、电机或总线时序验证。构建和主机测试均不自动烧录或启动电机。

## 配置与文档

引脚与外设通过 `.ioc` 维护；自定义代码保留在 CubeMX 的 USER CODE 区域。模块的 `*_port.c/.h` 封装硬件访问，`*_config.h` 管理极性、方向和通道等配置。

- [外设列表与绑定关系](docs/外设列表与绑定关系.md)
- [ICM45686 驱动迁移](docs/ICM45686驱动迁移.md)
- [SPI 配置对比](docs/ICM45686_SPI配置对比.md)
- [OLED I2C 中断迁移](docs/OLED_I2C中断迁移.md)
- [贡献指南](AGENTS.md)

## 与集合仓库同步

独立仓库由 [Cttangg/stm32project](https://github.com/Cttangg/stm32project) 的同名子模块引用，本机目录仍为 `D:\stm32project\stm32_Integrated_Track_Tracking_Car`。

先在本仓库提交并推送，再在集合仓库提交子模块指针。完整克隆集合时使用：

```powershell
git clone --recurse-submodules https://github.com/Cttangg/stm32project.git
# 已有集合仓库
git submodule update --init --recursive
```

构建缓存及本机配置不纳入提交；厂家源码保留原有声明，本次整理未新增自定义代码许可证。
