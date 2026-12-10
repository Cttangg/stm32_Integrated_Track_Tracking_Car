# Repository Guidelines

## 工程与版本边界

本目录为独立Git子仓库，目标STM32F103C8T6，C11、STM32Cube HAL、CMake；默认分支main，远程origin已配置。操作前执行`git rev-parse --show-toplevel`，不要在父仓库暂存本工程或更新子模块指针，除非用户明确要求。

硬件为64 KiB Flash、20 KiB RAM、72 MHz；不得套用父工程F407内存布局、Bootloader地址或历史路径。配置以本工程`.ioc`、链接脚本及实际硬件为准。

## 模块与接口

- `Core/Src`、`Core/Inc`：CubeMX初始化与中断入口。
- `Core/Lib`：uart、debug、motor、grayscale、key、indicator、oled、imu、can_bus。`*_port`封装硬件，`*_config`管理参数。
- `Drivers`及`imu/vendor`：保留厂商代码；新源码和包含路径注册在根CMakeLists.txt。
- `docs`记录接口、外设和开发计划；`tests`为主机桩测试；`build`忽略提交。

基础外设功能已由用户确认正常，PI已实现并完成悬空初调，带载待复测；CAN暂停且启动不调用MX_CAN_Init。TIM1每0.5 ms采样、每1 ms推进PI和换向；主循环仅处理调试、UART、OLED及启动提示页。禁止重新添加Motor_Task或第二套编码器消费状态。里程使用原始计数，速度使用2 ms滑动平均，显示使用20 ms分段均值。

完整绑定见[外设列表](docs/外设列表与绑定关系.md)，单位与命令见[接口手册](docs/驱动接口与调试命令.md)。不要推定车辆左右对应、正方向或机械尺寸；开发前核对最新初始化、MSP和中断代码。

## 构建与验证

工具需CMake 3.22+、Ninja、arm-none-eabi-*；本机可在`%LOCALAPPDATA%\stm32cube\bundles`查找。

```powershell
cmake --preset Debug
cmake --build --preset Debug
powershell -File tests/imu/run_tests.ps1
powershell -File tests/oled/run_tests.ps1
powershell -File tests/uart/run_tests.ps1
```

Debug默认-O2 -g3，Release为-Os -g0，使用同名预设构建；产物位于build/<Preset>。改动后执行适当检查，区分编译、主机模拟与板上验证，未设置覆盖率门槛。不要把静态RAM报告当作栈峰值。

## 编码与维护

使用两个空格缩进、独立行花括号，私有函数static，宏大写下划线；注释、文档和提交说明使用中文。无独立格式化或lint配置，关注编译警告。

生成文件自定义逻辑放USER CODE区，外设设置通过.ioc维护；不手改生成的cmake/stm32cubemx/CMakeLists.txt。保留必要边界、异步缓冲所有权及换向保护；避免重复轮询、阻塞任务和动态内存。

## 提交与后续开发

提交使用feat:、fix:、refactor:、docs:、chore:加中文说明，排除构建产物。评审说明目的、影响及验证结果。下一阶段按[开发计划](docs/开发计划与验证记录.md)先复测带载响应与PI，再接入上层运动与循迹；不得把待开发目录或参数初值写为已完成结果。


本次实机响应、参数及原始记录见[悬空速度内环调试记录](docs/调试记录/2026-12-09_悬空速度内环.md)。默认Kp=100、Ki=5000/s；这组参数仅作为悬空基准，闭环上电仍关闭。


最新调整：内环明确固定1 ms，固件默认100/5000，已烧录；中速启动观测约5～10 ms，低速和减速未统一达到<20 ms，不能作全工况保证。见[1 ms激进内环记录](docs/调试记录/2026-12-09_1ms激进内环.md)。
