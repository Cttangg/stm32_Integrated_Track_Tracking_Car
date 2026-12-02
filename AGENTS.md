# Repository Guidelines

## 项目结构与模块组织

本指南仅适用于 `stm32_Integrated_Track_Tracking_Car/`。本目录位于父仓库 `D:\stm32project` 内，但使用自己的 `.git/` 独立记录版本，默认分支为 `main`。本工程尚未配置远程仓库；父仓库的远程地址不代表本工程的远程。上级指南中的 `D:\desktop\stm32project` 路径已与当前检出位置不符。

本工程的 `.ioc` 指定 STM32F103C8T6（Cortex-M3），使用 C11 和 STM32Cube HAL。当前 `main.c` 主要包含外设初始化与空主循环；具体循迹业务功能应以实际代码和后续需求为准。

- `Core/Src/`、`Core/Inc/`：应用源码、头文件、启动配置和中断处理。
- `Drivers/`：ST HAL 与 CMSIS 依赖，避免直接修改供应商代码。
- `stm32_Integrated_Track_Tracking_Car.ioc`：CubeMX 引脚、时钟和外设配置来源。
- `cmake/`：交叉编译工具链与 CubeMX 生成的构建配置。
- `startup_stm32f103xb.s`、`STM32F103xx_FLASH.ld`：启动代码和内存布局。
- `build/`：已忽略的构建产物；目前没有独立测试或资源目录。

## 构建与开发命令

在本目录执行，先将 CMake 3.22+、Ninja 和 `arm-none-eabi-*` 加入 `PATH`。STM32Cube 工具通常位于 `%LOCALAPPDATA%\stm32cube\bundles\`。

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
```

配置命令生成对应构建目录；构建命令生成 `build/Debug/stm32_Integrated_Track_Tracking_Car.elf` 或 Release 版本。`.clangd` 使用 `build/Debug` 中的编译数据库，因此先配置 Debug。固件需在目标板运行，工程未提供统一烧录脚本。

## 编码风格与命名

沿用现有 C 代码的两个空格缩进和独立行花括号。保留 HAL/CubeMX 的 `MX_*_Init`、`HAL_*` 等命名；新增模块采用清晰一致的文件名前缀，私有函数使用 `static`，宏使用大写下划线。新增注释、文档正文及提交说明使用中文，保留必要的 API 名称。当前没有配置独立格式化或 lint 工具；关注 GCC `-Wall` 输出。

## CubeMX 与配置维护

修改生成文件时，将自定义逻辑放入 `/* USER CODE BEGIN/END */` 区域。外设配置通过 `.ioc` 更新，避免手改 `cmake/stm32cubemx/CMakeLists.txt`。新增源文件在根 `CMakeLists.txt` 注册。内存布局通过 CubeMX 链接器设置维护，并核对本工程的实际 MCU 与启动地址。

## 验证要求

当前未配置单元测试框架、CTest 或覆盖率门槛。提交前至少完成 Debug 构建；修改优化敏感代码时补做 Release 构建。涉及外设行为的改动需在目标板验证，记录接线、操作步骤、预期结果和实际现象。未完成的硬件验证应明确说明。

## 提交与合并请求

父仓库历史采用 `feat:`、`fix:`、`refactor:`、`docs:` 等类型前缀；使用此前缀并以中文简述变更，例如 `fix: 修正循迹输入极性`。这些历史记录涵盖其他工程，不能视为本小车工程的实现记录。

本工程使用独立 Git 仓库。执行版本操作前进入本目录，用 `git rev-parse --show-toplevel` 确认仓库根目录，再用 `git status --short` 检查改动。不要在父仓库中暂存本目录或创建 gitlink，除非明确要求配置子模块。每次提交聚焦一个问题，排除 `build/` 产物。合并请求说明改动目的、受影响外设、构建及板上验证结果，并关联相关问题；涉及接线或波形时附图。
