# Repository Guidelines

## 项目结构与模块组织

本目录是独立的 STM32F103 电机驱动固件项目，使用 MT6701 编码器、TMC2209 驱动器及 CAN 通信。

- `Core/Lib/`：自定义驱动、PID、步进控制、运动参数及 CAN 协议模块；新增模块在根 `CMakeLists.txt` 中注册。
- `Core/Src/`、`Core/Inc/`：CubeMX 生成的初始化代码、中断及主循环。
- `Drivers/`：CMSIS 与 STM32 HAL；避免直接修改供应商代码。
- `tests/host/`、`tests/host_can/`：主机回归测试与 HAL 桩实现。
- `docs/`：协议、架构、整定指南和实机验证记录。
- `cmake/`：工具链及生成的构建配置；`build/` 为已忽略的构建产物。

## 构建与开发命令

在本目录运行，预先将 CMake 3.22+、Ninja 和 `arm-none-eabi-*` 加入 PATH：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

第一条生成构建配置及编译数据库，第二条编译固件；产物为 `build/Debug/stm32_42MotorDriver_f103ver.elf`。发布构建将两处 `Debug` 换成 `Release`。`.clangd` 使用 `build/Debug` 编译数据库，编辑前先完成配置。

## 编码风格与命名

使用 C11，自定义代码采用四空格缩进，保持所在文件的括号风格。文件使用 `motor_stepper.c` 形式的 snake_case；公开函数沿用 `MotorProfile_Get` 等模块前缀，宏使用 `MOTOR_PID_*` 等大写名称。文档、注释和提交说明优先使用中文，文件保存为 UTF-8。仓库未配置统一格式化工具，避免顺带重排无关代码。

## 测试要求

测试使用原生 C 检查宏及 HAL 桩，无第三方测试框架；需要主机版 `gcc`：

```powershell
powershell -File tests/host/run_tests.ps1
powershell -File tests/host_can/run_can_tests.ps1
```

第一组覆盖电机与协议逻辑，第二组覆盖 CAN 传输。修改相关行为时，在对应 `test_*.c` 中补充回归用例并运行两组测试。当前未配置覆盖率门槛。时序、编码器和电机运动仍需实机验证，在 `docs/` 记录接线、参数、操作和结果。

## 提交与 Pull Request

历史提交使用 `feat:`、`fix:`、`refactor:`、`docs:` 前缀；沿用该格式，例如 `fix: 修复 CAN 超时后的状态恢复`。每次提交聚焦一个问题，排除 `build/`、临时备份及无关项目改动。

PR 应说明问题、行为变化、涉及模块及构建和测试结果；有关联问题时附链接。协议变更同步更新 `docs/CAN_Protocol.md`，硬件行为变更附实机记录；未完成的验证需明确说明。

## CubeMX 与硬件配置

生成文件中的自定义逻辑必须放在 `USER CODE BEGIN/END` 区块内。外设配置通过 `.ioc` 修改，Flash 配置通过 CubeMX Linker Settings 修改，避免手改会被重新生成覆盖的文件。

本项目当前链接地址为 `0x08000000`，Flash 为 64 KB、RAM 为 20 KB；修改启动流程前核对本项目配置。串口帧解析依赖主循环调用 `UART_Task()`，新增阻塞逻辑时检查其对通信和控制周期的影响。
