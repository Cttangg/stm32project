# stm32project

STM32 系列工程集合。

- `2.8-inch_LCD_Driver` — 2.8 寸 LCD 显示驱动
- `42Motor_Driver_STM32` — 42 步进电机位置闭环（MT6701 + TMC2209）
- `STM32_OpenBootLoader` — 基于 ST Open Bootloader 的软 Bootloader（CubeProgrammer 兼容）

## 拼图装置

`puzzle_robot/` 是独立仓库 [Cttangg/puzzle_robot](https://github.com/Cttangg/puzzle_robot) 的 Git 子模块，包含 F407 主机和 F103 电机节点：

| 新路径 | 内容 |
| --- | --- |
| `puzzle_robot/stm32_CAN_UPPERMACHINE_f407ver/` | CAN 主机、视觉协议、运动及取放任务 |
| `puzzle_robot/stm32_42MotorDriver_f103ver/` | 电机节点、PID、脉冲与 GPIO 输出 |

原有两个顶层工程已迁入子模块，内部工程名称不变；其他项目仍保留原结构。旧版本继续存在于本仓库历史，构建路径请改用上表。

```powershell
git clone --recurse-submodules https://github.com/Cttangg/stm32project.git
# 已克隆的集合仓库：先拉取，再初始化/更新子模块
git pull
git submodule update --init --recursive
```

开发拼图工程时先进入子模块切到 main，再提交并推送子仓库，最后提交集合仓库的版本指针：

```powershell
git -C puzzle_robot switch main
# 在子仓库修改、验证并提交后
git -C puzzle_robot push origin main
git add puzzle_robot
git commit -m "chore: 更新拼图装置版本"
git push
```

若要显式采用子仓库 main 的最新版本，运行 `git submodule update --remote --merge puzzle_robot`，检查变更后再提交指针。普通 `git pull` 不会自动跟随子仓库 main；集合仓库固定引用一个已推送的提交。

## 循迹小车

`stm32_Integrated_Track_Tracking_Car/` 是独立公开仓库 [Cttangg/stm32_Integrated_Track_Tracking_Car](https://github.com/Cttangg/stm32_Integrated_Track_Tracking_Car) 的子模块，保留原目录位置和独立历史。

工程基于 STM32F103C8T6，当前已接入 UART、八路灰度、按键、OLED 与 ICM45686。进入该目录查看 README，独立运行 CMake 构建和 IMU/OLED 主机测试。

与拼图工程相同，先提交并推送子仓库，再在集合仓库暂存 `stm32_Integrated_Track_Tracking_Car` 并提交版本指针。全量初始化或更新两个子模块使用 `git submodule update --init --recursive`。
