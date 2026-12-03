# 两路继电器输出

- PB10/OUT0、PB11/OUT1：推挽输出，无上下拉，低速。
- USART3 已移除，USART1 调试串口保留。
- `OutputGPIO_SetOut0(high)` / `OutputGPIO_SetOut1(high)` 仅设置物理电平。
- `RelayControl_SetOut0(on)` / `RelayControl_SetOut1(on)` 表达逻辑开关，内部进行极性映射。
- 在 `relay_control.h` 中独立设置 `RELAY_OUT0_INVERT`、`RELAY_OUT1_INVERT`，默认均为 0。低电平有效的模块设为 1。
- 逻辑输出电平 = 开关状态 XOR 取反位；更改极性后重新编译。
- `MX_GPIO_Init()` 的用户代码区调用 `RelayControl_Init()`，将两路设为逻辑关闭。CubeMX 生成的初始物理电平仍为低；若某路改为低有效，还应在 `.ioc` 中将该路初始电平设为高并重新生成，避免初始化前短暂吸合。
- 这些接口不依赖节点编号。已接入通用CAN对象`0x2400:01/02`及主机电磁铁入口，详见[Node_Output.md](Node_Output.md)。

```c
RelayControl_SetOut0(true);   /* OUT0 逻辑开启 */
RelayControl_SetOut1(false);  /* OUT1 逻辑关闭 */
```

硬件接线、继电器有效电平及实际吸合行为尚未实机验证。
