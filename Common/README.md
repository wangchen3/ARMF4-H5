# Common/ 共享业务层

本目录被 `Slave_CMM_KSCR_X01_ARM_F4` 与 `Slave_CMM_KSCR_X01_ARM_H5` 通过 Eclipse linkedResources 共同引用。目录结构与 `moonboxpro/Common` 保持一致，芯片差异统一放在根目录 `Bsp/`。

## 目录职责

| 子目录 | 职责 |
|--------|------|
| `App/` | 火眼业务主循环、10ms 计数与 EXTI 包处理入口 |
| `Inc/` | 跨芯片共享基础定义、升级协议规则、数码管错误闪烁相位 |
| `kesai_calcArcErr_Firey/` | 火眼圆弧误差与采样算法 |
| `Kesai_Comm/` | 主站通讯业务 |
| `Kesai_KSCR/` | 采样控制与 DAC/自动聚焦业务 |
| `Kesai_Process/` | 采样处理与误差计算 |
| `Kesai_Visu/` | 数码管显示与 HMI 数据组织 |
| `Modbus485_Master/` | 独立 485 主站收发 |
| `RingNetDll/` | FPGA 环形网络通讯 |
| `SYSTEM/` | 系统辅助与 LED 模块 |

共享代码不得直接包含 `stm32f4xx.h` / `stm32f4xx_hal.h`；需要 HAL 类型时包含根目录 `Bsp/bsp.h`，需要芯片条件时使用 `BSP_CPU_F4` / `BSP_CPU_H5`。USART 裸寄存器访问必须使用 `BSP_UART_SR/RX/TX` 宏。

## 升级与显示约定

- `Inc/upgrade_protocol.h` 是 F4/H5 APP 共用的升级帧门控、最小帧长和 START 参数校验规则。
- `Inc/digital_tubes.h` 只提供数码管错误闪烁相位纯逻辑，500ms 翻转一次。
- APP 身份守卫状态由 `Bsp/bsp_iap_guard.c` 维护；`App/app.c` 查询状态并传给 `KS_ShowId_DigitalTubes()`。
- 当前源码 `IAP_GUARD_ENABLE=1`，APP 侧身份拦截和错误闪烁链路生效；切换开关后需全量重编 F4/H5 APP。
