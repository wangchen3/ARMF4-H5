# 火眼系统 ARM 工程 AI 工作入口

## 工程边界

- 本目录是火眼系统 F4/H5 兼容架构的当前维护对象。
- 默认只修改本目录内文件；如确需读取或修改其它 ARM 工程，必须先获得用户明确同意。
- 后续验证口径为 APP/Boot 的 Debug 构建；除非用户明确要求，不做 Release。
- 不主动执行 `git add`、`git commit`、`git push`。

## 必读文档

按以下顺序阅读：

1. `docs/ksfiery-handover-2026-10-16.md`：移交快照、当前开关状态、升级链路和调试坑。
2. `docs/ksfiery-project-structure.md`：目录与工程边界。
3. `Common/README.md`：共享业务层维护规则。
4. `.claude/memory/ksfiery-f4-h5-compat.md`：历史实施记录。注意其中历史验证值可能只代表当时开关状态，不代表当前产物。

## 当前源码关键状态

| 项目 | 当前值 | 含义 |
|------|--------|------|
| `USE_PROSAMPLE_V2` | `0` | 当前源码选择旧版精采样实现；`1` 为 V2 实现。 |
| `IAP_GUARD_ENABLE` | `1` | APP 固件身份守卫当前开启，生成标记并在升级时拦截错芯片镜像。 |
| `BOOT_IAP_GUARD_ENABLE` | `1` | H5 Boot 本地身份守卫默认开启。 |
| `DWVERSION` | `3226101617` | 火眼 F4/H5 兼容架构版本。 |

重要：任一开关变化后，必须同时全量重编 F4 APP 与 H5 APP，再检查 `.bin` 身份标记。不要拿旧产物推断当前源码行为。

## 维护硬规则

- F4/H5 APP 只通过 linked resources 共享根目录 `Bsp/` 与 `Common/`。
- 共享业务不得直接包含 F4/H5 专属 HAL 头。
- H5 Boot 独立维护，不链接 APP 的 `Bsp/Common`。
- 共享层 USART 裸寄存器访问必须走 `BSP_UART_SR/RX/TX`。
- 工程配置、构建脚本、启动配置禁止写入本机绝对路径。
- 升级协议以 `Common/Inc/upgrade_protocol.h` 为统一入口规则。
