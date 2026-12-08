/*
 * usart3_comm.h
 *
 * @AI 2026-08-26 串口3(USART3)通讯模块——硬件方式与串口2(Common/Modbus485_Master/modbus485.c, F4 方式)
 * 完全一致(RS485 半双工), 2026-09-04 由"全双工直发"改回:
 *   1) 扁平全局变量模式(独立队列/发送缓冲/计数, 非 485 的 g_abyCycleQueue 系列而是 Usart3 命名对应);
 *   2) 中断服务函数内"标志控制的队列自初始化"(与 485 的 g_xInitCycleQueue 机制同结构——
 *      差异: 485 该标志恒 FALSE 实为死代码, 本模块上电置 TRUE 使其真正生效, 首次进中断完成队列清零);
 *   3) 发送链与 485(F4) 完全一致: 启动函数切 RS485 方向为发送→启动 1ms 单次定时器→定时器中断里写首字节
 *      (g_iUsart3SendNum_Act 保持 0), 后续字节在 TC 中断中"计数+1→判完成(NeedSendNum<=SendNum_Act)
 *      →完成置 g_xUsart3DataSendDne 并切 RS485 方向回接收/未完发下一个";
 *      差异仅"延时定时器用 TIM4 而非 TIM2"(TIM2 已被串口2的 485 发送延时独占, 两总线并发发送时
 *      共用一个定时器会互相覆盖首字节, 故 TIM4 独立镜像 TIM2 的 1ms 配置与单次触发语义)。
 * 共用: KS_InitQueue(队列初始化原语, modbus485.c 实现)、BSP_UART_SR/RX/TX(Bsp/bsp.h 跨芯片寄存器宏)。
 * 芯片适用: H5 专属硬件(F4 无 USART3), 整体 #if BSP_CPU_H5 保护。
 */

#ifndef USART3_COMM_H_
#define USART3_COMM_H_

#include "bsp.h"/*@AI 共用头文件: 按芯片目标引入 HAL + BSP_UART_SR/RX/TX 寄存器宏*/
#include "main.h"/*@AI 2026-09-04 方向脚宏 USART3_TX_EN_Pin/USART3_TX_EN_GPIO_Port 定义在工程的 main.h
                   (CubeMX Private defines 区, 与 485 的 RS485_TX_EN_Pin 同源), 引入使本头文件自包含*/
#include "base.h"/*@AI 2026.11.20.101000//xi.hy.AI//StGlobalParam类型(Poll收结构体指针, 上报镜像在业务模块填充) */

#if BSP_CPU_H5

/*==================== 容量配置(对应 485 的 CYCLEQUEUE_NUM/SENDBUFF_NUM) ====================*/
/*@AI 2026-09-04 评审修复#1/#6(严重): 两值必须与 modbus485.h 的 CYCLEQUEUE_NUM/SENDBUFF_NUM 相等——
 * 复用的 KS_GetRecvData_Comm 内部环形运算(存量计算/指针回绕)硬用编译期常量 CYCLEQUEUE_NUM,
 * KS_PackDataToSend 内部 memcpy 同理硬用 SENDBUFF_NUM; 本模块队列一旦不同容量, 写入侧(本模块)
 * 与读取侧(485 函数)的环形语义即错位。.c 中有 #error 编译期锁死, 单边改动立即报错。 */
#define USART3_QUEUE_NUM    255u  /* 接收环形队列容量(字节)=CYCLEQUEUE_NUM(锁死契约) */
#define USART3_SENDBUF_NUM  255u  /* 发送缓冲容量(字节)=SENDBUFF_NUM(锁死契约) */

/*==================== RS485 方向控制(按 F4 方式, 对应 485 的 RS485_TX_EN/TRANSMIT_EN_485) ====================*/
/*@AI 2026-09-04 硬件层改回 F4 的 485 半双工方式后的方向脚配置。
 * 方向脚 = PB9(用户 2026-09-04 提供, STM32H562ZIT6), User Label "USART3_TX_EN", 写法与 F4 的
 * RS485_TX_EN(PA1) 三处同款: ①.ioc 条目 GPIO_Output/推挽/高速/上电 RESET ②main.h 引脚宏
 * (USART3_TX_EN_Pin=GPIO_PIN_9 / USART3_TX_EN_GPIO_Port=GPIOB) ③gpio.c MX_GPIO_Init
 * (开 GPIOB 时钟 + 默认 RESET=接收态 + Output_PP/NoPull/High)。
 * 极性: 高=发送/低=接收(同 485 的 MAX485 DE 极性); 若实际收发器相反, 改 USART3_TX_LEVEL/USART3_RX_LEVEL。 */
#define USART3_RS485_TXEN_READY  1  /* 1=方向脚 PB9 已配置, 方向切换按 F4 方式生效 */
#if USART3_RS485_TXEN_READY
#define USART3_TX_EN(x)  do{ (x) ? HAL_GPIO_WritePin(USART3_TX_EN_GPIO_Port, USART3_TX_EN_Pin, GPIO_PIN_SET) : \
                                  HAL_GPIO_WritePin(USART3_TX_EN_GPIO_Port, USART3_TX_EN_Pin, GPIO_PIN_RESET); }while(0)
#else
#define USART3_TX_EN(x)  /*方向脚未提供: 空操作(编译期展开为空, 调用处的分号保留)*/
#endif
#define USART3_TX_LEVEL  1  /* 方向脚"发送"电平(与 485 的 TRANSMIT_EN_485 同极性) */
#define USART3_RX_LEVEL  0  /* 方向脚"接收"电平(与 485 的 RECEIVE_EN_485 同极性) */

/*==================== 通讯结构体(框架) ====================*/
/*@AI 参照 modbus485.h 的 StData_Comm(通讯数据组织)精简搭框架:
 * 业务字段(寄存器区列表/数据地址映射/协议状态机等)按串口3实际协议后续补充。*/
typedef struct
{
	uint8_t  xCommEn;                     /* 通讯总使能@默认 1(与 485 恒使能一致, 开机即轮询: 首帧全量下发+离线重连重写, 2026-09-04 用户决策); 置 0=业务紧急停通讯 */
	uint8_t  bySlaveId;                   /* 对端站号/地址(框架, 按协议定) */
	uint16_t wFrameCnt_Recv;              /* 累计收到完整帧计数(框架) */
	uint16_t wFrameCnt_Send;              /* 累计发出完整帧计数(框架) */
	uint16_t wFrameCnt_Err;               /* 校验/协议错误计数(框架) */
	uint8_t  xLinkOk;                     /* 链路正常标志(框架, 超时判定置位/清零) */
	/*TODO: 按实际协议扩展——寄存器区属性表/数据地址列表/帧缓冲/状态机枚举等(参考 StData_Comm) */
} StUsart3DataComm;

/*==================== 全局量(命名与 485 的 g_abyCycleQueue 系列一一对应区分) ====================*/
/*@AI 与 modbus485.c 顶部全局区逐项对应的串口3版本。
 *@AI 2026-09-04 Codex 修复#9: ISR(USART3/TIM4)与主循环异步共享的指针/标志/计数加 volatile
 * (Release -Os 下防加载缓存与优化重排); 两个收发计时器此前已 volatile。 */
extern uint8_t  g_abyUsart3Queue[USART3_QUEUE_NUM];   /* 接收环形队列(中断写/主循环读) */
extern volatile int16_t  g_iUsart3QueueSa;            /* 队列读指针(消费侧) */
extern volatile int16_t  g_iUsart3QueueEd;            /* 队列写指针(中断侧) */
extern volatile uint8_t  g_xInitUsart3Queue;          /* 队列自初始化标志(上电 TRUE, 首次进中断清零并初始化) */
extern volatile uint8_t  g_byUsart3QueueFullCnt;      /* 队列满计数(诊断, 非零=消费不及时) */
extern uint8_t  g_abyUsart3SendBuff[USART3_SENDBUF_NUM];/* 发送缓冲(业务填充→启动函数发出; 填毕启动前有同步点, 免 volatile) */
extern volatile uint16_t g_iUsart3NeedSendNum;        /* 本帧需要发送的个数(业务填充/TC 中断读) */
extern volatile uint16_t g_iUsart3SendNum_Act;        /* 实际发送的个数(TC 中断递增, 发完清零) */
extern volatile uint8_t  g_xUsart3DataSendDne;        /* 一帧发送完成标志(发送完成置 TRUE, 业务查询后清) */
extern volatile uint16_t g_uiUsart3ORECnt;            /* 接收上溢(ORE)中断发生次数(诊断) */
extern StUsart3DataComm g_stUsart3DataComm;           /* 通讯业务结构体实例(框架) */

/*==================== 接口函数 ====================*/
/*@AI 对应 485 的 KSStartSendBuffByIRQ(F4 方式): 启动一帧中断发送——切 RS485 方向为发送并启动
 * TIM4 1ms 单次延时(对应 485 切方向后启动 TIM2), 首字节由 TIM4 中断写出(计数保持 0),
 * 后续 TC 中断续发, 一帧完成时 TC 中断切方向回接收。
 * 前提: 业务已把帧数据填入 g_abyUsart3SendBuff 并设置 g_iUsart3NeedSendNum。
 * 返回: 0=已启动 1=串口未就绪/参数非法 */
uint8_t KS_Usart3StartSendBuffByIRQ(void);

/*@AI USART3 专用 1ms 发送延时定时器初始化(TIM4, 镜像 485 TIM2 的配置与语义:
 * 仅使能 UIE 不启动计数器, 等 KS_Usart3StartSendBuffByIRQ 的 __HAL_TIM_ENABLE 单次触发)。
 * TIM4 不走 .ioc/tim.c——USART3 专属硬件自成一体放本模块, .ioc 重新生成不受影响。
 * 由 KS_Usart3Modbus_Init() 自动调用, 外部一般无需单独调用。 */
void KS_Usart3TimInit(void);

/*@AI TIM4 中断服务函数由本模块提供强定义(写发送首字节, 对应 485 由 modbus485.c 提供 TIM2_IRQHandler);
 * TIM4 不在 .ioc 中, stm32h5xx_it.c 无同名壳函数, 启动文件的弱定义被本强定义直接覆盖 */

/*@AI 查询接收队列中未消费字节数(环形差值算法与 485 的 KS_GetRecvData_Comm 一致) */
uint16_t KS_Usart3GetRecvNum(void);

/*@AI 从接收队列取 1 字节(主循环消费): 0=成功 1=队列空 */
uint8_t KS_Usart3ReadByte(uint8_t *o_pbyData);

/*@AI USART3 中断服务函数由本模块提供强定义(接管 stm32h5xx_it.c 的 CubeMX 壳, 与串口2被
 * modbus485.c 接管同模式; it.c 原函数已注释, CubeMX 重新生成后需重新注释) */
void USART3_IRQHandler(void);

/*==================== 光纤行走 UR42 步进业务层（2026-09-05 二次重构: 通讯沿用两区轮询架构） ====================*/
/*@AI 2026-09-05 用户决策(修正当日首版"命令式调度"方案): 通讯沿用上版预留的
 * "RAM 数据结构 ↔ 从站寄存器"镜像轮询架构(KS_Usart3Modbus_Init/Poll, 复用 modbus485 的
 * KS_PackDataToSend/KS_GetRecvData_Comm/KS_CheckRWSts_V2——重发标志>差异>默认读, 写意图保护),
 * 光纤行走控制逻辑作为业务层架在其上只操作 RAM 结构(人机 MCGS 通道同款工作方式)。
 * UR42 寄存器到"区"的映射(命令寄存器 70/71 设为读写区——从站执行后寄存器自变 6/4,
 * 读回刷新 RAM 与 backup 后, 业务下次写同值即产生差异, 支持同向重复触发)。 */

/*---------- 通讯配置 ----------*/
#define USART3_MODBUS_ID       4    /* UR42 从站 Modbus 地址 |2026.12.7.141459同步|改为站号4(自F4&H5_using合并 2026.12.8;用户原2026-09-05定站号1) */
#define USART3_MODBUS_TIMEOUT  200  /* 单帧超时 ms(2026-09-05 用户指示: 自 100 延长到 200; 发送启动清零/TIM3 10ms 递增) */
#define USART3_MODBUS_CYCLE    50   /*@AI 2026.11.16.160000//xi.hy.AI//轮询门回归50ms(1606曾试40: ENC采样40ms上限496mm/s vs 50ms版400mm/s, 用户定边际收益不值当—50为十项清单全程验证值; 1605的10ms版超时风暴教训留档: 帧背靠背UR42需帧间恢复) */
#define USART3_REGAREA_NUM     12   /*@AI 2026.11.12.162420//xi.hy.AI//批3: +编码器区(reg11)至12区 *//* 寄存器区数(2026.11.04.175307//xi.hy.AI//批1区重排原4区; @AI 2026.11.12.134158//xi.hy.AI//L/H拆单字区至10区: 速度/行程高字独立成区, 修>436.9mm(65535脉冲)高字永不写出→PARAM追平恒不等→777且残留意图连坐后续命令) */
/*@AI 2026.11.04.175307//xi.hy.AI//批1区重排+索引常量化(停止抢占联动): 0使能/1速度/2行程/3模式锁/4命令/5状态/6位置; 66/67加速度永不触碰(人机无此通道,防冲现场调参); 72锁增量防绝对模式翻转 */
/*@AI 2026.11.12.134158//xi.hy.AI//L/H拆区重排(真机500mm超436.9mm阈值案): 0使能/1速度L/2速度H/3行程L/4行程H/5模式锁/6命令/7回零/8状态/9位置; CMD由4移到6(调试抓手区号随之) */
#define USART3_REGIDX_EN       0u
#define USART3_REGIDX_VEL_L    1u   /* 速度低字@64(原REGIDX_VEL) */
#define USART3_REGIDX_VEL_H    2u   /* @AI 2026.11.12.134158//xi.hy.AI//速度高字@65独立成区(VEL_MAX=1000mm/s=15万脉冲>65535, 高字必须可写) */
#define USART3_REGIDX_DIST_L   3u   /* 行程低字@68(原REGIDX_DIST) */
#define USART3_REGIDX_DIST_H   4u   /* @AI 2026.11.12.134158//xi.hy.AI//行程高字@69独立成区 */
#define USART3_REGIDX_MODE     5u
#define USART3_REGIDX_CMD      6u
#define USART3_REGIDX_HOME     7u
#define USART3_REGIDX_STS      8u
#define USART3_REGIDX_POS      9u
#define USART3_REGIDX_ALM      10u  /*@AI 2026.11.12.152312//xi.hy.AI//报警码区索引(reg60只读) */
#define USART3_REGIDX_ENC      11u  /*@AI 2026.11.12.162420//xi.hy.AI//批3: 编码器反馈位置区索引(reg11只读, 单圈0~4000回绕, 测距脉冲源@用户定案) */
/* 区地址(UR42 0 基寄存器) */
#define USART3_WO_EN_ADR       6    /* 区0 只写: 使能 */
#define USART3_WO_VEL_ADR      64   /* 区1 只写: 运行速度 L/H(64~65) */
#define USART3_WO_DIST_ADR     68   /* 区2 只写: 行程 L/H(68~69) */
#define USART3_WO_MODE_ADR     72   /* 区3 只写: 定长模式锁(0=增量, 开机写一次后静默) */
#define USART3_RW_CMD_ADR      70   /* 区4 读写: 运动命令(仅reg70, 单字) */
#define USART3_RW_HOME_ADR     71   /*/*@AI 2026.11.12.183000//xi.hy.AI//区5 读写: 回零命令(仅reg71, 单字; UR42拒收reg70+reg71块写, dongle单写验证) */
#define USART3_RO_STS_ADR      75   /* 区6 只读: 设备状态字 */
#define USART3_RO_POS_ADR      39   /* 区7 只读: 规划位置脉冲总数 L/H(39~40) */
#define USART3_RO_ENC_ADR      11   /*@AI %s//xi.hy.AI//批3: 编码器反馈位置(手册: 只读仅单圈计数, 1000线x4=4000/圈) */
#define USART3_RO_ALM_ADR      60   /*/*@AI 2026.11.12.152312//xi.hy.AI//区10 只读: 报警码(0无/1过流/2过压/3欠压/7位置超差仅闭环/11运放故障) — ⑦拔线锁存案加装, UR42保护态手册注明仅断电可清, 报警码须可见 */

/*---------- UR42 寄存器值定义(手册 V1.1 + 人机通道实证) ----------*/
/* 70 运动指令值(与人机 MOVECMD_* 常量一致; 写后从站自变 6) */
#define UR42_MOVE_STOP      0u  /* 减速停止(也用于退出回零) */
#define UR42_MOVE_POS_FOR   1u  /* 定长正向 */
#define UR42_MOVE_POS_REV   2u  /* 定长反向 */
#define UR42_MOVE_VEL_FOR   3u  /* 速度正向连续 */
#define UR42_MOVE_VEL_REV   4u  /* 速度反向连续 */
#define UR42_MOVE_STOP_IMMI 5u  /* 立即停止 */
#define UR42_MOVE_NONE      6u  /* 从站执行完命令后的默认值(读回) */
/* 71 回零命令值(读值 4=回零完成) */
#define UR42_HOME_FORLIMIT  1u  /* 以正向限位为零点回零 */
#define UR42_HOME_REVLIMIT  2u  /* 以负向限位为零点回零 */
#define UR42_HOME_DONE      4u  /* 读值==4: 回零完成 */
/* 75 状态字位 */
#define UR42_STS_OVERCUR    0x0001u  /* bit0 过流 */
#define UR42_STS_OVERVOLT   0x0002u  /* bit1 过压 */
#define UR42_STS_INPOS      0x0004u  /* bit2 到位(人机以此判电机空闲) */
#define UR42_STS_FORLIM     0x0010u  /* bit4 正限位 */
#define UR42_STS_REVLIM     0x0020u  /* bit5 负限位 */
#define UR42_STS_PULSEDNE   0x0080u  /* bit7 内部脉冲发送完成 */
/*@AI 2026.11.04.175307//xi.hy.AI//批1: 加速度出厂默认宏删除——66/67 不再写(人机通道表无0067/0068从不写加速度; 原开机全量下发会冲掉现场经reg90保存的调参值) */

/*---------- 与从站镜像交换的 RAM 数据结构(字段序=寄存器序, 整区 memcpy) ----------*/
typedef struct
{
	uint16_t wVelL;    /* 64 运行速度低 16bit(pulse/s) */
	uint16_t wVelH;    /* 65 运行速度高 16bit */
} StUsart3Data_Vel;   /*@AI 2026.11.04.175307//xi.hy.AI//批1拆区: 只写速度区 @64 */

typedef struct
{
	uint16_t wDistL;   /* 68 行程低 16bit(pulse) */
	uint16_t wDistH;   /* 69 行程高 16bit */
} StUsart3Data_Dist;  /*@AI 批1拆区: 只写行程区 @68(66/67加速度永不触碰=对齐人机) */

/*@AI 2026.11.12.183000//xi.hy.AI//拆区: reg70与reg71分离为两个独立单字区, UR42拒绝reg70+reg71的0x10块写帧(dongle 0x06单写验证能动, ARM 0x10块写不动) */
extern uint16_t g_wUsart3MoveCmd; /* 70 运动命令(业务写 0~5; 从站执行后读回 6) */
extern uint16_t g_wUsart3HomeCmd;  /* 71 回零命令(业务写 1/2; 完成读回 4) */

typedef struct
{
	uint16_t wStatus;  /* 75 设备状态字(轮读自动刷新, 位定义见上) */
} StUsart3Data_RO;    /* 只读状态区 @75 */

typedef struct
{
	uint16_t wPosL;    /* 39 规划位置脉冲总数低 16bit */
	uint16_t wPosH;    /* 40 规划位置脉冲总数高 16bit */
} StUsart3Data_Pos;   /*@AI 2026.11.04.175307//xi.hy.AI//批1: 只读位置区 @39(开环规划编码器, 人机rPosCur同源) */

extern uint16_t g_wUsart3Enable;       /* 区0 使能镜像(UR42 寄存器6; Init 置 1=维持上电默认使能; 0→1序列=手册reg6清故障) */
extern uint16_t g_wUsart3ModeLock;     /*@AI 2026.11.04.175307//xi.hy.AI//批1: 区3 模式锁镜像(72, 恒0=增量模式) */
extern StUsart3Data_Vel g_stUsart3Data_Vel;  /*@AI 批1拆区 */
extern StUsart3Data_Dist g_stUsart3Data_Dist;/*@AI 批1拆区 */
extern StUsart3Data_RO g_stUsart3Data_RO;
extern StUsart3Data_Pos g_stUsart3Data_Pos;  /*@AI 批1位置区 */
extern uint16_t g_wUsart3AlarmRO;/*@AI 2026.11.16.100906//xi.hy.AI//补漏: 1215版加reg60报警码镜像(usart3_comm.c:286)时漏加extern, 1319版起modbus485.c(H5守卫段)使用报undeclared, H5实际自1319起编译失败(无elf), 无头编译多配置结果行分散曾掩盖 */
extern uint16_t g_wUsart3EncPulseRO;/*@AI 2026.11.16.100906//xi.hy.AI//补漏: 批3reg11编码器镜像, 现仅usart3_comm.c内部使用, 声明随同族RO镜像一并公开(诊断口/后续批可用) */

/*---------- 光纤行走业务配置(人机版语义平移, 真机标定后可调) ----------*/
#define USART3_FIBER_TASK_CYCLE      50u    /* 运动状态机节拍 ms(人机策略 300ms 的提频) */
#define USART3_FIBER_VELRAMP_CYCLE   300u   /* 速度模式调速节拍 ms(保持人机 300ms, 软件梯形保真) */
#define USART3_FIBER_TASK_TIMEOUT    3000u  /* 阶段超时 ms(等启动/参数确认/停止确认共用的 3s 保底, 人机 10 周期×300ms) */
#define USART3_FIBER_DWELL_TICKS     7u     /*@AI 2026.11.04.175307//xi.hy.AI//批1: 收口驻留拍数(7×50ms=350ms, 保主站轮询周期内可见666/777; 人机原版666可见约300ms, 有意差异) */
#define USART3_FIBER_VEL_START       5.0f   /* 速度模式起始速度 mm/s(人机 VEL_START=5) */
#define USART3_FIBER_DIS_CONSTVEL    5.0f   /* 起始速度匀速段距离 mm(人机 DIS_CONSTVEL=5) */
#define USART3_FIBER_TIME_ACC        2000.0f/* 目标速度爬升时间 ms(人机 TIME_ACC=2000) */
#define USART3_FIBER_DIR_FLIP        1      /* 方向翻转(人机 i_xDir=1 硬编码: 位置/速度符号统一取反) */
/*@AI 2026.11.04.175307//xi.hy.AI//批1: 换算参数宏降级为默认值(改名_DEF), 运行时经 SetConv 由主站0135/0136下发(<=0兜底)——消灭编译期写死的机构差异 */
#define USART3_FIBER_PULSE_PER_CYCLE_DEF 6000u  /* 脉冲/圈默认(人机 iPulsePerCycle 兜底 6000) */
#define USART3_FIBER_MM_PER_CYCLE_DEF    40.0f  /* mm/圈默认(人机 iDistancePerCycle/100 兜底 40) */
#define USART3_FIBER_POS_MAX_MM      10000.0f /* 定长行程幅值上限 mm(入口校验, 超/NaN/Inf 拒收) */
#define USART3_FIBER_VEL_MAX_MMS     1000.0f  /* 速度幅值上限 mm/s(入口校验, 超/NaN/Inf 拒收) */

/*---------- 光纤行走状态机状态值(人机 iCtlSts 同构; 666/777 缩放为 66/77 适配 uint8_t) ----------*/
#define FIBER_ST_IDLE       0u   /* 空闲 */
#define FIBER_ST_PARAM      10u  /* 参数已填, 等参数区写出确认(backup 追平, 3s 保底) */
#define FIBER_ST_WAIT_GO    20u  /* 命令字已填, 等启动(状态字到位位消失) */
#define FIBER_ST_RUN        30u  /* 运动中, 等完成(到位位恢复); 速度模式含软件梯形调速 */
#define FIBER_ST_HOME_WAIT  42u  /* 回零进行中(RW 区读回 wHomeCmd==4 判完成) */
#define FIBER_ST_HOME_SETTLE 44u  /*@AI %s//xi.hy.AI//批3: 回零完成判稳测距态(原版xFlag_HomeToDisRun尾窗同义: 连续2x100ms位移<=2脉冲或2.4s兜底) */
#define FIBER_ST_STOP_WAIT  50u  /* 停止已填+抢占重发, 等命令区写出确认(backup 追平; 失联时保持本态等重连补写) */
#define FIBER_ST_DONE       66u  /* 完成(人机 666 收口态的缩放) */
#define FIBER_ST_TIMEOUT    77u  /* 超时(人机 777 的缩放) */

/*---------- 状态缓存(对外只读, 由状态字轮读+状态机刷新) ----------*/
typedef struct
{
	uint8_t  xLinkOk;      /* 链路正常(通讯层 ConnectOk 镜像) */
	uint8_t  xOverCur;     /* 75.bit0 过流 */
	uint8_t  xOverVolt;    /* 75.bit1 过压 */
	uint8_t  xInPos;       /* 75.bit2 到位(=电机空闲) */
	uint8_t  xForLimit;    /* 75.bit4 正限位 */
	uint8_t  xRevLimit;    /* 75.bit5 负限位 */
	uint8_t  xPulseDone;   /* 75.bit7 脉冲发送完成 */
	uint16_t wHomeCmd;     /* 寄存器 71 读值镜像(4=回零完成; 3181.05回零完成灯直判本值==4——@AI 2026.11.16.110441//xi.hy.AI//灯改直判: 原独立变量xHomeDoneLamp任何运动受理即清致自动返回把灯冲成一闪, 用户定: 灯=UR42回零状态本体, 运动/返回不灭, 下次回零命令才灭, 上电完成态自动亮) */
	uint8_t  byMoveState;  /* 运动状态机镜像(FIBER_ST_*) */
	uint8_t  byLastResult; /* 上一任务结果: 0 无/1 成功/2 超时/3 人工停止/4 拒收(条件不满足或参数错)/5 限位拦截/6 故障(过流过压/失联) */
} StUsart3FiberSts;

/*---------- 通讯层接口(沿用上版架构) ----------*/
void KS_Usart3Modbus_Init(void);  /* 4 区镜像轮询初始化(含 TIM4) */
void KS_Usart3Modbus_Poll(StGlobalParam* i_pstStGlobalParam);  /* 4 区轮询(主循环调用); 收本地结构体指针供上报镜像填充 */

/*---------- 光纤行走业务统一接口 ----------*/
/*@AI 2026-09-05 用户要求封装为单函数入口。命令码与 UR42 运动指令值(寄存器70)/人机模式字
 * (iRunMode)同构: 0 停止/1 连续/2 定长/3 正回零/4 负回零/5 立即停。
 * 调用为非阻塞"请求-受理"式: 返回 0=已受理(状态机下拍异步执行), 1=忙拒/参数错
 * (忙=上一任务未收口, 含停止未确认期间; 参数错=NaN/Inf/超幅值上限/定长行程为 0)。
 * 接口契约(2026-09-05 Codex 评审#7): 仅限主循环上下文调用——请求槽为多个 volatile 字段
 * 非原子写入, 中断/多任务上下文调用会出现类型/方向/速度错配的混合请求。
 * 速度语义(评审#5 勘误): 负值=反向运动(不是默认正向); 仅幅值为 0 时用默认 40mm/s; 传 0 ≠ 停! */
#define FIBER_CMD_STOP       0u  /* 减速停止(参数不用) */
#define FIBER_CMD_VEL        1u  /* 连续运动(f_iVel_mm_s 带符号 mm/s: 正=正向/负=反向; 幅值 0 用默认 40) */
#define FIBER_CMD_POS        2u  /* 定长运动(f_iPos_mm 带符号 mm(幅值 0 拒收); f_iVel_mm_s 速度幅值, 幅值 0 用默认 40) */
#define FIBER_CMD_HOME_FOR   3u  /* 正限位回零(参数不用) */
#define FIBER_CMD_HOME_REV   4u  /* 负限位回零(参数不用) */
#define FIBER_CMD_STOP_IMMI  5u  /* 立即停止(参数不用) */
#define FIBER_CMD_SERVO_OFF  6u  /*@AI 2026.11.04.175307//xi.hy.AI//批1: 伺服脱机(使能←0, 电机自由; 人机xDisableOffline开关, 脱机可手扳皮带) */
#define FIBER_CMD_SERVO_ON   7u  /*@AI 批1: 伺服在线(使能←1; 0→1沿=手册reg6清故障序列, 过流/过压后免断电恢复) */

uint8_t KS_Usart3Fiber_Cmd(uint8_t i_byCmd, float f_iPos_mm, float f_iVel_mm_s);/*@AI 统一命令入口(仅主循环上下文) */
const StUsart3FiberSts* KS_Usart3Fiber_GetSts(void); /* 状态查询(返回缓存指针, 只读) */
void KS_Usart3Fiber_SetConv(uint16_t i_wPulsePerCycle, float f_iMmPerCycle);/*@AI 2026.11.04.175307//xi.hy.AI//批1: 运行时换算参数(主站0135/0136, <=0兜底默认) */
float KS_Usart3Fiber_GetPosCur(void);/*@AI 2026.11.17.160000//当前位置真实值mm(不换算不饱和, 换算只在发送边界——见1632用户架构定版) */
uint16_t KS_Usart3Fiber_GetCtlStsHmi(void); /*@AI 批1: 人机值域状态字(0/1/2/10/11/20/21/30/31/666/777; STOP_WAIT报0=对齐人机按停行为, 联调核对项) */
void KS_Usart3Fiber_ParseMasterCmd(uint16_t i_wDirAndMode, float f_iVelMmS, float f_iPosMm);/*@AI 2026.11.06.143305//xi.hy.AI//批1入口1: 主站命令解析(wDirAndMode低8方向/高8模式, 电平语义) */
/*@AI 2026.11.07.145822//xi.hy.AI//批2入口2: 人机按钮位字(data_RW 3182)位定义——前缀 FIBERBTN_ */
#define FIBERBTN_LEFT       0x0001u  /* bit0 左走(电平: 按住走/松开停) */
#define FIBERBTN_RIGHT      0x0002u  /* bit1 右走(电平) */
#define FIBERBTN_POS_GO     0x0004u  /* bit2 定长启动(边沿: ARM 执行后回写清零) */
#define FIBERBTN_HOME_FOR   0x0008u  /* bit3 正限位回零(边沿) */
#define FIBERBTN_HOME_REV   0x0010u  /* bit4 负限位回零(边沿) */
#define FIBERBTN_STOP       0x0020u  /* bit5 停止(边沿) */
#define FIBERBTN_STOP_IMMI  0x0040u  /* bit6 立即停(边沿) */
#define FIBERBTN_SERVO_OFF  0x0080u  /* bit7 伺服脱机开关(电平: 1=脱机 0=在线, 变化沿触发 reg6 清故障序列) */
/*@AI 2026.11.12.162420//xi.hy.AI//批3: 第二按钮字(新RW字)位定义 */
#define FIBERBTN2_BASE_CONFIRM  0x0001u  /* bit0 基准确认(边沿: ARM 记住, 下次回零测距后上报基准) */
#define FIBERBTN2_BASE_LOCATING 0x0002u  /* bit1 基准定位(电平: 镜像, 原版策略无消费仅清零, ARM 同款保留) */
#define FIBERBTN2_HOME_RET_EN   0x0004u  /*@AI 2026.11.12.164652//xi.hy.AI//批3增补(用户定): 自动返回使能=xEn_UseHomeToDisRun(电平1=启用, ARM默认1; 人机侧变量初值须设1否则上电即写关) */
#define FIBERBTN2_POS_CLOSED    0x0008u  /*@AI 2026.11.13.113540//xi.hy.AI//批4: 闭环位置模式(电平1=闭环reg11累计/0=开环reg39/40, 默认开环=上电/被刷自动回退现行方式) */
uint16_t KS_Usart3Fiber_ParseHmiBtn(uint16_t i_wBtn, uint16_t i_wDisMm, float f_iVelMmS);/*@AI 批2入口2: 人机按钮解析, 返回已消费的边沿位掩码(调用方回写清零) */
uint16_t KS_Usart3Fiber_ParseHmiBtn2(uint16_t i_wBtn2);/*@AI 2026.11.12.162420//xi.hy.AI//批3: 第二按钮字(基准确认边沿/基准定位电平), 返回已消费位掩码 */
uint8_t KS_Usart3Fiber_ConsumeBasePosEvt(float* o_rValMm);/*@AI 2026.11.12.162420//xi.hy.AI//批3: 基准上报事件消费(读走即清, 值=回零测距mm) */
void KS_Usart3Fiber_SetDbgMode(uint8_t i_xDbg);/*@AI 2026.11.12.162420//xi.hy.AI//批3: 调试模式喂入(3181.10, 门控自动返回) */
uint8_t KS_Usart3Fiber_ConsumeLocClear(void);/*@AI 2026.11.13.111530//xi.hy.AI//批3勘误: 定位标志清除事件消费(迁离变化触发路径) */

/*---------- 诊断与计时(沿用既有命名, gdb 熟悉; TIM3 10ms 中断递增) ----------*/
extern uint16_t g_aUsart3MbSendCnt, g_aUsart3MbRecvCnt, g_aUsart3MbErrCnt, g_aUsart3MbTimeoutCnt;
extern uint8_t  g_xUsart3MbConnectOk;
extern volatile uint16_t g_wUsart3CommTimer;    /* TIM3 中断递增(轮询计时/业务节拍时间基) */
extern volatile uint16_t g_wUsart3TimeoutTimer; /* TIM3 中断递增(帧应答超时计时) */

#endif /* BSP_CPU_H5 */

#endif /* USART3_COMM_H_ */
