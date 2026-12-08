/*
 * usart3_comm.c
 *
 * @AI 2026-08-26 串口3(USART3)通讯模块实现——硬件方式与串口2(Common/Modbus485_Master/modbus485.c,
 * F4 方式)完全一致(RS485 半双工 + 方向脚切换 + 1ms 延时定时器写首字节), 2026-09-04 由"全双工直发"
 * 改回, 逐分支对齐 485 的 USART2_IRQHandler/TIM2_IRQHandler:
 *   1) 进中断先查 g_xInitUsart3Queue: TRUE 则做一次队列清零(485 同结构; 差异——485 的该标志恒 FALSE
 *      为死代码, 本模块上电置 TRUE 使其真正生效, 免去外部显式初始化调用);
 *   2) RXNE 分支: 读接收寄存器→算写索引→满则丢+计数/有空位则写入+更新写指针(与 485 逐行对应);
 *   3) TC 分支: 清 TC→已发计数+1→NeedSendNum<=SendNum_Act 判一帧完成(置 g_xUsart3DataSendDne、
 *      USART3_TX_EN 切方向回接收、计数清零)→否则索引合法检查后续发下一字节(与 485 逐行对应);
 *   4) ORE 分支: 清标志+读接收寄存器+计数(与 485 对应; 485 原文 g_uiORECnt+=g_uiORECnt 系自身赋值
 *      不增值的疑似笔误, 本模块修正为 +1)。
 * 发送启动(对应 485 的 KSStartSendBuffByIRQ + TIM2_IRQHandler 发首字节):
 *   USART3_TX_EN(USART3_TX_LEVEL) 切发送方向 → __HAL_TIM_ENABLE(&htim4) 启动 1ms 单次延时
 *   → TIM4_IRQHandler 写首字节(SendNum_Act 保持 0) → TC 链续发 → 完成切回接收。
 *   延时定时器用 TIM4 而非共用 TIM2: TIM2 为串口2 的 485 发送延时独占, 两总线并发发送时共用
 *   会出现"定时器到期写错对方首字节"的互踩, TIM4 完整镜像 TIM2 的 1ms 配置/单次触发/UIE 先使能语义。
 * 方向脚: PB9(USART3_TX_EN, 用户 2026-09-04 提供), 高=发送/低=接收, .ioc/main.h/gpio.c 三处按 F4 的
 * RS485_TX_EN 同款配置(见 usart3_comm.h 方向控制节注释)。
 * 硬件前提(H5, usart.c 已完成): USART3@115200, PC10=TX/PC11=RX, 时钟源 PCLK1, 中断已使能。
 */

#include "usart3_comm.h"
#include <string.h>/*memset(结构体复位)显式引入, 不依赖 HAL 头间接带入*/

#if BSP_CPU_H5

/*@AI 共用函数 extern 声明: 复用 modbus485.c 的队列初始化原语(签名见其实现),
 * 不 include modbus485.h——那是整个 485 业务头, 引入会带来无关耦合 */
extern void KS_InitQueue(uint32_t i_dwQueueAdrSa, int16_t i_iQueueLen, int16_t* i_piQueueSa, int16_t* i_piQueueEd);

extern UART_HandleTypeDef huart3;/*@AI usart.c(H5 工程)定义的串口3句柄*/

/*==================== 全局量定义(与 485 顶部全局区一一对应, 命名加 Usart3 区分) ====================*/
/*@AI 2026-09-04 Codex 修复#9: ISR/主循环共享变量 volatile(见 .h 同步说明) */
uint8_t  g_abyUsart3Queue[USART3_QUEUE_NUM] = {0};     /*接收环形队列(中断写/主循环读)*/
volatile int16_t  g_iUsart3QueueSa = 0;                /*队列读指针(消费侧)*/
volatile int16_t  g_iUsart3QueueEd = 0;                /*队列写指针(中断侧)*/
volatile uint8_t  g_xInitUsart3Queue = 1;              /*队列自初始化标志@上电 TRUE→首次进中断完成清零(485 同结构, 见文件头说明)*/
volatile uint8_t  g_byUsart3QueueFullCnt = 0;          /*队列满丢弃计数(诊断)*/
uint8_t  g_abyUsart3SendBuff[USART3_SENDBUF_NUM] = {0};/*发送缓冲(业务填充→启动函数发出)*/
volatile uint16_t g_iUsart3NeedSendNum = 0;            /*本帧需要发送的个数(业务填充)*/
volatile uint16_t g_iUsart3SendNum_Act = 0;            /*实际发送的个数(TC 中断递增, 发完清零)*/
volatile uint8_t  g_xUsart3DataSendDne = 0;            /*一帧发送完成标志(完成置 TRUE, 业务查询后自行清零)*/
volatile uint16_t g_uiUsart3ORECnt = 0;                /*接收上溢(ORE)次数(诊断)*/
StUsart3DataComm g_stUsart3DataComm = {0};             /*通讯业务结构体实例(框架, 字段见头文件)*/

/*==================== USART3 专用 1ms 发送延时定时器(TIM4) ====================*/
TIM_HandleTypeDef htim4;/*@AI USART3 专属(不在 .ioc/tim.c): 485 用 TIM2 做发送前方向切换延时,
 *本模块镜像之用 TIM4——两总线并发发送时若共用 TIM2, 定时器到期会写错对方的首字节(见文件头说明)*/

/*@AI TIM4 初始化(镜像 485 的 MX_TIM2_Init + tim.c 修复语义):
 *  - PSC=100-1/ARR=1000-1: H5 定时器时钟 100MHz → 1ms(与 TIM2 完全相同);
 *  - 仅使能 UIE、不启动计数器(CEN 关)——静默等待 KS_Usart3StartSendBuffByIRQ 的
 *    __HAL_TIM_ENABLE 单次触发(与 tim.c 里 TIM2 的"启动 HardFault 修复"同一模式, 且避免
 *    初始化后立即向总线发一个 0x00 意外字节);
 *  - TIM4 未在 .ioc 中, tim.c 的 HAL_TIM_Base_MspInit 无 TIM4 分支(不冲突), 时钟与 NVIC 在此手动开。
 *由 KS_Usart3Modbus_Init() 自动调用。 */
void KS_Usart3TimInit(void)
{
	__HAL_RCC_TIM4_CLK_ENABLE();/*TIM4 时钟使能(.ioc 未配置, 手动开)*/

	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 100 - 1;       /*100MHz/100=1MHz 计数(与 TIM2 同, 见 tim.c 注释)*/
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.Period = 1000 - 1;         /*1MHz*1000=1ms 单次延时(与 TIM2 同)*/
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_Base_Init(&htim4) != HAL_OK)/*MspInit 无 TIM4 分支, 只做寄存器配置, 无副作用*/
		return;

	HAL_NVIC_SetPriority(TIM4_IRQn, 3, 3);/*优先级与 485 的 TIM2 一致(tim.c: TIM2 为 3,3)*/
	HAL_NVIC_EnableIRQ(TIM4_IRQn);

	/*@AI 2026.11.11.114800//xi.hy.AI//H5 TIM4 初始化期边沿竞态防御(冷启动必现, ST-Link 实测钉死):
	 *原次序"清UIF→使能UIE→使能NVIC"存在窗口: HAL SetConfig 的 UG 使 UIF 置位, 若清标志写与 UG 回沿同窗
	 *(或清后 UG 回沿再置位), UIE 使能瞬间 UIF&UIE 上升沿即向 NVIC 挂起——TIM4 中断在初始化期提前触发,
	 *空缓冲写出 0x00 杂散字节并自关 CEN; 且该窗口冷启动时序下必现(热复位时序不同而躲过, 与本工程
	 *TIM3/TIM2 同族病, main.c 已有同款防御)。实测指纹: CNT 冻结于 1/CEN=0/CC1-4IF 全置(SR=0x1E)/
	 *发送会话 NeedSendNum>0 而 SendNum_Act 恒 0/USART3 TC 自上电恒 0。防御(镜像 main.c TIM3 顺序):
	 *①NVIC 先行使能(此刻 UIE 未开, 任何 UIF 残留不产生挂起); ②SR 整体清零(rc_w0 写 0 清全部,
	 *  连 CC 标志一并清); ③最后才使能 UIE——此后 UIF&UIE 只能由真实计数溢出产生。 */
	htim4.Instance->SR = 0u;               /*清全部标志位(含 UG 残留 UIF 与杂散 CCxIF)*/
	__HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE); /*仅使能 UIE, 不启动计数器(置于 SR 清零之后)*/
}

/*@AI TIM4 中断服务函数——逐行镜像 485 的 TIM2_IRQHandler(modbus485.c):
 *1ms 到期写发送首字节(此时 SendNum_Act 保持 0, 首个 TC 到来时 +1)→自关定时器→清标志→
 *回读补投递(防"清标志与再次溢出同窗口时 UIF→NVIC 边沿丢失", 与 TIM2 修复同构) */
void TIM4_IRQHandler(void)
{
	if(__HAL_TIM_GET_IT_SOURCE(&htim4, TIM_IT_UPDATE) != RESET &&/*中断使能了*/
		__HAL_TIM_GET_FLAG(&htim4, TIM_FLAG_UPDATE))/*更新中断有效*/
	{
		/*@AI USART3 未初始化前 huart3.Instance==NULL, 直接写发送寄存器=写地址 0x28(只读区)
		 *-> BusFault 上访 HardFault(与 485 TIM2 同款守卫, H5 真机踩过的坑) */
		if(huart3.Instance != NULL)
			BSP_UART_TX(huart3.Instance) = g_abyUsart3SendBuff[0];/*写首字节(F4 DR/H5 TDR)*/

		__HAL_TIM_DISABLE(&htim4);/*单次语义: 计时器自关, 等下次发送时再使能*/
		__HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
		if(__HAL_TIM_GET_FLAG(&htim4, TIM_FLAG_UPDATE))/*清 UIF 后回读补投递(与 TIM2 修复同款)*/
			NVIC_SetPendingIRQ(TIM4_IRQn);
		HAL_TIM_IRQHandler(&htim4);
	}
}

/*@AI 启动一帧中断发送——与 485 的 KSStartSendBuffByIRQ 完全同构(F4 方式):
 *切 RS485 方向为发送 → 启动 TIM4 1ms 单次延时 → 首字节由 TIM4 中断写出(此处不直接写,
 *给收发器方向切换留出建立时间, 计数语义与 485 一致: SendNum_Act 保持 0, 首个 TC 到来时 +1)。
 *前提: 业务已填充 g_abyUsart3SendBuff 与 g_iUsart3NeedSendNum。*/
uint8_t KS_Usart3StartSendBuffByIRQ(void)
{
	if(huart3.Instance == 0)/*@AI 串口未初始化保护(与 485 模块的 Instance 判空守卫同思路)*/
		return 1;
	if(g_iUsart3NeedSendNum == 0 || g_iUsart3NeedSendNum > USART3_SENDBUF_NUM)/*帧长非法*/
		return 1;

	g_xUsart3DataSendDne = 0;/*清上一帧的完成标志, 开始新帧*/
	g_iUsart3SendNum_Act = 0;/*已发清零(首字节由 TIM4 中断发出, 计数保持 0, 与 485 一致)*/

	USART3_TX_EN(USART3_TX_LEVEL);/*切换为发送总线(方向脚未提供时为空操作, 见 usart3_comm.h)*/

	/*@AI 2026.11.11.114800//xi.hy.AI//TIM4 会话启动期边沿竞态防御(main.c TIM3 同款"清后回读+补投递"):
	 *若上一会话遗留 UIF 悬高(其上升沿已被 NVIC 锁存消费或丢失), 本拍 CEN 计数到 ARR 再置位时
	 *"已高的 UIF 再置位"不产生新边沿→TIM4 中断永不触发→会话挂死(实测 CNT 冻结/CEN 悬停形态)。
	 *防御: 每次启动前清零计数器并强制清 UIF, 清后回读若仍置位(窗口内新事件)则软件补投递,
	 *保证首字节写出中断必然到达。 */
	__HAL_TIM_SET_COUNTER(&htim4, 0);
	__HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
	if(__HAL_TIM_GET_FLAG(&htim4, TIM_FLAG_UPDATE))
		NVIC_SetPendingIRQ(TIM4_IRQn);

	__HAL_TIM_ENABLE(&htim4);     /*启动 1ms 延时, 到期由 TIM4_IRQHandler 写首字节(对应 485 启动 TIM2)*/

	return 0;
}

/*@AI 查询接收队列中未消费的字节数——环形差值算法与 485 的 KS_GetRecvData_Comm 内一致:
 *(Ed + 容量 - Sa) % 容量, 结果 0..容量-1 */
uint16_t KS_Usart3GetRecvNum(void)
{
	return (uint16_t)(((uint32_t)g_iUsart3QueueEd + USART3_QUEUE_NUM - (uint32_t)g_iUsart3QueueSa) % USART3_QUEUE_NUM);
}

/*@AI 从接收队列消费 1 字节(主循环调用): 0=成功 1=队列空/出口指针非法
 * 读指针前移语义与 485 队列一致: 先 +1 环回再取数(与入队侧"先 +1 再写"配对) */
uint8_t KS_Usart3ReadByte(uint8_t *o_pbyData)
{
	int16_t iSa = 0;

	if(KS_Usart3GetRecvNum() == 0)/*队列空*/
		return 1;
	if(o_pbyData == 0)/*出口指针保护*/
		return 1;

	iSa = g_iUsart3QueueSa + 1;/*读指针前移(环形回绕)*/
	if(iSa >= (int16_t)USART3_QUEUE_NUM)
		iSa = 0;
	g_iUsart3QueueSa = iSa;
	*o_pbyData = g_abyUsart3Queue[iSa];/*取出字节*/

	return 0;
}

/*@AI 串口3中断服务函数——机制与 485 的 USART2_IRQHandler(modbus485.c)逐分支一致,
 * 收发逻辑说明见文件头; 不调用 HAL_UART_IRQHandler(裸寄存器处理, 与 485 模式一致) */
void USART3_IRQHandler(void)
{
	uint8_t byRecBuff;
	int16_t index = 0;

	/*队列初始化, 标志控制@主要用于接收(与 485 的 g_xInitCycleQueue 机制同结构:
	 *上电 TRUE, 首次进中断把队列双指针与缓冲清零, 之后恒 FALSE 不再重复)*/
	if(g_xInitUsart3Queue)
	{
		KS_InitQueue((uint32_t)g_abyUsart3Queue,
					 (int16_t)sizeof(g_abyUsart3Queue),
					 (int16_t *)&g_iUsart3QueueSa,/*@AI 修复#9: volatile 显式 cast——KS_InitQueue 内一次性清零, 无并发窗口*/
					 (int16_t *)&g_iUsart3QueueEd);
		g_xInitUsart3Queue = 0;
		g_byUsart3QueueFullCnt = 0;
	}

	/*---- 接收分支: ISR/SR 的 bit5=RXNE(F4 SR/H5 ISR 位定义一致, 宏来自 bsp.h) ----*/
	if(((BSP_UART_SR(huart3.Instance) >> 5) & 0x1) == 1)
	{
		byRecBuff = (uint8_t)BSP_UART_RX(huart3.Instance);/*读接收寄存器(F4 DR/H5 RDR), 读动作自动清 RXNE*/

		/*将数据写入循环队列(算法与 485 逐行对应)*/
		index = g_iUsart3QueueEd + 1;/*计算写入的位置*/
		if(index >= (int16_t)USART3_QUEUE_NUM)/*非法值处理(环形回绕)*/
			index = 0;

		if(index == g_iUsart3QueueSa)/*队列满: 不更新写入位置|增加满计数(与 485 同策略, 最后一格留作判满用)*/
		{
			g_byUsart3QueueFullCnt += 1;/*记录满*/
		}
		else/*还有空位: 写入并更新队列写指针*/
		{
			g_abyUsart3Queue[index] = byRecBuff;
			g_iUsart3QueueEd = index;
		}
	}
	/*---- 发送分支: 一个字节完全移出(TC)@至少已经发送了一个 ----*/
	else if(__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TC) != 0)
	{
		/*@AI 2026-09-02 评审修复(低危#9): "发送会话存在"守卫——发送器使能后发出的 idle frame
		 *完成也会置 TC(usart.c 初始化时"清 TC→使能 TC 中断"之间存在时序缺口), 未启动发送时
		 *进本分支会把 g_xUsart3DataSendDne 虚假置 TRUE(0<=1 假判帧完成)。NeedSendNum 只在
		 *KS_Usart3StartSendBuffByIRQ 设置(必非 0), 为 0 即无发送会话, 跳过本分支。 */
		if(g_iUsart3NeedSendNum == 0)
		{
			/*@AI 2026-09-04 评审修复#3(严重): 必须先清 TC 再返回——原代码直接 return 不清标志,
			 *TC=1 且 TCIE=1 → ISR 退出即再 pending → 无限重入中断风暴死机(原注释自称"清标志后
			 *返回"但代码没清, 防御写法笔误)。触发源: usart.c"清TC→使能TCIE"窗口内置位的 idle-frame TC */
			__HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_TC);
			return;/*无发送会话的 idle-frame TC(不清业务状态)*/
		}

		/*清除发送完成标志位@准备发送下一个(与 485 同: 写 ICR 清 TC)*/
		__HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_TC);

		g_iUsart3SendNum_Act += 1;/*统计实际发送的个数@首个 TC 时首字节已发出, 计数语义与 485 一致*/

		if(g_iUsart3NeedSendNum <= g_iUsart3SendNum_Act)/*一帧发送完成(判定式与 485 同)*/
		{
			g_xUsart3DataSendDne = 1;/*发送完成标志(业务查询后自行清零; 对应 485 的 g_xDataSendDne)*/
			USART3_TX_EN(USART3_RX_LEVEL);/*@AI 切回接收状态(与 485 完成分支的 RS485_TX_EN(RECEIVE_EN_485) 对应;
									485 半双工专属动作, 2026-09-04 硬件层改回 F4 方式后本模块同构)*/
			g_iUsart3SendNum_Act = 0;/*发送完成清除实际发送计数(与 485 同)*/
		}
		else/*还没发完: 续发下一字节*/
		{
			if(g_iUsart3SendNum_Act >= 0 && g_iUsart3SendNum_Act < USART3_SENDBUF_NUM)/*索引合法性判断(与 485 同)*/
				BSP_UART_TX(huart3.Instance) = g_abyUsart3SendBuff[g_iUsart3SendNum_Act];
		}
	}
	/*---- 溢出分支: 接收上溢(中断处理不及时导致) ----*/
	else
	{
		if(__HAL_UART_GET_FLAG(&huart3, UART_FLAG_ORE) != 0)/*清除上溢中断(与 485 的 ORE 处理对应)*/
		{
			__HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_ORE);/*清标志*/
			(void)BSP_UART_RX(huart3.Instance);/*读一次接收寄存器完成清除序列*/
			g_uiUsart3ORECnt += 1;/*上溢计数@485 原文为 g_uiORECnt+=g_uiORECnt(自身赋值不增值的疑似笔误), 此处修正为 +1*/
		}
	}
}

/*==================== 光纤行走 UR42 步进业务层（2026-09-05 二次重构: 通讯沿用镜像轮询架构） ====================*/
/*@AI 2026-09-05 用户决策: 通讯沿用上版"RAM 数据结构 ↔ 从站寄存器"镜像轮询架构
 * (KS_Usart3Modbus_Init/Poll + KS_CheckRWSts_V2 差异写/轮读/写意图保护), 光纤行走控制逻辑
 * (人机月影Pro 脚本平移, 逆向留档 docs/ygwalk_hmi_reverse/)作为业务层只操作 RAM 结构。
 * UR42 寄存器分区(4 区):
 *   区0 WO  @6   1word 使能(Init 置 1=维持上电默认使能, 开机全量写后不变)
 *   区1 WO  @64  6word 速度/加速度/行程(加速度恒出厂默认, 差异机制保证只首次写出)
 *   区2 RW  @70  2word 运动/回零命令(读写——从站执行后寄存器自变 6/4, 轮读刷新 RAM/backup
 *               后业务再写同值即产生差异, 支持同向重复触发; 读回与业务写并发由既有
 *               "写意图保护"防覆盖)
 *   区3 RO  @75  1word 设备状态字(轮读刷新, 到位/限位/报警位源)
 * 开机行为: 与 485 同构的"主站为准"全量下发(RAM 初值=UR42 出厂默认值, 写出无副作用:
 * 使能 1 维持/速度行程默认/命令 0=停止状态维持)。 */

#include "modbus485.h" /* 获取 StData_Comm 类型 + LP_StRegisterAreaAttibute + 协议函数 */

/*@AI 2026-09-04 评审修复#1/#6(严重)·编译期契约锁: KS_GetRecvData_Comm 的环形运算(存量/回绕)
 *与 KS_PackDataToSend 的内部 memcpy 均硬用 modbus485.h 的编译期常量, 本模块队列/缓冲容量
 *必须与之一致, 单边改动立即在这里报错拦截(512/256 版本曾因此环形语义错位) */
#if USART3_QUEUE_NUM != CYCLEQUEUE_NUM
#error "USART3_QUEUE_NUM must equal CYCLEQUEUE_NUM (KS_GetRecvData_Comm ring-math contract)"
#endif
#if USART3_SENDBUF_NUM != SENDBUFF_NUM
#error "USART3_SENDBUF_NUM must equal SENDBUFF_NUM (KS_PackDataToSend memcpy contract)"
#endif

/*==================== 全局实例(业务直读直写, 与从站镜像) ====================*/
uint16_t g_wUsart3Enable = 1;/*@AI 区0 使能镜像: 初值 1=维持 UR42 上电默认使能(写 0 会脱机; 0→1序列=手册reg6清故障) */
uint16_t g_wUsart3ModeLock = 0;/*@AI 2026.11.04.175307//xi.hy.AI//批1: 区3 模式锁镜像(72, 恒0=增量, 开机写一次后差异机制静默) */
StUsart3Data_Vel g_stUsart3Data_Vel = {0};/*@AI 批1拆区: Init 填出厂默认速度 6000 */
StUsart3Data_Dist g_stUsart3Data_Dist = {0};/*@AI 批1拆区: Init 填出厂默认行程 6000(66/67加速度永不触碰) */
uint16_t g_wUsart3MoveCmd = 0;/*@AI 2026.11.12.183000//xi.hy.AI//拆区: reg70 单字(初值0=停止,写出无副作用) */
uint16_t g_wUsart3HomeCmd = 0;/*@AI 拆区: reg71 单字(初值0,写出无副作用) */
StUsart3Data_RO g_stUsart3Data_RO = {0};/*@AI 状态字(轮读自动刷新) */
uint16_t g_wUsart3AlarmRO = 0;/*@AI 2026.11.12.152312//xi.hy.AI//reg60报警码镜像(轮读自动刷新; 0无/1过流/2过压/3欠压/7位置超差闭环/11运放) */
uint16_t g_wUsart3EncPulseRO = 0;/*@AI 2026.11.12.162420//xi.hy.AI//批3: reg11编码器反馈位置镜像(轮读自动刷新, 单圈0~4000回绕) */
StUsart3Data_Pos g_stUsart3Data_Pos = {0};/*@AI 批1: 位置镜像(reg39/40 规划脉冲总数, 轮读自动刷新) */
uint16_t g_aUsart3MbSendCnt=0, g_aUsart3MbRecvCnt=0, g_aUsart3MbErrCnt=0, g_aUsart3MbTimeoutCnt=0;
uint8_t  g_xUsart3MbConnectOk = 0;
volatile uint16_t g_wUsart3CommTimer = 0;
volatile uint16_t g_wUsart3TimeoutTimer = 0;
/*@AI 2026.11.16.143000//xi.hy.AI//帧耗时测量代码已删(用户指示测完即删): 1603版DWT测量结论=帧耗时46.5~53.4ms
 *其中UR42固件应答延迟~46ms占92%(线时间仅1.3ms@115200+TIM4方向延时1ms), CPU实测100MHz(SystemCoreClock+TIM3墙钟锚双证),
 *BRR=868铁证115200; 推论: tick提速方案否决(瓶颈=从站应答延迟, tick归零节奏仍53ms/帧)
 *@AI 2026.11.17.113500//勘误: 原推论"正解=双源合成"未实施亦不再需要——真因是慢帧插入的长采样窗相位歧义, 终解=ENC纯流(1627) */

static StData_Comm g_stUsart3CommData;           /* 一个站、四个区 */
static uint8_t g_xUsart3MbWr=FALSE, g_xUsart3MbRd=FALSE, g_xUsart3NextReg=TRUE;
static uint8_t g_byUsart3CurRegIdx = 0xFF;
static uint8_t g_byUsart3RetryCnt = 0;
static uint8_t g_xUsart3ReSendFlag[USART3_REGAREA_NUM];/*@AI 离线重发标志(每区一个; 开机=离线态
 *→全 TRUE→首帧各区全量下发, "主站为准"语义与 485 同构) */
static uint8_t g_byUsart3FunCode = 0; /* 当前帧功能码(KS_PackDataToSend 回填) */
static uint8_t g_byUsart3RecvDataNum = 0; /* 期望接收字节数 */
static uint16_t g_wUsart3CurAdr = 0; /* 当前帧 Modbus 地址 */
static uint8_t g_byUsart3CurRegNum = 0; /* 当前帧寄存器数 */
/*@AI 2026-09-05 评审 R3(高危)·在途帧归属区快照: 原接收处理用轮转变量 g_byUsart3CurRegIdx 取区,
 * 而停止抢占会直接偷改它(:620)——在途读帧的应答被记到错误区(区3/区2 读应答污染区1 参数结构体,
 * 加速度 600000 被清零且全文件无业务写点、断电前永不自愈; 触发概率按停止约 50%, Task/Poll 同相
 * 50ms 门+接收处理被周期门拦在边界, 全槽易损)。修复: 组帧发送时快照区归属, 应答/超时处理一律
 * 用快照——与 g_wUsart3CurAdr/g_byUsart3CurRegNum(:526-527)的发送期快照模式同构。 */
static uint8_t g_byUsart3SessRegIdx = 0xFF; /* 在途帧的区归属(0xFF=无在途会话) */
/*@AI 2026-09-05 Codex 评审#1(严重)·写 ACK 对账缓冲: 在途写事务的实际发送 payload。
 * 问题: 原 ACK 成功后 KS_UpdateBackData 用"响应到达时的 RAM"更新 backup——运动命令在途时
 * 业务(如停止)改了 RAM, ACK 后 backup 被刷成新 RAM 值, 差异消失, 停止永不写出(电机持续运转)。
 * 修复: 发送时快照 payload, ACK 成功时 backup=payload(而非当前 RAM)——若 RAM 已变则
 * RAM≠backup 差异保持, 下轮自动重写, 更新不丢。 */
static uint8_t g_aUsart3TxPayload[MODBUS_VAR_MAX * 2] = {0};/* 在途写帧的实际字节 payload(小端) */
static uint8_t g_xUsart3TxIsWrite = 0;/* 当前在途帧是否写帧(读帧 ACK 不走 backup=payload 路径) */
static uint16_t g_wUsart3LastPollTick = 0;/*@AI 通讯 tick 时刻(差值法; 2026-09-05 改造: 不再清零
 *g_wUsart3CommTimer——该计时器滚动累计供业务层节拍共用时间基, 判定与旧版"清零比较"等价且抗回绕) */
/*@AI 2026.11.17.113500//xi.hy.AI//ENC纯流失速检出(1627): 双留痕临时代码已删(1624定位使命完成, 用户多次指示);
 *失速=100ms拍|Δacc|<=2脉冲(判稳同阈)连续3拍(300ms)——运动停转(完成/限位/故障),
 *置s_xFiberEncStall令调度退出纯流回慢扫描, STS恢复轮读仲裁收口; 位置恢复流动即自愈回纯流 */
static uint16_t s_wFiberStallTick = 0;    /* 失速检出节拍时刻(100ms) */
static int32_t  s_lFiberStallPrevAcc = 0; /* 失速差分基准(acc快照) */
static uint8_t  s_byFiberStillCnt = 0;    /* 连续静止拍数 */
static uint8_t  s_xFiberEncStall = 0;     /* 失速标志(调度ENC纯流退出条件) */
static uint8_t  s_byFiberPhantomCnt = 0;  /*@AI 2026.11.17.150000//幽灵运动看门狗计数(IDLE态位置流动持续时间) */
static float    s_rFiberHomeRetVel = 0.0f;/*@AI 2026.11.17.200000//1637: 人机设定速度缓存(自动返回用, ParseHmiBtn每拍刷新, 无效兜底40) */
/*@AI 2026.11.16.183000//xi.hy.AI//ENC提频1617版(分步保守设计, 吸取1610/1614全部教训):
 *①静止态(IDLE/判稳)慢区降频(CMD/HOME无差异跳过+STS≥5帧/POS·ALM≥20帧)→ENC自然独占帧(~50ms窗, 手移上限66.7→400mm/s);
 *②仅定长RUN段(g_xFiberIsVelMode==0)ENC隔帧优先(~100ms窗)——速度模式/PARAM/WAIT_GO/STOP_WAIT保持原调度(1610干涉及1611-1614勘误详见交接文档二十三节);
 *③方向先验消歧(1614反号版三证据验证): 运动事务中g_cFiberDir(FLIP后值)与编码器lD反号=真位移不回绕修正, 窗判定上限2000→4000;
 *④速度模式RUN保持原调度(手动点动记账超限可接受, 下批优化)——目标: 定长记账上限300ms/2000=66.7→100ms/4000=400mm/s(覆盖人机255全域) */
static uint16_t s_wUsart3LastStsFrame = 0;  /* STS 上次服务帧号(静止态降频判定) */
static uint16_t s_wUsart3LastPosFrame = 0;  /* POS 上次服务帧号 */
static uint16_t s_wUsart3LastAlmFrame = 0;  /* ALM 上次服务帧号 */
static uint16_t s_wUsart3LastEncFrame = 0;  /* ENC 上次服务帧号(定长RUN隔帧判定) */
static uint16_t s_wUsart3LastChFrame = 0;   /*@AI 2026.11.16.190500//CMD/HOME上次服务帧号(定长RUN降频, 两区共用) */
static StUsart3FiberSts g_stUsart3FiberSts;/*@AI 2026.11.16.183000//前向声明(带初始化定义在751行业务段): 1617调度引用byMoveState */
static uint8_t  g_xFiberIsVelMode;/*@AI 2026.11.16.183000//前向声明(定义在766行): 1617调度引用(定长RUN判定) */
static uint8_t  s_xPosClosedLoop;/*@AI 2026.11.17.113500//前向声明(定义在业务段批4处): 1627调度ENC纯流判据(仅闭环定长运动态纯流, 开环reg39/40无采样压力不入) */

static void KS_Usart3Fiber_Task(StGlobalParam* i_pstStGlobalParam);/*@AI 前向声明: 业务状态机(定义在 KS_Usart3Modbus_Poll 之后) */

void KS_Usart3Modbus_Init(void)
{
	KS_Usart3TimInit();/*@AI 串口3 专用 1ms 发送延时定时器(TIM4, 方向切换建立时间用, 见文件头)*/

	memset(&g_stUsart3CommData, 0, sizeof(g_stUsart3CommData));
	g_stUsart3DataComm.xCommEn = 1;/*@AI 与 485 开机行为保持一致: 使能恒 TRUE, 开机即轮询——
	 *总使能默认开; 字段保留作业务紧急停通讯开关(置 0 时 Poll 静默), 正常流程无需操作 */
	g_stUsart3CommData.byModbusId = USART3_MODBUS_ID;

	/*@AI RAM 初值=UR42 出厂默认(开机全量下发这些值, 对从站无副作用):
	 *速度 6000 pulse/s / 行程 6000 pulse。2026.11.04.175307//xi.hy.AI//批1: 加速度66/67不再写(人机从不写, 防冲现场经reg90保存的调参值); 新增模式锁72=0(增量)与位置镜像清零 */
	g_wUsart3Enable = 1u;
	g_wUsart3ModeLock = 0u;
	g_stUsart3Data_Vel.wVelL = 6000u;
	g_stUsart3Data_Vel.wVelH = 0u;
	g_stUsart3Data_Dist.wDistL = 6000u;
	g_stUsart3Data_Dist.wDistH = 0u;
	g_stUsart3Data_Pos.wPosL = 0u;
	g_stUsart3Data_Pos.wPosH = 0u;
	g_wUsart3MoveCmd = 0u;
	g_wUsart3HomeCmd = 0u;
	g_stUsart3Data_RO.wStatus = 0u;

	{	/* 区 0: 只写(使能 @6)。2026.11.04.175307//xi.hy.AI//批1: 索引常量化 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_EN];
		p->byType_RW = 1;  /* 只写 */
		p->byType_Data = 4; /* Holding Registers */
		p->xCommEn = 1;
		p->wModbusAdr = USART3_WO_EN_ADR;
		p->iRegisterNum = 1;
		p->dwDataAdrSa = (uint32_t)&g_wUsart3Enable;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[0];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 1: 只写(速度低字 @64)。2026.11.12.134158//xi.hy.AI//L/H拆单字区(原VEL区只写L, H>65535脉冲时永不写出) */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_VEL_L];
		p->byType_RW = 1;
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_WO_VEL_ADR;
		p->iRegisterNum = 1;/* 2026.11.12.190000: 0x10多字块写被UR42拒收, 单字写 */
		p->dwDataAdrSa = (uint32_t)&g_stUsart3Data_Vel.wVelL;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[USART3_REGIDX_VEL_L];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 2: 只写(速度高字 @65)。2026.11.12.134158//xi.hy.AI//新增: VEL_MAX=1000mm/s=15万脉冲>65535, 高字必须可写(静默区常态无差异不占拍) */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_VEL_H];
		p->byType_RW = 1;
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_WO_VEL_ADR + 1;
		p->iRegisterNum = 1;
		p->dwDataAdrSa = (uint32_t)&g_stUsart3Data_Vel.wVelH;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[USART3_REGIDX_VEL_H];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 3: 只写(行程低字 @68)。2026.11.12.134158//xi.hy.AI//L/H拆单字区; 66/67加速度永不触碰(人机无此通道) */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_DIST_L];
		p->byType_RW = 1;
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_WO_DIST_ADR;
		p->iRegisterNum = 1;/* 2026.11.12.190000: 单字写 */
		p->dwDataAdrSa = (uint32_t)&g_stUsart3Data_Dist.wDistL;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[USART3_REGIDX_DIST_L];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 4: 只写(行程高字 @69)。2026.11.12.134158//xi.hy.AI//新增(真机500mm案: >436.9mm=65535脉冲阈值, 高字不写则PARAM追平恒不等→777且残留意图连坐) */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_DIST_H];
		p->byType_RW = 1;
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_WO_DIST_ADR + 1;
		p->iRegisterNum = 1;
		p->dwDataAdrSa = (uint32_t)&g_stUsart3Data_Dist.wDistH;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[USART3_REGIDX_DIST_H];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 5: 只写(定长模式锁 @72)。批1: 开机写 0=增量, ACK 后差异机制静默, 防现场被调成绝对模式; 区号2026.11.12.134158 L/H拆区重排 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_MODE];
		p->byType_RW = 1;
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_WO_MODE_ADR;
		p->iRegisterNum = sizeof(g_wUsart3ModeLock) / 2u;
		p->dwDataAdrSa = (uint32_t)&g_wUsart3ModeLock;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[USART3_REGIDX_MODE];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 6: 读写(运动命令 @70, 仅1字)。2026.11.12.183000//xi.hy.AI//拆区: UR42拒收reg70+reg71的0x10块写(dongle单写能动/ARM块写不动), 拆为两个单字区; 区号2026.11.12.134158重排 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_CMD];
		p->byType_RW = 2;  /* 读写 */
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_RW_CMD_ADR;
		p->iRegisterNum = 1;
		p->dwDataAdrSa = (uint32_t)&g_wUsart3MoveCmd;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[USART3_REGIDX_CMD];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 7: 读写(回零命令 @71, 仅1字)。2026.11.12.183000//xi.hy.AI//新增拆区; 区号2026.11.12.134158重排 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_HOME];
		p->byType_RW = 2;  /* 读写 */
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_RW_HOME_ADR;
		p->iRegisterNum = 1;
		p->dwDataAdrSa = (uint32_t)&g_wUsart3HomeCmd;
		p->dwxNeedReSendAdr = (uint32_t)&g_xUsart3ReSendFlag[USART3_REGIDX_HOME];
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 8: 只读(状态字 @75)。批1: 索引 3→5; 区号2026.11.12.134158 L/H拆区重排 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_STS];
		p->byType_RW = 0;  /* 只读 */
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_RO_STS_ADR;
		p->iRegisterNum = sizeof(g_stUsart3Data_RO) / 2u;
		p->dwDataAdrSa = (uint32_t)&g_stUsart3Data_RO;
		p->dwxNeedReSendAdr = 0;/* 只读区无写重发 */
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 11: 只读(编码器反馈位置 @11)。@AI %s//xi.hy.AI//批3: 测距脉冲源(用户定案: 电机实际脉冲, 单圈4000, 不用规划脉冲reg39/40); 原版100ms累计+回绕补偿同款, 补偿改双向 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_ENC];
		p->byType_RW = 0;
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_RO_ENC_ADR;
		p->iRegisterNum = 1;
		p->dwDataAdrSa = (uint32_t)&g_wUsart3EncPulseRO;
		p->dwxNeedReSendAdr = 0;
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 10: 只读(报警码 @60)。@AI 2026.11.12.152312//xi.hy.AI//⑦拔线锁存案加装: UR42保护态(过压/欠压/过流/位置超差)手册注明仅断电可清, 使能0→1清障沿对保护级无效(实测), 报警码必须可见才能定位; 轮读自动刷新 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_ALM];
		p->byType_RW = 0;  /* 只读 */
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_RO_ALM_ADR;
		p->iRegisterNum = 1;
		p->dwDataAdrSa = (uint32_t)&g_wUsart3AlarmRO;
		p->dwxNeedReSendAdr = 0;/* 只读区无写重发 */
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	{	/* 区 9: 只读(规划位置 @39~40)。批1新增: 开环规划编码器, 人机 rPosCur 同源; 区号2026.11.12.134158重排 */
		LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_POS];
		p->byType_RW = 0;  /* 只读 */
		p->byType_Data = 4;
		p->xCommEn = 1;
		p->wModbusAdr = USART3_RO_POS_ADR;
		p->iRegisterNum = sizeof(g_stUsart3Data_Pos) / 2u;
		p->dwDataAdrSa = (uint32_t)&g_stUsart3Data_Pos;
		p->dwxNeedReSendAdr = 0;/* 只读区无写重发 */
		memset(p->awBackData, 0, sizeof(p->awBackData));
	}
	g_xUsart3NextReg = 1;
	g_byUsart3CurRegIdx = 0xFF;
	g_byUsart3SessRegIdx = 0xFF;/*@AI 评审 R3: 会话归属快照复位(无在途态)*/
	g_wUsart3LastPollTick = 0;
}

void KS_Usart3Modbus_Poll(StGlobalParam* i_pstStGlobalParam)
{
	uint8_t byRecBuff = 0;/*@AI 函数级声明: 接收/清残留共用*/

	/*@AI 光纤行走业务状态机(自带 50ms 节拍门控, 差值法; 只操作 RAM 镜像结构)。
	 * 前向声明于上方——状态机主体定义在本函数之后(业务段) */
	KS_Usart3Fiber_Task(i_pstStGlobalParam);

	/*@AI 总使能(默认开, 与 485 恒 TRUE 一致): 业务置 0 可紧急停通讯(静默不读不写) */
	if (!g_stUsart3DataComm.xCommEn) return;

	/* 周期判定(差值法: g_wUsart3CommTimer 滚动累计不清零, 与业务层共用时间基) */
	if ((uint16_t)(g_wUsart3CommTimer - g_wUsart3LastPollTick) < USART3_MODBUS_CYCLE) return;
	g_wUsart3LastPollTick = g_wUsart3CommTimer;

	/*@AI 与 485 同构的离线重发(modbus485.c:2603-2610): 掉线时周期性置各区重发标志,
	 *开机(ConnectOk=0)即触发首帧全量下发、掉线重连后再次全量重写——"主站为准"语义 */
	if (!g_xUsart3MbConnectOk)
	{
		uint8_t i;
		for (i = 0; i < USART3_REGAREA_NUM; i++)
			g_xUsart3ReSendFlag[i] = TRUE;
		/*@AI 2026-09-05 评审 R2(重放白名单): 区2 RAM 的稳态读回值(70 从站执行完自变 6/71 完成变 4)超出
		 *手册命令值域(70 有效 0~5/71 有效 1、2), 重连全量重发若原样写出=向从站写未定义值(回过零的系统
		 *每次重连必写 71←4; 若从站对 0x10 整帧做值校验回异常, 运动命令还会被姊妹寄存器拖累永不可达)。
		 *置重发标志处把非意图稳态值归零(不动业务意图值: 失联收口已把命令区清 0, IDLE 态无待写意图,
			6/4 只可能是轮读刷入的从站执行态)。归零后 RAM(0)≠backup(6/4) 差异→重连写 0=停止语义, 无害;*/
		if (g_wUsart3MoveCmd == UR42_MOVE_NONE)
			g_wUsart3MoveCmd = 0u;
		if (g_wUsart3HomeCmd == UR42_HOME_DONE)
			g_wUsart3HomeCmd = 0u;
	}

	/* 接收处理(等期望字节数到齐再解析, 与 485 的 KS_GetRecvData_Comm 一致) */
	if (g_xUsart3MbWr || g_xUsart3MbRd)
	{
		if (KS_Usart3GetRecvNum() >= g_byUsart3RecvDataNum && g_byUsart3RecvDataNum > 0)
		{
			/*@AI 2026-09-04 评审修复#2(严重): 删除原 for 循环预取——KS_GetRecvData_Comm 由参数
			 *Sa/Ed+队列本体自行取数消费(其参数1是纯输出, 485 的用法就是不预取直接传), 预取后再调
			 *形成二次消费→函数内看到队列已空→xDataRecvDne 永假→通讯空转。"队列够数"前置判定保留。*/
			uint8_t abyRecvData[RECEIVEBUFF_NUM] = {0};/*@AI 用 modbus485.h 的 RECEIVEBUFF_NUM 防 KS_GetRecvData_Comm 越写警告*/
			uint8_t xDataRecvDne = FALSE, byErrCode = 0;
			int16_t iRtn;

			iRtn = KS_GetRecvData_Comm(abyRecvData, g_byUsart3RecvDataNum,
				(int16_t *)&g_iUsart3QueueSa, (int16_t *)&g_iUsart3QueueEd, g_abyUsart3Queue,/*@AI 修复#9: volatile cast——函数入口即快照 Sa/Ed 到局部, 语义等价*/
				&byErrCode, &xDataRecvDne,
				USART3_MODBUS_ID, g_byUsart3FunCode, g_wUsart3CurAdr, g_byUsart3CurRegNum,
				TRUE, NULL);

			if (g_byUsart3SessRegIdx < USART3_REGAREA_NUM)/*@AI 评审 R3: 用发送期快照的区归属取区(非轮转变量,
				防停止抢占偷改轮转 idx 后在途帧 ACK 对账错区), 与 485 接收分支的 index 范围检查对称*/
			{
				LP_StRegisterAreaAttibute p = &g_stUsart3CommData.astStRegisterArea[g_byUsart3SessRegIdx];

				if (xDataRecvDne)
				{
					if (iRtn == 1) /* 写入成功: 备份值同步消除差异 */
					{
						/*@AI 2026-09-05 Codex 评审#1(严重): backup 取"实际发送的 payload"而非当前 RAM——
						 *运动命令在途时业务改了 RAM(典型: 停止), 若按 RAM 更新 backup 会吞掉这次更新
						 *(差异消失, 停止永不写出); 按 payload 对账后 RAM≠backup 差异保持, 下轮自动重写 */
						if (g_xUsart3TxIsWrite)
							memcpy(p->awBackData, g_aUsart3TxPayload, (size_t)p->iRegisterNum * 2u);
						else
							KS_UpdateBackData(p);/*防御: 非写帧误入(理论不达)*/
						g_xUsart3MbConnectOk = 1;/*@AI 评审修复#5(中危): 仅真成功(1/2)才清重试/置连通——
							原 xDataRecvDne=TRUE 即清, CRC 错(-6)/站号错(-1)等也误判链路好, 掉线判定被抑制*/
						g_byUsart3RetryCnt = 0;
						g_aUsart3MbRecvCnt++;
					}
					else if (iRtn == 2) /* 读取成功 */
					{
						/*@AI 评审修复#4(中危): 补 485 的"写意图保护"(modbus485.c 读分支 KS_DataCmp
						 *门禁同构)——RAM vs 备份有差异=业务正在改值待写, 丢弃读回值防覆盖写意图
						 *(原直接 memcpy 会把从站旧值盖掉未发出的新值且备份被同步, 写意图永久丢失)。
						 *对本业务的关键作用: 区2(70/71 命令)轮读与业务写命令字的竞态由此保护 */
						uint8_t xThrowDataRdBack = FALSE;
						if (p->byType_RW == 1 || p->byType_RW == 2)
						{
							if (KS_DataCmp(p))/*数据有变化=业务需要写入→本次读回丢弃*/
								xThrowDataRdBack = TRUE;
						}

						if (!xThrowDataRdBack)
						{
							/* 读回值写入结构体(与 485 的 memcpy(dwDataAdrSa, abyRecvData, ...) 一致) */
							memcpy((void*)p->dwDataAdrSa, abyRecvData, p->iRegisterNum * 2);
							KS_UpdateBackData(p);
						}
						g_xUsart3MbConnectOk = 1;
						g_byUsart3RetryCnt = 0;
						g_aUsart3MbRecvCnt++;
					}
					else /* 帧完整但校验/协议错(-1站号/-2从站异常/-3功能码/-4字节数/-6CRC): 只计错误 */
					{
						g_aUsart3MbErrCnt++;
					}
				}
				else if (iRtn < 0) /* 接收错误(防御分支: 够数前置判定下通常不达) */
				{
					g_aUsart3MbErrCnt++;
				}
			}

			/* 无论成功失败, 本帧结束 */
			g_xUsart3MbWr = 0; g_xUsart3MbRd = 0;
			g_xUsart3NextReg = 1;
			g_wUsart3TimeoutTimer = 0;
			g_byUsart3SessRegIdx = 0xFF;/*@AI 评审 R3: 会话收尾清归属快照(无在途态)*/
		}
		else if (g_wUsart3TimeoutTimer > USART3_MODBUS_TIMEOUT)
		{
			/* 超时(与 485 的 100ms 超时+连续 10 次判掉线一致) */
			g_aUsart3MbTimeoutCnt++;
			if (++g_byUsart3RetryCnt >= 10) g_xUsart3MbConnectOk = 0;
			g_xUsart3MbWr = 0; g_xUsart3MbRd = 0;
			g_xUsart3NextReg = 1;
			g_wUsart3TimeoutTimer = 0;
			g_byUsart3SessRegIdx = 0xFF;/*@AI 评审 R3: 会话收尾清归属快照(无在途态)*/
		}
		else return; /* 等待数据或超时 */

		/* 超时后清接收队列中的残留数据(防影响下一帧) */
		while (KS_Usart3ReadByte(&byRecBuff) == 0) {}
	}

	/*@AI 2026.11.12.134158//xi.hy.AI//轮转改扫描式(四区轮流为骨架, 与485的KS_GetNextRegister简化版):
	 *静默只写区(无重发标志且RAM=backup, 常态=使能/速度L/H/行程L/H/模式锁六个)不占拍直接跳过——
	 *原每区固定占一50ms拍, L/H拆区至10区后读类区(CMD/HOME/STS/POS)刷新被稀释到500ms;
	 *扫描后常态有效轮转=4区×50ms=200ms, 位置/状态刷新比拆区前(400ms)快一倍。
	 *跳过预判用无副作用的标志预读+KS_DataCmp——KS_CheckRWSts_V2 检查即清标志, 不可用于预判;
	 *只读/读写区恒有动作(读), 天然不被跳过; 掉线重连时各区标志全置, 全部重新占拍逐区补写。 */
	if (!g_xUsart3NextReg) return;
	if (g_xUsart3MbWr || g_xUsart3MbRd) return;

	LP_StRegisterAreaAttibute p;
	{
		uint8_t i;
		/*@AI 2026.11.16.183000//xi.hy.AI//ENC提频1617调度(分步保守, 见文件上方设计注):
		 *A. 定长RUN段ENC隔帧优先(距上次≥2帧即插队, 仅g_xFiberIsVelMode==0——定长RUN无周期写事务为安全区);
		 *B. 静止态(IDLE/判稳)慢区降频(CMD/HOME读写区无差异也跳过——1610勘误: 否则恒占帧饿死STS; STS≥5/POS·ALM≥20帧);
		 *C. 其余状态原扫描式不动(速度模式爬升/PARAM写事务/停止抢占全走原路径) */
		uint8_t bySt = g_stUsart3FiberSts.byMoveState;
		uint8_t byIdleLike = (uint8_t)(bySt == FIBER_ST_IDLE || bySt == FIBER_ST_HOME_SETTLE);
		/*@AI 2026.11.16.191500//xi.hy.AI//ENC提频扩展到全部运动态(勘误1618: 仅RUN段提频时WAIT_GO段
		 *电机已在跑而ENC仍300ms窗, 255mm/s×0.3s=7650counts超先验上限4000丢拍——真机+240定长只记+80mm/丢4拍;
		 *PARAM/WAIT_GO/RUN定长/HOME_WAIT/STOP_WAIT全进慢调度(CMD/HOME读回降频无碍: 双写判定走backup不走读帧;
		 *写差异帧不受降频影响——有差异恒优先), 速度模式保持原调度保护爬升(1610教训); 回零HOME_WAIT提频同时
		 *保测距途中不丢(rDis=终点-受理拍快照, 途中丢拍直接错测距) */
		uint8_t byEncBoost = (uint8_t)((bySt == FIBER_ST_PARAM || bySt == FIBER_ST_WAIT_GO ||
			bySt == FIBER_ST_RUN || bySt == FIBER_ST_HOME_WAIT || bySt == FIBER_ST_STOP_WAIT)
			&& !g_xFiberIsVelMode);
		uint8_t bySlowMode = (uint8_t)(byIdleLike || byEncBoost);
		/*@AI 2026.11.17.180000//xi.hy.AI//1635(用户批准): 命令事务期间恒纯流——
		 *真机第二案(560无负数版, 用户观察"电机转起来了位置才开始动"): 受理后电机启动要300~400ms
		 *(PARAM写参数+WAIT_GO发令), 这段静止满300ms即置失速→调度退出纯流降级扫描(ENC隔100~150ms),
		 *电机恰在降级窗启动, 255mm/s撞采样缝→跨圈混叠一次-40mm; 电机一动纯流恢复, 后面全对=净差40;
		 *修复: PARAM/WAIT_GO/RUN/HOME_WAIT/STOP_WAIT五态无条件纯流(静止判据只管非事务态: IDLE手扳/
		 *DONE·TIMEOUT减速尾巴仍按"动即纯流"); 启动仲裁不受影响(启动判定走位置基准), 停止/参数/双写
		 *走写优先探针不变 */
		uint8_t byEncPure = (uint8_t)(s_xPosClosedLoop &&
			((bySt == FIBER_ST_PARAM || bySt == FIBER_ST_WAIT_GO || bySt == FIBER_ST_RUN ||
			  bySt == FIBER_ST_HOME_WAIT || bySt == FIBER_ST_STOP_WAIT) || !s_xFiberEncStall));
		if (byEncPure)
		{
			uint8_t xWrPend = 0u;
			for (i = 0u; i < USART3_REGAREA_NUM; i++)
			{
				g_byUsart3CurRegIdx = (uint8_t)((g_byUsart3CurRegIdx + 1u) % USART3_REGAREA_NUM);
				p = &g_stUsart3CommData.astStRegisterArea[g_byUsart3CurRegIdx];
				if (!p->xCommEn)
					continue;
				if (p->byType_RW == 1u || p->byType_RW == 2u)
				{
					/*@AI 写事务探测(无副作用: 标志预读+KS_DataCmp, 与扫描跳过预判同款——
					 *KS_CheckRWSts_V2 检查即清标志不可用于预判); 环形起扫天然轮转公平,
					 *停止抢占对CurRegIdx的预置(偷改到CMD-1)在本探测同样一拍直达命令区 */
					uint8_t *pxNeedReSend = (uint8_t *)p->dwxNeedReSendAdr;
					if ((pxNeedReSend != NULL && *pxNeedReSend != 0u) || KS_DataCmp(p))
					{
						xWrPend = 1u;
						break;
					}
				}
			}
			if (!xWrPend)
			{
				if (bySt == FIBER_ST_HOME_WAIT && (uint16_t)(g_aUsart3MbSendCnt - s_wUsart3LastChFrame) >= 8u)
				{
					g_byUsart3CurRegIdx = USART3_REGIDX_HOME;
					s_wUsart3LastChFrame = g_aUsart3MbSendCnt;
				}
				else
				{
					g_byUsart3CurRegIdx = USART3_REGIDX_ENC;
				}
			}
		}
		else if (byEncBoost && (uint16_t)(g_aUsart3MbSendCnt - s_wUsart3LastEncFrame) >= 2u)
		{
			g_byUsart3CurRegIdx = USART3_REGIDX_ENC;
			s_wUsart3LastEncFrame = g_aUsart3MbSendCnt;
		}
		else
		{
		for (i = 0u; i < USART3_REGAREA_NUM; i++)
		{
			g_byUsart3CurRegIdx = (uint8_t)((g_byUsart3CurRegIdx + 1u) % USART3_REGAREA_NUM);
			p = &g_stUsart3CommData.astStRegisterArea[g_byUsart3CurRegIdx];
			if (!p->xCommEn)
				continue;
			if (p->byType_RW == 1u || (bySlowMode && p->byType_RW == 2u))
			{
				uint8_t *pxNeedReSend = (uint8_t *)p->dwxNeedReSendAdr;
				if ((pxNeedReSend == NULL || *pxNeedReSend == 0u) && !KS_DataCmp(p))
				{
					/*@AI 2026.11.17.131500//1630: RW区(CMD/HOME)静默由"永不读"改"≥20帧低频读"——
					 *纯流扩全状态后DONE驻留期可能仍在纯流(减速未停), 原靠DONE态全扫描把CMD backup刷回
					 *UR42自清值(6)的lifeline不可依赖; 低频读保证静止后backup≤1s内追平, 同向重复命令的
					 *差异机制永不断链; 刚退出纯流时LastChFrame久未更新→窗口已过→首拍即读,
					 *先于受理门(静止300ms)生效, 无竞速; 代价=常态每区1帧/s, 可忽略 */
					if (p->byType_RW != 2u ||
						(uint16_t)(g_aUsart3MbSendCnt - s_wUsart3LastChFrame) < 20u)
						continue;/* 静默只写区/低频窗内的读写区: 本拍无帧不占拍(1610勘误版+1630低频读) */
				}
			}
			if (bySlowMode)/*@AI 190500: byIdleLike→bySlowMode(静止+定长RUN), CMD/HOME降频使帧序可达STS */
			{
				uint16_t wNow = g_aUsart3MbSendCnt;
				if (g_byUsart3CurRegIdx == USART3_REGIDX_STS && (uint16_t)(wNow - s_wUsart3LastStsFrame) < 5u)
					continue;
				if (g_byUsart3CurRegIdx == USART3_REGIDX_POS && (uint16_t)(wNow - s_wUsart3LastPosFrame) < 20u)
					continue;
				if (g_byUsart3CurRegIdx == USART3_REGIDX_ALM && (uint16_t)(wNow - s_wUsart3LastAlmFrame) < 20u)
					continue;
				if (byEncBoost && (g_byUsart3CurRegIdx == USART3_REGIDX_CMD || g_byUsart3CurRegIdx == USART3_REGIDX_HOME)
					&& (uint16_t)(wNow - s_wUsart3LastChFrame) < 8u)
					continue;/*@AI 2026.11.17.113000//CMD/HOME降频5→8帧: 1625实测50ms拍下镜像刷新间隔仍50~100ms混合
						(慢帧挤ENC致100ms窗×255mm/s=2550>2000相位歧义, trace±2718窗实锤), 8帧使ENC:其他≈7:1,
						ENC间隔≈57ms均匀, 255×0.057=1450<2000全窗无歧义 */
			}
			break;/* 本拍命中动作区 */
		}
		if (i == USART3_REGAREA_NUM)
			return;/* 全轮无动作区(理论仅全禁用时) */
		if (g_byUsart3CurRegIdx == USART3_REGIDX_STS)
			s_wUsart3LastStsFrame = g_aUsart3MbSendCnt;
		else if (g_byUsart3CurRegIdx == USART3_REGIDX_POS)
			s_wUsart3LastPosFrame = g_aUsart3MbSendCnt;
		else if (g_byUsart3CurRegIdx == USART3_REGIDX_ALM)
			s_wUsart3LastAlmFrame = g_aUsart3MbSendCnt;
		else if (g_byUsart3CurRegIdx == USART3_REGIDX_CMD || g_byUsart3CurRegIdx == USART3_REGIDX_HOME)
			s_wUsart3LastChFrame = g_aUsart3MbSendCnt;/*@AI 190500: CMD/HOME服务帧号(定长RUN降频判定) */
		}
		p = &g_stUsart3CommData.astStRegisterArea[g_byUsart3CurRegIdx];
	}

	/* 判定读/写(复用 KS_CheckRWSts_V2: 重发标志 > RAM vs backup 差异 > 默认读) */
	{
		uint8_t byRWSts = KS_CheckRWSts_V2(p);
		uint8_t bySendNum = 0;

		if (byRWSts == 1) /* 写(数据差异或重发标志) */
		{
			/* 组帧(复用 KS_PackDataToSend, 与 485 的 xWr 分支一致) */
			uint8_t abyData_Wr[USART3_SENDBUF_NUM] = {0};/*@AI 评审修复#7(低): 清零初始化——函数内部全量 memcpy 走未填字节(不外发), 归零更稳*/
			memcpy(abyData_Wr, (void*)p->dwDataAdrSa, p->iRegisterNum * 2);
			if (KS_PackDataToSend(TRUE, 1, TRUE, USART3_MODBUS_ID,
				0, 0, p->wModbusAdr, p->iRegisterNum,
				abyData_Wr, g_abyUsart3SendBuff, &bySendNum,
				&g_byUsart3RecvDataNum, &g_byUsart3FunCode) != 0 || bySendNum == 0)
			{
				/*@AI 2026-09-05 Codex 评审(次要): 组帧失败/零长不启动发送——原直接挂起会话空等 200ms 超时*/
				g_aUsart3MbErrCnt++;
				return;
			}
			memcpy(g_aUsart3TxPayload, abyData_Wr, (size_t)p->iRegisterNum * 2u);/*@AI 评审#1: 快照实际发送 payload(ACK 对账) */
			g_xUsart3TxIsWrite = 1;
			g_xUsart3MbWr = 1;
			g_aUsart3MbSendCnt++;
		}
		else if (byRWSts == 2) /* 读 */
		{
			if (KS_PackDataToSend(FALSE, 1, TRUE, USART3_MODBUS_ID,
				p->wModbusAdr, p->iRegisterNum, 0, 0,
				NULL, g_abyUsart3SendBuff, &bySendNum,
				&g_byUsart3RecvDataNum, &g_byUsart3FunCode) != 0 || bySendNum == 0)
			{
				g_aUsart3MbErrCnt++;
				return;
			}
			g_xUsart3TxIsWrite = 0;
			g_xUsart3MbRd = 1;
			g_aUsart3MbSendCnt++;
		}
		else return; /* 无动作 */

		g_wUsart3CurAdr = p->wModbusAdr;
		g_byUsart3CurRegNum = p->iRegisterNum;
		g_iUsart3NeedSendNum = bySendNum;
		g_byUsart3SessRegIdx = g_byUsart3CurRegIdx;/*@AI 评审 R3: 发送时快照在途帧的区归属(接收/超时用它取区,
		此后轮转变量被停止抢占改写也不影响本帧 ACK 对账)*/
		if (KS_Usart3StartSendBuffByIRQ() != 0)/*@AI 2026-09-05 评审: 启动失败(串口未就绪/帧长非法)撤销会话——
		原不查返回值, 会话标志已置会空等 200ms 超时(与"组帧失败不置会话"的修复意图不一致); 差异仍在, 下轮自动重试*/
		{
			g_xUsart3MbWr = 0; g_xUsart3MbRd = 0;
			g_xUsart3NextReg = 1;
			g_byUsart3SessRegIdx = 0xFF;
			g_aUsart3MbErrCnt++;
			return;
		}
		g_wUsart3TimeoutTimer = 0;
		g_xUsart3NextReg = 0;
	}
}

/*==================== 光纤行走业务层（人机月影Pro 脚本平移, 只操作 RAM 镜像结构） ====================*/
/*@AI 工作方式与人机 MCGS 相同: 业务脚本只改通道变量(RAM), 通讯层(上方 Poll)负责与从站同步;
 * 命令的"只发一次"由差异机制保证(RAM=backup 即无差异不写), 同值重复触发由 RW 区读回
 * 从站自变值(70→6/71→4)刷新 backup 后再产生差异实现。
 * 状态机(人机 iCtlSts 同构): IDLE→PARAM(填参数等镜像写出)→WAIT_GO(等启动)→RUN(等完成/
 * 速度模式梯形调速)→DONE; HOME_WAIT(回零); 超时仅"等启动"段(人机同款)。 */

static StUsart3FiberSts g_stUsart3FiberSts = {0};/* 状态缓存(对外经 KS_Usart3Fiber_GetSts 只读) */

/*@AI 请求槽(volatile: 本次真机验证经 gdb 写入触发; 未来由人机按钮映射(485 HMI 链路)/
 * 主站命令映射写入——控制逻辑全部在 H5, 人机只是操作交互终端) */
static volatile uint8_t g_xUsart3ReqValid = 0; /* 请求待处理 */
static volatile uint8_t g_byUsart3ReqType = 0; /* 1=定长 2=速度 3=回零 4=停止 5=脱机 6=在线(批1) */
static volatile float   g_fUsart3ReqPos = 0.0f;/* 定长目标 mm(带符号) */
static volatile float   g_fUsart3ReqVel = 0.0f;/* 速度目标 mm/s(带符号) */
static volatile uint8_t g_byUsart3ReqDir = 0;  /* 回零方向 1=正限位 2=负限位 */
static volatile uint8_t g_xUsart3ReqImmi = 0;  /* 停止方式 0=减速 1=立即 */

/*运动上下文(受理请求时换算锁定)*/
static float    g_fFiberVelTar = 0.0f;  /* 目标速度 mm/s(绝对值) */
static float    g_fFiberVelCur = 0.0f;  /* 速度模式当前速度 mm/s(软件梯形) */
static int8_t   g_cFiberDir = 0;        /* 翻转后的运动方向 +1/-1(命令字选择依据) */
static uint8_t  g_xFiberIsVelMode = 0;  /* 1=速度模式(RUN 态调速) */
static uint16_t g_wFiberPhaseTimer = 0; /* 阶段计时 ms(参数延时/等启动超时, 差值法) */
static uint16_t g_wFiberLastTaskTick = 0;/* 任务节拍时刻(差值法) */
static uint16_t g_wFiberLastRampTick = 0;/* 调速节拍时刻 */
static uint16_t g_wFiberConstVelCnt = 0;/* 速度模式匀速段节拍计数 */
/*@AI 2026.11.04.175307//xi.hy.AI//批1新增: 位置/回零启动标志/收口驻留计数与上拍状态 */
static float    g_rFiberPosCur = 0.0f;   /* 当前位置 mm(规划编码器换算, ×(−1)方向翻转) */
static uint8_t  g_xFiberHomeStarted = 0; /* HOME_WAIT 已启动标志(3185 报 30/31 的区分) */
static uint8_t  g_byFiberDwellCnt = 0;   /* DONE/TIMEOUT 收口驻留计数 */
static uint8_t  g_byFiberPrevState = 0;  /* 上拍状态(驻留计数装填的沿检测) */

/*@AI 2026.11.12.162420//xi.hy.AI//批3: 回零测距/自动返回/基准上报 状态量 */
static int32_t  s_lUsart3PulseAcc = 0;     /* 编码器累计(回绕补偿后, 双向带符号) */
static uint16_t s_wUsart3EncPrev = 0;      /* reg11 上拍读值 */
static uint8_t  s_xUsart3EncInit = 0;      /* 首拍只记基准不累计 */
static uint16_t s_wUsart3EncTick = 0;      /* 100ms 累计节拍 */
static int32_t  s_lPulseHomeStart = 0;     /* 回零启动拍累计快照(原版wPulse_GoHome起始快照同义) */
static uint8_t  s_byHomeDirForRet = 0;     /* 回零方向(返回方向依据: 回正限位往负返) */
static int32_t  s_lSettlePrevAcc = 0;      /* 判稳窗上拍累计 */
static uint8_t  s_bySettleSteadyCnt = 0;   /* 连续静止拍数 */
static uint16_t s_wSettleTimer = 0;        /* 判稳窗计时ms(2.4s兜底) */
static uint16_t s_wSettleTick = 0;         /* 判稳100ms节拍 */
static uint8_t  s_xBaseConfirmPend = 0;    /* 基准确认挂起(人机边沿置位, 测距后消费) */
static uint8_t  s_xBasePosEvt = 0;         /* 基准上报事件(ConsumeBasePosEvt读走即清) */
static float    s_rBasePosValMm = 0.0f;    /* 基准值mm */
static uint8_t  s_xBaseLocating = 0;       /* 基准定位电平镜像(原版无消费, 保留) */
static uint8_t  s_xBaseLocClearPend = 0;   /*@AI 2026.11.12.171030//xi.hy.AI//批3: 上报后清定位位挂起(经consumed回写清HMI变量, 复原版xBasePosLocating=0/按钮隐藏) */
static uint8_t  s_xFiberDbgMode = 0;       /* 调试模式(3181.10, 门控自动返回) */
static uint8_t  s_xPosClosedLoop = 1;      /*@AI 2026.11.13.114710//xi.hy.AI//批4(用户定): 默认改闭环(reg11累计); .3位电平仍可覆盖, 开机镜像预置0x000C(.3+.2)维持 */
static uint8_t  s_xHomeRetEn = 1;          /*@AI 2026.11.12.164652//xi.hy.AI//批3增补: 自动返回使能(原版xEn_UseHomeToDisRun, 原为常量1, 用户定改人机可控; 默认1=开) */
static float    s_rPosStartMm = 0.0f;      /* 定长起点位置(距离达标旁路) */
static float    s_rPosTarMm = 0.0f;        /* 定长目标幅值mm(距离达标旁路) */
static float    s_g_rFiberMmPerCycle = (float)USART3_FIBER_MM_PER_CYCLE_DEF;/*@AI 2026.11.12.162420//xi.hy.AI//批3: 单圈距离镜像(SetConv同步, 编码器mm换算用) */

/*@AI 2026.11.12.162420//xi.hy.AI//批3: 进入回零判稳态(完成/超时两入口共用, 初始化判稳窗) */
static void KS_Usart3Fiber_EnterHomeSettle(void)
{
	g_stUsart3FiberSts.byMoveState = FIBER_ST_HOME_SETTLE;
	s_lSettlePrevAcc = s_lUsart3PulseAcc;
	s_bySettleSteadyCnt = 0u;
	s_wSettleTimer = 0u;
	s_wSettleTick = g_wUsart3CommTimer;
}

static uint8_t  g_xFiberCmdDblWr = 0;    /*@AI 2026.11.12.113000//xi.hy.AI//命令双写挂起: PARAM→WAIT_GO发令时置1, WAIT_GO观察到写#1已ACK(CMD区backup追平RAM)后置重发标志强制写#2并清零(破UR42"从6态收到新命令"冷却=隔次能动) */

/*@AI 节拍判定(差值法抗 uint16 回绕): 到期返回 1 并刷新时刻 */
static uint8_t KS_Usart3TickDue(uint16_t *io_pwLast, uint16_t i_wCycle)
{
	uint16_t wNow = g_wUsart3CommTimer;
	if ((uint16_t)(wNow - *io_pwLast) >= i_wCycle)
	{
		*io_pwLast = wNow;
		return 1;
	}
	return 0;
}

/*@AI 32 位拆 L/H(UR42 速度/行程跨两寄存器, 填入镜像结构) */
static void KS_Usart3Set32(uint16_t* o_pwLo, uint16_t* o_pwHi, uint32_t i_dwVal)
{
	*o_pwLo = (uint16_t)(i_dwVal & 0xFFFFu);
	*o_pwHi = (uint16_t)(i_dwVal >> 16);
}

/*@AI 2026.11.04.175307//xi.hy.AI//批1: 换算参数运行时化(默认150 pulse/mm; SetConv 由主站0135/0136下发, <=0兜底) */
static float g_rFiberPulsePerMm = (float)USART3_FIBER_PULSE_PER_CYCLE_DEF / USART3_FIBER_MM_PER_CYCLE_DEF;
void KS_Usart3Fiber_SetConv(uint16_t i_wPulsePerCycle, float f_iMmPerCycle)
{
	if (i_wPulsePerCycle == 0u)
		i_wPulsePerCycle = USART3_FIBER_PULSE_PER_CYCLE_DEF;
	if (!(f_iMmPerCycle > 0.0f))/*NaN(自反不等)/<=0 均兜底, 人机 70-74 行同款语义*/
		f_iMmPerCycle = USART3_FIBER_MM_PER_CYCLE_DEF;
	g_rFiberPulsePerMm = (float)i_wPulsePerCycle / f_iMmPerCycle;
	s_g_rFiberMmPerCycle = f_iMmPerCycle;/*@AI 2026.11.12.162420//xi.hy.AI//批3: 单圈距离镜像(编码器mm换算=mmPerCycle/4000) */
}
/*@AI mm/s → pulse/s(换算集中处) */
static uint32_t KS_Usart3MmToPulse(float f_iMm)
{
	return (uint32_t)(f_iMm * g_rFiberPulsePerMm);
}

/*@AI 状态字位解析 → 状态缓存(每任务拍刷新; wStatus 由区3 轮读自动更新) */
static void KS_Usart3Fiber_RefreshSts(StGlobalParam* i_pstStGlobalParam)
{
	uint16_t wSts = g_stUsart3Data_RO.wStatus;
	g_stUsart3FiberSts.xLinkOk = g_xUsart3MbConnectOk;
	g_stUsart3FiberSts.xOverCur   = (wSts & UR42_STS_OVERCUR)  ? 1 : 0;
	g_stUsart3FiberSts.xOverVolt  = (wSts & UR42_STS_OVERVOLT) ? 1 : 0;
	g_stUsart3FiberSts.xInPos     = (wSts & UR42_STS_INPOS)    ? 1 : 0;
	g_stUsart3FiberSts.xForLimit  = (wSts & UR42_STS_FORLIM)   ? 1 : 0;
	g_stUsart3FiberSts.xRevLimit  = (wSts & UR42_STS_REVLIM)   ? 1 : 0;
	g_stUsart3FiberSts.xPulseDone = (wSts & UR42_STS_PULSEDNE) ? 1 : 0;
	g_stUsart3FiberSts.wHomeCmd = g_wUsart3HomeCmd;

	/*@AI 2026.11.04.175307//xi.hy.AI//批1: 位置换算(人机 100ms 任务 118-119 行同款)——39/40 规划脉冲
	 *总数拼 32 位(H>32768 为负: 补码手工拼接) ÷ pulse/mm × (−1 方向翻转) */
	{
		int32_t iEncPosTotal;
		if (g_stUsart3Data_Pos.wPosH <= 32768u)
			iEncPosTotal = (int32_t)g_stUsart3Data_Pos.wPosH * 65536 + (int32_t)g_stUsart3Data_Pos.wPosL;
		else
			iEncPosTotal = (int32_t)(g_stUsart3Data_Pos.wPosH - 65536u + 1) * 65536
			             - (65536 - (int32_t)g_stUsart3Data_Pos.wPosL);
		g_rFiberPosCur = (float)iEncPosTotal / g_rFiberPulsePerMm * -1.0f;
	}

	/*@AI 2026.11.13.113540//xi.hy.AI//批4: 闭环位置模式——位置改用 reg11 编码器累计(批3测距同源 s_lUsart3PulseAcc,
	 *双向回绕补偿), 换算=counts×单圈mm/4000, 方向翻转与开环同款; 电机被手转位置照样准(物理真实);
	 *回零判稳完成时累计器重基(见HOME_SETTLE); 开环模式此分支不执行, 现行行为零改动 */
	if (s_xPosClosedLoop)/*@AI 2026.11.13.115820//xi.hy.AI//批4勘误(真机: 回零位置增大/右移减小=方向反): reg11编码器计数方向与命令侧reg39/40相反, 闭环分支不得再叠×(−1)(开环的翻转只对命令侧成立), 去翻后右移=增大/回零=减小 与开环显示口径一致 */
		g_rFiberPosCur = (float)s_lUsart3PulseAcc * (s_g_rFiberMmPerCycle / 4000.0f);

	/*@AI 2026.11.20.101000//xi.hy.AI//上报镜像自modbus485迁来(用户规则: 业务计算在业务模块, modbus485只搬运):
	 *报警灯=reg60≠0六类合一(锁存则保持到使能0→1清障沿); 位置=本体真值float mm; 状态机字(人机值域666/777等) */
	i_pstStGlobalParam->wAlarm_FiberMove = (g_wUsart3AlarmRO != 0u) ? 1u : 0u;
	i_pstStGlobalParam->rPosCur_FiberMove = g_rFiberPosCur;
	i_pstStGlobalParam->iStsSlave_FiberMove = KS_Usart3Fiber_GetCtlStsHmi();

	/*@AI 2026.11.20.110000//xi.hy.AI//人机显示导出(同规则: 计算留业务模块): 位置整数化+饱和; UR42状态/命令字拼装 */
	{
		float fPosHmi = g_rFiberPosCur;
		if (fPosHmi > 32767.0f)
			fPosHmi = 32767.0f;
		else if (fPosHmi < -32768.0f)
			fPosHmi = -32768.0f;
		i_pstStGlobalParam->iPosCurHmi_FiberMove = (int16_t)KS_ROUND_S(fPosHmi);
	}
	{
		uint16_t wUr42Sts = (uint16_t)(g_stUsart3Data_RO.wStatus & 0x00FFu);/*低8位reg75原样(过流/过压/到位/正负限/脉冲完成)*/
		KSSetDataBit(&wUr42Sts, (uint8_t)g_wUsart3Enable, 8);/*伺服使能*/
		KSSetDataBit(&wUr42Sts, g_xUsart3MbConnectOk, 9);/*链路状态(0138.09)*/
		i_pstStGlobalParam->wUr42Status_FiberMove = wUr42Sts;
	}
	i_pstStGlobalParam->wUr42Cmd_FiberMove = (uint16_t)g_wUsart3HomeCmd << 8 | (uint16_t)g_wUsart3MoveCmd;

	/*@AI 2026.11.20.113000//诊断组与命令读回导出(modbus485只抄送) */
	i_pstStGlobalParam->wU3_SendCnt_FiberMove = g_aUsart3MbSendCnt;
	i_pstStGlobalParam->wU3_RecvCnt_FiberMove = g_aUsart3MbRecvCnt;
	i_pstStGlobalParam->wU3_TimeoutCnt_FiberMove = g_aUsart3MbTimeoutCnt;
	i_pstStGlobalParam->wU3_ErrCnt_FiberMove = g_aUsart3MbErrCnt;
	i_pstStGlobalParam->wAlarmCode_FiberMove = g_wUsart3AlarmRO;
	i_pstStGlobalParam->wMoveCmdEcho_FiberMove = g_wUsart3MoveCmd;
	i_pstStGlobalParam->wHomeCmdEcho_FiberMove = g_wUsart3HomeCmd;

	/*@AI 2026.11.20.113000//wState三源合并自modbus485迁来(用户规则:计算在业务模块):
	 *A类(.0运行/.5回零完成/.7正限位/.1握手自保持)=本模块产出; C类(.8/.9/.10主站写)经邮箱在本地;
	 *B类(.6/.11人机写)由modbus485拉入块掩码同步进本地; 合并=(本地&0x0FC0保留B/C)|A; .10调试模式门控喂入 */
	KS_Usart3Fiber_SetDbgMode(KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove, 10));
	{
		uint16_t wArmSt = 0u;
		if (g_stUsart3FiberSts.byMoveState==FIBER_ST_PARAM || g_stUsart3FiberSts.byMoveState==FIBER_ST_WAIT_GO ||
			g_stUsart3FiberSts.byMoveState==FIBER_ST_RUN || g_stUsart3FiberSts.byMoveState==FIBER_ST_HOME_WAIT ||
			g_stUsart3FiberSts.byMoveState==FIBER_ST_STOP_WAIT)
			KSSetDataBit(&wArmSt, 1u, 0);/* .0 运行中 */
		if (g_stUsart3FiberSts.wHomeCmd == 4u)
			KSSetDataBit(&wArmSt, 1u, 5);/* .5 回零完成(直判reg71==4) */
		if (g_stUsart3FiberSts.xForLimit)
			KSSetDataBit(&wArmSt, 1u, 7);/* .7 正限位 */
		if (KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove, 1))
			KSSetDataBit(&wArmSt, 1u, 1);/* .1 握手透传自保持(主站清零经邮箱落本地) */
		i_pstStGlobalParam->wState_FiberMove = (i_pstStGlobalParam->wState_FiberMove & 0x0FC0u) | wArmSt;
	}
}

/*@AI 光纤行走状态机主任务(50ms 节拍, 由 KS_Usart3Modbus_Poll 每圈调用/内部自带节拍门控) */
static void KS_Usart3Fiber_Task(StGlobalParam* i_pstStGlobalParam)
{
	if (!KS_Usart3TickDue(&g_wFiberLastTaskTick, USART3_FIBER_TASK_CYCLE))
		return;

	KS_Usart3Fiber_RefreshSts(i_pstStGlobalParam);/* 先刷新状态缓存(本拍判定的数据基础) */

	/*@AI 2026.11.04.175307//xi.hy.AI//批1: 进入 DONE/TIMEOUT 的第一拍装填驻留计数(350ms 保主站轮询可见 666/777) */
	{
		uint8_t bySt = g_stUsart3FiberSts.byMoveState;
		if ((bySt == FIBER_ST_DONE || bySt == FIBER_ST_TIMEOUT) && bySt != g_byFiberPrevState)
			g_byFiberDwellCnt = USART3_FIBER_DWELL_TICKS;
		g_byFiberPrevState = bySt;
	}

	/*@AI 2026.11.17.111500//xi.hy.AI//累计节拍100→50ms(三天问题终根因): 255mm/s×100ms=2550counts>2000半圈
	 *→reg11单圈相位差分天然歧义(lD正负随机, 1624留痕实锤: ±2745交替序列求和恰=25000mod4000);
	 *50ms拍→255mm/s时窗位移1275<2000无歧义, 配方向先验理论上限~800mm/s; ENC帧率75%早已支持(批3的
	 *100ms是平移人机原版节拍, 铁证=慢速20/150一直全对+帧调度无罪) */
	if (KS_Usart3TickDue(&s_wUsart3EncTick, 50u))
	{
		if (s_xUsart3EncInit)
		{
			int32_t lD = (int32_t)g_wUsart3EncPulseRO - (int32_t)s_wUsart3EncPrev;
			/*@AI 2026.11.17.170000//xi.hy.AI//速度模型消歧(1634, 255/600只记560案根因修复, 替换1614方向先验):
			 *真机实锤: 命令双写的写#2是唯一落在"电机已达速"的写帧, 占帧造成100ms采样缝, 255×0.1s=2550>2000,
			 *跨圈边界的窗原始差分=真位移-4000(反号小值), 方向先验只放行同号大值、救不了反号混叠
			 *(1627"先验4000窗覆盖写帧间隙"的评估是错的, 一次-40mm=终值560/600、起步先见负数);
			 *修复: 运动事务中改用指令速度模型——期望位移/拍=±vel×(4000/mmPerCycle)×0.05s counts(vel取Vel L/H镜像,
			 *编码器方向与cDir恒反号), 候选{raw, raw±4000}取最接近期望者(数学覆盖一切单帧间隙腐败: 写#2/HOME读/未来缝隙);
			 *手移/回零(cDir=0, 1629清)/静止保持原±2000回绕; 减速段实际<指令仍在容差内不误判;
			 *1614先验三证据案历史: ①右移(cDir=-1)→acc增 ②左移(cDir=+1)→acc减 ③1611同号版反例 */
			{
				uint8_t bySt = g_stUsart3FiberSts.byMoveState;
				uint8_t xInMotion = (uint8_t)(bySt == FIBER_ST_PARAM || bySt == FIBER_ST_WAIT_GO ||
					bySt == FIBER_ST_RUN || bySt == FIBER_ST_HOME_WAIT || bySt == FIBER_ST_STOP_WAIT ||
					bySt == FIBER_ST_DONE || bySt == FIBER_ST_TIMEOUT);/*@AI 2026.11.17.180000//1635: 模型上下文扩到DONE/TIMEOUT
					(收口态cDir/vel镜像仍是本事务的, 减速尾巴若经非纯流窗也有模型兜底——双保险) */
				if (xInMotion && g_cFiberDir != 0)
				{
					int32_t lVelPulse = (int32_t)(((uint32_t)g_stUsart3Data_Vel.wVelH << 16) | g_stUsart3Data_Vel.wVelL);
					int32_t lExp = (int32_t)((float)lVelPulse / g_rFiberPulsePerMm
						* (4000.0f / s_g_rFiberMmPerCycle) * 0.05f);
					if (g_cFiberDir > 0)
						lExp = -lExp;
					/*@AI 2026.11.17.210000//1638符号门+幅值地板(500实测2×案终修): 原无条件最近候选在
					 *lExp>2000(速度>400)时, 把启动/减速/镜像停滞窗的小真值(≈0)错纠成真值+4000(虚构整圈,
					 *每窗+40mm)——500指令记940=2×实锤(启动~5窗+减速~7窗虚构), 255/400/60因lExp<=2000
					 *最近候选自然落回真值而精确, 边界恰400全对账; 修复=纠偏仅对"与期望反号且|lD|>500"的
					 *原始值生效(跨圈混叠唯一签名), 同号小值=加减速/停滞真值一律保留raw; 地板500挡减速回弹
					 *抖动误纠, 覆盖速度上限~780(再高straddle raw缩小到地板内, 超出实用域) */
					if (lD != 0 && ((lD < 0) != (lExp < 0)) && (lD > 500 || lD < -500))
					{
						int32_t lBest = lD;
						int32_t lBestD = lD - lExp;
						int32_t lCand;
						if (lBestD < 0)
							lBestD = -lBestD;
						lCand = lD + 4000;
						{
							int32_t lDelta = lCand - lExp;
							if (lDelta < 0)
								lDelta = -lDelta;
							if (lDelta < lBestD)
							{
								lBest = lCand;
								lBestD = lDelta;
							}
						}
						lCand = lD - 4000;
						{
							int32_t lDelta = lCand - lExp;
							if (lDelta < 0)
								lDelta = -lDelta;
							if (lDelta < lBestD)
							{
								lBest = lCand;
								lBestD = lDelta;
							}
						}
						lD = lBest;
					}
					/*@AI else: 同号/小幅/停滞=真值保留raw(模型路径不做±2000回绕——巡航同号>2000
					 *本身合法, 高速域由符号门+模型管) */
				}
				else
				{
					if (lD > 2000)
						lD -= 4000;
					else if (lD < -2000)
						lD += 4000;
				}
			}
			s_lUsart3PulseAcc += lD;
		}
		s_wUsart3EncPrev = g_wUsart3EncPulseRO;
		s_xUsart3EncInit = 1u;
	}

	/*@AI 2026.11.17.113500//xi.hy.AI//失速检出(ENC纯流配套, 设计注见变量簇): 纯流期间完成判定靠距离
	 *达标旁路, 失速窗只在其未达(正常完成之外: 限位/故障/意外停转)时把调度拉回慢扫描让STS开口——
	 *到位=完成/限位=拦截/报警=故障, 全部现成判定接管; 位置恢复流动即自愈回纯流 */
	if (KS_Usart3TickDue(&s_wFiberStallTick, 100u))
	{
		int32_t lD = s_lUsart3PulseAcc - s_lFiberStallPrevAcc;
		s_lFiberStallPrevAcc = s_lUsart3PulseAcc;
		if (lD < 0)
			lD = -lD;
		if (lD <= 2)
		{
			if (s_byFiberStillCnt < 3u)
				s_byFiberStillCnt++;
		}
		else
			s_byFiberStillCnt = 0u;
	}
	s_xFiberEncStall = (uint8_t)(s_byFiberStillCnt >= 3u);

	/*---- 1) 停止请求: 任何状态可打断, 最高优先 ----*/
	if (g_xUsart3ReqValid && g_byUsart3ReqType == 4)
	{
		g_xUsart3ReqValid = 0;
		g_wUsart3MoveCmd = g_xUsart3ReqImmi ? (uint16_t)UR42_MOVE_STOP_IMMI : (uint16_t)UR42_MOVE_STOP;
		/*@AI 2026-09-05 评审 R2: 停止帧绝不携带回零命令——区2 是整区写, 若 wHomeCmd=1/2 残留(回零请求
		 *已填但未写出, 或回零进行中), 停止帧会同帧把 71←1/2 重写给从站: 手册语义 70=0 退出回零、71=1
		 *启动回零, 同帧先退后启=急停反而(重新)启动回零, 反复按停止反复重启; 一并撤销回零意图(写 0 实证无副作用)*/
		if (g_wUsart3HomeCmd == UR42_HOME_FORLIMIT || g_wUsart3HomeCmd == UR42_HOME_REVLIMIT)
			g_wUsart3HomeCmd = 0u;
		/*@AI 2026-09-05 Codex 评审#2(高危): 停止从填入到总线写出最坏 ~200ms(四区轮转), 期间若
		 *已回 IDLE 可受理新请求并覆盖命令区(停止丢失)。修复: 进 STOP_WAIT——置命令区重发标志
		 *抢占轮转(下一 tick 即写区2), 收到写出确认(backup 追平, 评审#1 修复后对账可信)才回
		 *DONE 收口; 期间 state!=IDLE 天然拒绝新运动请求。 */
		g_xUsart3ReSendFlag[USART3_REGIDX_CMD] = TRUE;/*@AI 2026.11.12.113000//xi.hy.AI//批1区重排漏改修正: 字面量[2]重排后=行程区(命令区已从区2移到区4), 停止强制重写原打在DIST区; 常量归位 */
		g_byUsart3CurRegIdx = (uint8_t)((USART3_REGIDX_CMD + USART3_REGAREA_NUM - 1u) % USART3_REGAREA_NUM);/*@AI 2026.11.04.175307//xi.hy.AI//批1区重排: 抢占索引常量化, 下一 tick 直接轮到命令区; 2026.11.12.134158扫描式轮转下(区5模式锁静默跳过)同拍即达命令区 */
		g_wFiberPhaseTimer = 0;
		if (g_stUsart3FiberSts.byMoveState != FIBER_ST_IDLE)
			g_stUsart3FiberSts.byLastResult = 3;/* 人工停止 */
		g_stUsart3FiberSts.byMoveState = FIBER_ST_STOP_WAIT;
		return;
	}

	/*---- 1.4b) 伺服脱机/在线(2026.11.04.175307//xi.hy.AI//批1): 任何状态受理(脱机恰要在故障时可用,
	 *不查链路/到位/报警)。只写区0 使能镜像(差异机制自动写出): 脱机=0保持(电机自由, 可手扳皮带, 人机
	 *xDisableOffline 同款); 在线=1(0→1沿=手册 reg6 清故障序列, 过流/过压后免断电恢复) ----*/
	if (g_xUsart3ReqValid && (g_byUsart3ReqType == 5 || g_byUsart3ReqType == 6))
	{
		g_xUsart3ReqValid = 0;
		g_wUsart3Enable = (g_byUsart3ReqType == 6) ? 1u : 0u;
	}

	/*---- 1.5) 链路丢失安全闭环(Codex 评审#3): 运动态失联→撤销运动意图(wMoveCmd=0, 使重连
	 *后的全量重发写出的是"停止"而非重放运动)+故障收口; STOP_WAIT 例外——保持本态, 失联期间
	 *停止写不出, 重连后重发标志自动补写停止(backup 追平即收口), 不进故障 ----*/
	if (!g_stUsart3FiberSts.xLinkOk)
	{
		switch (g_stUsart3FiberSts.byMoveState)
		{
		case FIBER_ST_PARAM:
		case FIBER_ST_WAIT_GO:
		case FIBER_ST_RUN:
		case FIBER_ST_HOME_WAIT:
			g_wUsart3MoveCmd = (uint16_t)UR42_MOVE_STOP;
			g_wUsart3HomeCmd = 0u;/*@AI 2026-09-05 评审 R2: 撤销清单补全回零命令——原只清 wMoveCmd,
			wHomeCmd=1/2 残留 RAM, 重连全量重放把 71←1/2 写给从站=无人监管的自动回零(状态机已收口无人查 71==4),
			且停止帧整区写会同帧携带 71←1(停止反而重启回零); 写 0 开机全量下发 {0,0} 已实证无副作用*/
			g_stUsart3FiberSts.byLastResult = 6;/* 失联故障 */
			g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
			break;
		case FIBER_ST_STOP_WAIT:
			g_wFiberPhaseTimer = 0;/*@AI 2026-09-05 评审: 失联期间冻结 STOP_WAIT 的 3s 保底计时——原照常累计,
			断链>3s 必进 TIMEOUT(byLastResult=2), "保持本态等重连补写"的设计承诺最多维持 3s、停止确认闭环丢失;
			冻结后保持本态, 重连由重发标志补写停止、backup 追平即正常收口, 链路恢复后保底计时从 0 重计*/
			break;
		default:
			break;/* IDLE/DONE/超时态: 不动作 */
		}
		if (g_stUsart3FiberSts.byMoveState == FIBER_ST_DONE)
			return;
	}

	/*---- 2) 状态机主体 ----*/
	switch (g_stUsart3FiberSts.byMoveState)
	{
	case FIBER_ST_IDLE:
		/*@AI 2026.11.17.150000//xi.hy.AI//幽灵运动看门狗(1631, 真机跑飞案根因修复): IDLE态位置持续流动
		 *>=1s = UR42在执行孤儿命令(实测案: 快速连点松手, 停止(0)落UR42命令消费后的冷却窗内被
		 *Modbus-ACK但静默不执行——与11-12"隔一次能动"同源, 停止命令从未有双写待遇; ARM对账通过
		 *回IDLE而电机照跑, 1630受理门(物理静止)把恢复操作全拒=不可恢复跑飞)。处置: 每满1s重发
		 *停止意图(重发标志强制写出, 落冷却窗外必命中), 电机停→静止恢复→受理门自解锁=自愈闭环;
		 *顺带覆盖一切"IDLE却在动"(手扳中周期性STOP写无副作用已实证); 正常减速尾巴<1s不误触发,
		 *超1s时补一发停止=无害强化 */
		if (!s_xFiberEncStall)
		{
			if (s_byFiberPhantomCnt < 20u)
				s_byFiberPhantomCnt++;
			if (s_byFiberPhantomCnt >= 20u)
			{
				g_wUsart3MoveCmd = (uint16_t)UR42_MOVE_STOP;
				g_xUsart3ReSendFlag[USART3_REGIDX_CMD] = TRUE;
				s_byFiberPhantomCnt = 0u;
			}
		}
		else
			s_byFiberPhantomCnt = 0u;
		/*受理运动/回零请求: 断链/报警=快败777; 其余过 门(链路通+到位空闲+无报警+静止)才真受理*/
		if (!g_xUsart3ReqValid)
			break;
		if (g_byUsart3ReqType == 1 || g_byUsart3ReqType == 2 || g_byUsart3ReqType == 3)
		{
			/*@AI 2026.11.20.120000//xi.hy.AI//断链/报警快败(用户定): 明确动不了时不装死——受理但直接置超时态,
			 *主站/人机可见777(350ms驻留); 不写任何参数=链路恢复无幽灵执行; 报警含reg60六类(锁存期与报警灯口径一致);
			 *未就绪/未静止仍静默拒收(瞬态可重试, 且InPos刷新窗快败会误伤"停后立即可再发") */
			if (!g_stUsart3FiberSts.xLinkOk || g_stUsart3FiberSts.xOverCur ||
				g_stUsart3FiberSts.xOverVolt || g_wUsart3AlarmRO != 0u)
			{
				g_stUsart3FiberSts.byMoveState = FIBER_ST_TIMEOUT;
				g_stUsart3FiberSts.byLastResult = 6u;/*故障(过流过压/失联)*/
			}
			else if (g_stUsart3FiberSts.xInPos && s_xFiberEncStall)/*@AI 2026.11.17.131500//受理门加物理静止(1630):
				纯流期间xInPos冻结在1, 手扳/减速尾巴未停时受理会误过, 且同向重复命令可能撞"CMD backup尚未刷新回6"的窗口
				(无差异不写出→777); 加静止(失速检出器语义反转)恰是原版"到位空闲"的更忠实实现; 副作用=上电首300ms判稳前拒收, 可接受 */
			{
				/*@AI 幅值与方向分算: "速度<=0 默认 40"的兜底作用于请求幅值(人机 i_rVel=0 兜底
				 *平移), 方向独立取符号——若在方向翻转之后再判 <=0, 反向速度(负值)会被误
				 *兜底成正向 40, 方向丢失 */
				float fVelAbs = (g_fUsart3ReqVel >= 0) ? g_fUsart3ReqVel : -g_fUsart3ReqVel;
				float fPosAbs = (g_fUsart3ReqPos >= 0) ? g_fUsart3ReqPos : -g_fUsart3ReqPos;
				int8_t cDirPos = (g_fUsart3ReqPos >= 0) ? 1 : -1;
				int8_t cDirVel = (g_fUsart3ReqVel >= 0) ? 1 : -1;
				#if USART3_FIBER_DIR_FLIP/* 人机 i_xDir=1: 方向统一翻转(位置/速度同源) */
				cDirPos = -cDirPos;
				cDirVel = -cDirVel;
				#endif

				if (g_byUsart3ReqType == 1)
				{
					/*定长: 填速度/行程参数(通讯层差异写出), 速度幅值<=0 用默认 40mm/s */
					if (fVelAbs <= 0.0f)
						fVelAbs = 40.0f;
					else if (KS_Usart3MmToPulse(fVelAbs) == 0u)
						fVelAbs = USART3_FIBER_VEL_START;/*@AI 2026-09-05 评审: 幅值>0 但换算脉冲<1
						(幅值<1/150mm/s)兜底到起始速度——原样受理会向 UR42 写出速度 0(手册未定义)*/
					KS_Usart3Set32(&g_stUsart3Data_Vel.wVelL, &g_stUsart3Data_Vel.wVelH,
							KS_Usart3MmToPulse(fVelAbs));
					KS_Usart3Set32(&g_stUsart3Data_Dist.wDistL, &g_stUsart3Data_Dist.wDistH,
							KS_Usart3MmToPulse(fPosAbs));
					g_xFiberIsVelMode = 0;
					g_cFiberDir = cDirPos;
					g_stUsart3FiberSts.byMoveState = FIBER_ST_PARAM;
				}
				else if (g_byUsart3ReqType == 2)
				{
					/*速度模式: 起始速度 VEL_START 先行(人机同款), 目标速度 RUN 态梯形爬升 */
					if (fVelAbs <= 0.0f)
						fVelAbs = 40.0f;
					else if (KS_Usart3MmToPulse(fVelAbs) == 0u)
						fVelAbs = USART3_FIBER_VEL_START;/*@AI 2026-09-05 评审: 幅值下限兜底——极低速请求
						原样受理会在梯形封顶后向 UR42 写出速度 0(手册未定义: 停转/爬行/保持均可能)*/
					g_fFiberVelTar = fVelAbs;
					g_fFiberVelCur = USART3_FIBER_VEL_START;
					KS_Usart3Set32(&g_stUsart3Data_Vel.wVelL, &g_stUsart3Data_Vel.wVelH,
							KS_Usart3MmToPulse(g_fFiberVelCur));
					g_xFiberIsVelMode = 1;
					g_cFiberDir = cDirVel;
					g_stUsart3FiberSts.byMoveState = FIBER_ST_PARAM;
				}
				else
				{
					/*回零: 无参数序列(回零速度/加速度用 UR42 出厂默认, 用户 2026-09-05 决策),
					 *直接填 71 命令字(通讯层差异写出) */
					g_wUsart3HomeCmd = (g_byUsart3ReqDir == UR42_HOME_REVLIMIT)
						? (uint16_t)UR42_HOME_REVLIMIT : (uint16_t)UR42_HOME_FORLIMIT;
					g_xFiberHomeStarted = 0u;/*@AI 2026.11.04.175307//xi.hy.AI//批1: 30/31 区分用, 回零受理时复位 */
					s_lPulseHomeStart = s_lUsart3PulseAcc;/*@AI 2026.11.12.162420//xi.hy.AI//批3: 回零启动拍编码器快照(原版L472同义) */
					s_byHomeDirForRet = g_byUsart3ReqDir;/*@AI 2026.11.12.162420//xi.hy.AI//批3: 返回方向依据(回正限位往负返, 真机验证项) */
					g_cFiberDir = 0;/*@AI 2026.11.17.123000//xi.hy.AI//回零方向先验失效修复(真机锯齿案): 回零受理不设cDir,
					先验吃到上一笔定长的陈旧方向——不利组合下每个40mm圈边界的采样窗原始差分(真位移-4000)被先验放行不修正
					→acc锯齿于40mm范围(用户实测: 位置循环跳+rDis只记9mm, 物理走了好半天); 清0令先验条件(cDir!=0)不成立,
					回零全程走标准±2000回绕(无条件正确; 纯流48ms窗上限~416mm/s远超回零速度, 1602验证时代200~300ms窗都对);
					自动返回经请求槽过IDLE受理会重新设置cDir, 不受影响 */
					g_stUsart3FiberSts.byMoveState = FIBER_ST_HOME_WAIT;
				}
				g_wUsart3Enable = 1u;/*@AI 2026.11.12.171030//xi.hy.AI//批3勘误(真机基准确认流: 脱机后回零收而不动777): 平移原版L151-155"运动使能有效后使能强制有效"——脱机状态下受理运动请求(1/2/3)即重新在线, 0→1沿兼手册reg6清故障序列, 差异机制自动写出 */
				g_wFiberPhaseTimer = 0;
				s_byFiberStillCnt = 0u;/*@AI 2026.11.17.113500//失速计数复位(受理即"将动", 防上一事务尾静止残留把纯流立即拉停) */
				s_rPosTarMm = (g_byUsart3ReqType == 1u)/*@AI 2026.11.12.162420//xi.hy.AI//批3: 定长距离达标旁路目标幅值(原版rDisRun_Tar同义) */
					? ((g_fUsart3ReqPos < 0.0f) ? -g_fUsart3ReqPos : g_fUsart3ReqPos) : 0.0f;
				g_stUsart3FiberSts.byLastResult = 0;
			}
			else
			{
				g_stUsart3FiberSts.byLastResult = 4;/* 条件不满足拒收(未连/未空闲/报警) */
			}
			g_xUsart3ReqValid = 0;
		}
		else
		{
			g_xUsart3ReqValid = 0;/*@AI 2026-09-05 评审: 非法 type 值兜底清请求槽——原清零语句只在
			type 1/2/3 分支内, type 为 0/5 等非法值时 valid 永不清零, 全部运动接口恒忙拒(仅停止可解锁)*/
		}
		break;

	case FIBER_ST_PARAM:
		/*@AI 2026-09-05 Codex 评审#4(中高危): 参数写出确认由"250ms 固定盲等"改为"参数区 backup
		 *追平 RAM"——盲等只覆盖理想轮转(150ms), 不覆盖帧超时(200ms)/CRC 错重试/开机首刷竞争,
		 *参数未写出就发运动命令会以旧速度/行程启动。backup 追平=写 ACK 已对账(评审#1 修复后
		 *backup=payload 可信); 3s 保底防链路异常时死等。 */
		if (memcmp(g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_EN].awBackData,
				&g_wUsart3Enable, 2u) != 0 ||/*@AI 2026.11.12.172310//xi.hy.AI//批3: 使能写出ACK也入门槛(真机: 脱机后受理强制使能与运动命令贴脸, UR42清故障沿就绪窗内命令被吞→"使能上了不动"; 使能落地后再发令 */
			memcmp(g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_VEL_L].awBackData,
				&g_stUsart3Data_Vel.wVelL, 2u) != 0 ||
			memcmp(g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_VEL_H].awBackData,
				&g_stUsart3Data_Vel.wVelH, 2u) != 0 ||
			memcmp(g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_DIST_L].awBackData,
				&g_stUsart3Data_Dist.wDistL, 2u) != 0 ||
			memcmp(g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_DIST_H].awBackData,
				&g_stUsart3Data_Dist.wDistH, 2u) != 0)/*@AI 2026.11.12.134158//xi.hy.AI//L/H拆区后逐字追平判定: 原按整结构体(4字节)memcmp, 但区只交换低字, 高字RAM≠backup恒成立→>436.9mm必777且残留意图连坐后续速度命令(真机500mm案) */
		{
			g_wFiberPhaseTimer += USART3_FIBER_TASK_CYCLE;
			if (g_wFiberPhaseTimer >= USART3_FIBER_TASK_TIMEOUT)
			{
				g_stUsart3FiberSts.byMoveState = FIBER_ST_TIMEOUT;
				g_stUsart3FiberSts.byLastResult = 2;
			}
			break;/* 参数尚未确认写出, 继续等 */
		}
		if ((g_cFiberDir > 0 && g_stUsart3FiberSts.xForLimit) ||
			(g_cFiberDir < 0 && g_stUsart3FiberSts.xRevLimit))
		{
			g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
			g_stUsart3FiberSts.byLastResult = 5;/* 限位拦截 */
			break;
		}
		g_wUsart3MoveCmd = g_xFiberIsVelMode
			? (uint16_t)(g_cFiberDir > 0 ? UR42_MOVE_VEL_FOR : UR42_MOVE_VEL_REV)
			: (uint16_t)(g_cFiberDir > 0 ? UR42_MOVE_POS_FOR : UR42_MOVE_POS_REV);
		s_rPosStartMm = g_rFiberPosCur;/*@AI 2026.11.12.162420//xi.hy.AI//批3: 定长起点位置(距离达标旁路, 原版rPos_Start同义) */
		g_xFiberCmdDblWr = 1u;/*@AI 2026.11.12.113000//xi.hy.AI//命令双写挂起(2026.11.12.203000定案的机械落地): WAIT_GO见写#1 ACK后置CMD区重发标志强制重写同值(写#2)。
		*(不在本处置重发标志: KS_CheckRWSts_V2 标志先于差异判定且检查即清, 发令时RAM≠backup本就有差异写出, 此处置会被写#1同一拍消费, 得不到第二次写出) */
		g_stUsart3FiberSts.byMoveState = FIBER_ST_WAIT_GO;
		g_wFiberPhaseTimer = 0;
		g_wFiberConstVelCnt = 0;
		break;

	case FIBER_ST_WAIT_GO:
		/*等启动: 状态字到位位消失=已开始运动; 3s 未动=超时(人机 10 周期×300ms);
		 *报警(过流/过压)即撤销运动+故障收口(Codex 评审#3: UR42 自身保护会停, H5 侧同步收口防调速继续) */
		if (g_stUsart3FiberSts.xOverCur || g_stUsart3FiberSts.xOverVolt)
		{
			g_wUsart3MoveCmd = (uint16_t)UR42_MOVE_STOP;
			g_stUsart3FiberSts.byLastResult = 6;/* 故障 */
			g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
			break;
		}
		{
			/*@AI 2026.11.17.113500//xi.hy.AI//启动判定增位置基准(ENC纯流态STS不读, xInPos冻结在1):
			 *闭环定长|当前位置-起点|>=0.2mm即判启动(0.2mm=20脉冲, 远离静止噪声<=2脉冲/拍);
			 *STS路径保留(开环/速度模式/失速退纯流窗); fRun 同供距离达标旁路复用(原块内声明上移) */
			float fRun = g_rFiberPosCur - s_rPosStartMm;
			uint8_t xGo;
			if (fRun < 0.0f)
				fRun = -fRun;
			xGo = (uint8_t)(!g_stUsart3FiberSts.xInPos);
			if (!xGo && s_xPosClosedLoop && fRun >= 0.2f)/*@AI 2026.11.17.131500//速度模式并入纯流(1630): 启动判定同样吃位置基准(xInPos冻结), 原vel模式排除项不改则速度模式WAIT_GO永不启动→3s超时777 */
				xGo = 1u;
			if (xGo)
			{
				g_stUsart3FiberSts.byMoveState = FIBER_ST_RUN;
				g_wFiberPhaseTimer = 0;
				g_wFiberLastRampTick = g_wUsart3CommTimer;/*@AI 2026-09-05 评审: 调速节拍基准重置移到真正进 RUN 处
				(原落点在 PARAM→WAIT_GO 转换)——WAIT_GO 停留期间基准停滞, 进 RUN 后首个调速拍提前到期、
				匀速段被压缩; 在启动时刻重置, 匀速段 3 拍计数从运动实际开始起算(人机同款语义)*/
			}
			else
			{
			/*@AI 2026.11.12.113000//xi.hy.AI//命令双写执行点: backup追平RAM=写#1已ACK(评审#1后backup=payload对账可信),
			 *且仍在等启动(到位未消失=UR42未接受)→置CMD区重发标志, 轮转下拍强制重写同值(写#2)破冷却。
			 *范围门1~4只圈运动命令(0=STOP/6=NONE不入); 写#2 ACK后本标志已清, 不写#3;
			 *写#1在途未ACK时backup(6)≠RAM(3)条件不成立, 不会抢跑; 电机已启动则进RUN不到本分支。 */
			if (g_xFiberCmdDblWr &&
				g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_CMD].awBackData[0] == g_wUsart3MoveCmd &&
				g_wUsart3MoveCmd >= (uint16_t)UR42_MOVE_POS_FOR &&
				g_wUsart3MoveCmd <= (uint16_t)UR42_MOVE_VEL_REV)
			{
				g_xUsart3ReSendFlag[USART3_REGIDX_CMD] = TRUE;
				g_xFiberCmdDblWr = 0u;
			}
			/*@AI 2026.11.12.162420//xi.hy.AI//批3: 定长距离达标旁路(原版L388-392: 等启动期间实际距离>=目标-0.5mm直接判完成,
			 *短行程/到位位不消失场景的兜底); 2026.11.17.113500: fRun声明上移至启动判定处复用 */
			if (s_rPosTarMm >= 0.5f && fRun >= s_rPosTarMm - 0.5f)
			{
				g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
				g_stUsart3FiberSts.byLastResult = 1;
				break;
			}
			g_wFiberPhaseTimer += USART3_FIBER_TASK_CYCLE;
			if (g_wFiberPhaseTimer >= USART3_FIBER_TASK_TIMEOUT)
			{
				g_wUsart3MoveCmd = (uint16_t)UR42_MOVE_STOP;/*@AI 2026-09-05 评审 R2: 超时收口撤销
				运动命令——原 wMoveCmd=1~4 残留 RAM(命令可能已写出但 xInPos 观测不到, 也可能未写出),
				WAIT_GO 3s 超时与 10 次帧超时判掉线(2.5~3.0s)竞速: 超时先到则状态机回 IDLE 后命令差异仍在,
				链路恢复后重放=从站重新执行(定长双倍行程/速度模式无人指令连续运动); 写 STOP 使重放语义=停止*/
				g_stUsart3FiberSts.byMoveState = FIBER_ST_TIMEOUT;
				g_stUsart3FiberSts.byLastResult = 2;
			}
			}
		}
		break;

	case FIBER_ST_RUN:
		/*运行中: 到位恢复=完成(定长走完/速度模式意外停止, 人机同款);
		 *报警(过流/过压)即撤销运动+故障收口(Codex 评审#3);
		 *速度模式按 300ms 节拍软件梯形调速(起始速度匀速 DIS_CONSTVEL 距离后爬升 TIME_ACC),
		 *更新 wVelL/H 即由通讯层差异写出 */
		if (g_stUsart3FiberSts.xOverCur || g_stUsart3FiberSts.xOverVolt)
		{
			g_wUsart3MoveCmd = (uint16_t)UR42_MOVE_STOP;
			g_stUsart3FiberSts.byLastResult = 6;/* 故障 */
			g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
			break;
		}
		/*@AI 2026-09-05 评审 P0-5: 运行中限位监测——人机 1/2 态在写命令前查硬限位(75.4/75.5), H5 原只在
		 *PARAM 态查一次, RUN 态撞限位后若从站 bit2(到位)不置位则电机持续被驱动顶限位、状态机不收口;
		 *方向一致的限位触发即撤销运动(写 STOP, 顶限位时保证撤驱)+限位收口(result=5, 与 PARAM 态拦截同码),
		 *bit2 若先恢复则走下方正常完成分支(result=1)——两者顺序限位优先, 语义更准确 */
		if ((g_cFiberDir > 0 && g_stUsart3FiberSts.xForLimit) ||
			(g_cFiberDir < 0 && g_stUsart3FiberSts.xRevLimit))
		{
			g_wUsart3MoveCmd = (uint16_t)UR42_MOVE_STOP;
			g_stUsart3FiberSts.byLastResult = 5;/* 限位停止 */
			g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
			break;
		}
		/*@AI 2026.11.17.113500//xi.hy.AI//ENC纯流完成判定: 距离达标旁路升主判(批3旁路转正)——
		 *闭环定长纯流态STS不读, xInPos冻结, |当前位置-起点|>=目标-0.5mm即判完成
		 *(acc在纯ENC流下记账准=自洽, 原版L388-392同义); 下方xInPos判定保留为兜底
		 *(失速窗STS恢复/开环/速度模式路径照走) */
		if (!g_xFiberIsVelMode && s_xPosClosedLoop)
		{
			float fRun = g_rFiberPosCur - s_rPosStartMm;
			if (fRun < 0.0f)
				fRun = -fRun;
			if (s_rPosTarMm >= 0.5f && fRun >= s_rPosTarMm - 0.5f)
			{
				g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
				g_stUsart3FiberSts.byLastResult = 1;
				break;
			}
		}
		/*@AI 2026.11.17.121500//xi.hy.AI//纯流冻结门(1627真机翻案根因修复): ENC纯流态STS不读,
		 *xInPos冻结在受理前的1——原裸判进RUN第一拍即假完成(result=1), 电机物理走完250mm时
		 *状态机早已回IDLE、调度降级为IDLE扫描(ENC窗100~150ms)→255混叠震荡(用户+51/250案);
		 *注入实验实锤: acc+84 counts(0.84mm)即DONE。仅在STS活的路径(速度模式/开环/失速退纯流窗)
		 *信任xInPos——失速门s_xFiberEncStall一开本条件自解锁, 失速兜底链完整不变;
		 *纯流态完成只走上方距离达标旁路(+失速后本判定), WAIT_GO的!xInPos启动路径冻结值恒假无害不动 */
		if (g_stUsart3FiberSts.xInPos && (!s_xPosClosedLoop || s_xFiberEncStall))/*@AI 2026.11.17.131500//速度模式并入纯流(1630): 信任门改"非纯流"(开环/失速静止), vel不再无条件信任——纯流中同样读到冻结位; 速度模式意外停止→失速→门开→STS仲裁, 链路完整 */
		{
			g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
			g_stUsart3FiberSts.byLastResult = 1;
			break;
		}
		if (g_xFiberIsVelMode && KS_Usart3TickDue(&g_wFiberLastRampTick, USART3_FIBER_VELRAMP_CYCLE))
		{
			/*匀速段: DIS_CONSTVEL/VEL_START/300ms=节拍数(人机 iCount_ConstVel 同式, MCGS 整数除法同为 3 拍) */
			if (g_wFiberConstVelCnt < (uint16_t)(USART3_FIBER_DIS_CONSTVEL * 1000.0f / USART3_FIBER_VEL_START / (float)USART3_FIBER_VELRAMP_CYCLE))
			{
				g_wFiberConstVelCnt++;
			}
			else
			{
				/*爬升: 每 300ms 增量 = 目标*300/TIME_ACC(人机 rAcc 同式), 封顶目标 */
				g_fFiberVelCur += g_fFiberVelTar * (float)USART3_FIBER_VELRAMP_CYCLE / USART3_FIBER_TIME_ACC;
				if (g_fFiberVelCur > g_fFiberVelTar)
					g_fFiberVelCur = g_fFiberVelTar;
			}
			KS_Usart3Set32(&g_stUsart3Data_Vel.wVelL, &g_stUsart3Data_Vel.wVelH,
					KS_Usart3MmToPulse(g_fFiberVelCur));
		}
		break;

	case FIBER_ST_STOP_WAIT:
		/*@AI 2026-09-05 Codex 评审#2: 停止写出确认——命令区 backup 的 wMoveCmd 追平 RAM(写 ACK
		 *已对账)即停止上线, 收口; 3s 保底(失联时由 1.5 段保持本态, 重连后重发标志补写停止) */
		if (g_stUsart3CommData.astStRegisterArea[USART3_REGIDX_CMD].awBackData[0] == g_wUsart3MoveCmd)/*@AI 2026.11.12.113000//xi.hy.AI//批1区重排漏改修正: 字面量[2]重排后=行程区backup(6000)与命令字恒不等→每次停止必拖满3s进TIMEOUT(777)而非写ACK即DONE; 常量归位 */
		{
			g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
		}
		else
		{
			g_wFiberPhaseTimer += USART3_FIBER_TASK_CYCLE;
			if (g_wFiberPhaseTimer >= USART3_FIBER_TASK_TIMEOUT)
			{
				g_stUsart3FiberSts.byMoveState = FIBER_ST_TIMEOUT;
				g_stUsart3FiberSts.byLastResult = 2;/* 停止未确认(链路异常) */
			}
		}
		break;

	case FIBER_ST_HOME_WAIT:
		/*回零进行中: RW 区轮读刷新 wHomeCmd, ==4 判完成(手册权威: 71 完成后读值变 4)。注: 人机脚本 31 态
		 *实际用状态字 bit2(到位)判回零完成, 其 xMotorHomeFinish=!BitTest(wHomeCmd,4) 定义后从未使用——
		 *2026-09-05 评审勘误原"人机 BitTest 同义"的不实表述, 本实现以手册 71==4 为准(更直接);
		 *仅在"尚未启动"(到位仍在)时计 3s 超时; 回零运动中不超时(人机 31 态同款) */
		/*@AI 2026.11.17.113500//xi.hy.AI//启动判定增位置基准+超时改用已启动标志: ENC纯流态STS不读,
		 *xInPos冻结在1——原超时分支(xInPos直判)长途回零会被误超时3s; |acc-回零启动快照|>=20脉冲
		 *(0.2mm, 远离静止噪声<=2脉冲)即已启动(位置证据与rDis同源, 开环/闭环皆成立);
		 *超时只在未启动期间累计(与注释声称的人机语义一致, 顺修原xInPos直判途中抖动重启计时的隐患) */
		{
			int32_t lGo = s_lUsart3PulseAcc - s_lPulseHomeStart;
			if (lGo < 0)
				lGo = -lGo;
			if (!g_stUsart3FiberSts.xInPos || lGo >= 20)
				g_xFiberHomeStarted = 1u;/*@AI 2026.11.04.175307//xi.hy.AI//批1: 已启动标志(3185 报 30/31 的区分) */
		}
		if (g_wUsart3HomeCmd == UR42_HOME_DONE)
		{
			KS_Usart3Fiber_EnterHomeSettle();/*@AI 2026.11.12.162420//xi.hy.AI//批3: 回零完成→判稳测距态(原版666/777后置xFlag_HomeToDisRun=8尾窗同义) */
			g_stUsart3FiberSts.byLastResult = 1;
		}
		else if (!g_xFiberHomeStarted)
		{
			g_wFiberPhaseTimer += USART3_FIBER_TASK_CYCLE;
			if (g_wFiberPhaseTimer >= USART3_FIBER_TASK_TIMEOUT)
			{
				KS_Usart3Fiber_EnterHomeSettle();/*@AI 2026.11.12.162420//xi.hy.AI//批3: 超时也测距返回(原版L502: 666/777同样进HomeToDisRun流程, 部分移动过的位置要还原) */
				g_stUsart3FiberSts.byLastResult = 2;
			}
		}
		break;

	/*@AI 2026.11.12.162420//xi.hy.AI//批3: 回零判稳测距态——连续2x100ms编码器位移<=2脉冲判稳(原版同参数),
	 *2.4s兜底; 判稳后一次性差分定距(原版v4快照差分同义): rDis=|累计-启动快照|x单圈距离/4000;
	 *基准确认挂起→置上报事件(modbus485合并处写邮箱rFiberMoveBasePosFromSlave+3181.1握手);
	 *非调试模式且rDis>=0.5mm→自动返回(发反向定长, 原=40mm/s默认速), 否则直接完成收口 */
	case FIBER_ST_HOME_SETTLE:
		if (KS_Usart3TickDue(&s_wSettleTick, 100u))
		{
			int32_t lD = s_lUsart3PulseAcc - s_lSettlePrevAcc;
			s_lSettlePrevAcc = s_lUsart3PulseAcc;
			if (lD < 0)
				lD = -lD;
			if (lD <= 2)
				s_bySettleSteadyCnt++;
			else
				s_bySettleSteadyCnt = 0u;
			s_wSettleTimer += 100u;
		}
		if (s_bySettleSteadyCnt >= 2u || s_wSettleTimer >= 2400u)
		{
			/*@AI 2026.11.17.170000//xi.hy.AI//判稳即静止(1634, 自动返回丢失案): 判稳条件(2拍200ms)与失速
			 *检出(3拍300ms)差一拍——HOME_SETTLE第2拍完成即发返回请求时, 受理门(需s_xFiberEncStall)
			 *差一拍拒收→自动返回请求被丢(真机: 回零后不返回); 判稳完成是静止的权威判定, 直接置满
			 *失速计数对齐两判据(返回启动后首个运动拍自然清零, 无副作用; 2.4s兜底完成同理) */
			s_byFiberStillCnt = 3u;
			s_xFiberEncStall = 1u;
			int32_t lTravel = s_lUsart3PulseAcc - s_lPulseHomeStart;
			float rDisMm;
			if (lTravel < 0)
				lTravel = -lTravel;
			rDisMm = (float)lTravel * (s_g_rFiberMmPerCycle / 4000.0f);
			if (s_xPosClosedLoop)/*@AI 2026.11.13.113540//xi.hy.AI//批4: 闭环模式回零收口位置清零重基(用户定: 回零结束后位置自动清零, 之后0~4000累计; 重基后自动返回行程照常累计, 位置语义与开环对齐) */
			{
				s_lUsart3PulseAcc = 0;
				s_wUsart3EncPrev = g_wUsart3EncPulseRO;
			}
			if (s_xBaseConfirmPend)
			{
				s_rBasePosValMm = rDisMm;
				s_xBasePosEvt = 1u;
				s_xBaseConfirmPend = 0u;
				s_xBaseLocClearPend = 1u;/*@AI 2026.11.12.171030//xi.hy.AI//批3: 原版上报时清xBasePosLocating(确认按钮隐藏) */
			}
			if (!s_xFiberDbgMode && s_xHomeRetEn && rDisMm >= 0.5f &&
				g_stUsart3FiberSts.xLinkOk && !g_stUsart3FiberSts.xOverCur && !g_stUsart3FiberSts.xOverVolt)/*@AI 2026.11.12.164652//批3增补: 人机可关(关=单纯回零不返回); 2026.11.17.190000//1636直入定长链路:
				原路=填请求槽+转IDLE过上拍受理门, 但settle收口瞬间门量处于过渡态(头号嫌疑xInPos——UR42刚顶到
				限位到位位未置, settle扫描的最后一帧STS=0; 静止强制/链路同理), 单发请求被一次性拒收(result=4)
				=返回永久丢失(真机两撞实锤, 拒后数秒全量变绿); settle本身已验证静止(判稳)/无警/链路(回零刚完成),
				仅保留链路+报警两项活校验, 直入PARAM走定长链路 */
			{
				float fPosRet = (s_byHomeDirForRet == (uint8_t)UR42_HOME_FORLIMIT) ? rDisMm : -rDisMm;/*@AI 2026.11.12.165532//批3勘误(真机: 回零与返回同向)——本机回零方向约定与定位命令交叉: 回正限位的行程=POS_REV物理方向, 故返回=POS_FOR(+rDis); 负限位反之 */
				float fVelRet = (s_rFiberHomeRetVel >= 0.5f && s_rFiberHomeRetVel <= (float)USART3_FIBER_VEL_MAX_MMS)
					? s_rFiberHomeRetVel : 40.0f;/*@AI 2026.11.17.200000//1637(用户要求): 返回速度跟随人机设定
					(与点动同源, 1636及原版为固定40), 无效值(<0.5/超上限)兜底回原版默认40 */
				int8_t cDirRet = (fPosRet >= 0.0f) ? 1 : -1;
				#if USART3_FIBER_DIR_FLIP/* 与IDLE受理同款: 方向统一翻转 */
				cDirRet = -cDirRet;
				#endif
				KS_Usart3Set32(&g_stUsart3Data_Vel.wVelL, &g_stUsart3Data_Vel.wVelH,
					KS_Usart3MmToPulse(fVelRet));
				KS_Usart3Set32(&g_stUsart3Data_Dist.wDistL, &g_stUsart3Data_Dist.wDistH,
					KS_Usart3MmToPulse(rDisMm));
				g_xFiberIsVelMode = 0;
				g_cFiberDir = cDirRet;
				g_wUsart3Enable = 1u;/*与受理同款: 受理强制使能(差异机制自动写出) */
				s_byFiberStillCnt = 0u;
				s_rPosTarMm = rDisMm;
				g_stUsart3FiberSts.byMoveState = FIBER_ST_PARAM;
			}
			else
			{
				g_stUsart3FiberSts.byMoveState = FIBER_ST_DONE;
				g_stUsart3FiberSts.byLastResult = 1;
			}
		}
		break;

	case FIBER_ST_DONE:
	case FIBER_ST_TIMEOUT:
		/*@AI 2026.11.04.175307//xi.hy.AI//批1: 收口驻留 1拍→7拍(350ms, 主站轮询周期内必见 666/777;
		 *人机原版 666 可见约300ms, 有意差异), 驻留满后回空闲(结果留在 byLastResult) */
		if (g_byFiberDwellCnt > 0u)
			g_byFiberDwellCnt--;
		else
		{
			g_stUsart3FiberSts.byMoveState = FIBER_ST_IDLE;/*@AI 2026.11.12.203000//xi.hy.AI//撤回上版清零(写0也是命令,UR42执行后照样自清回6,无效且多余)。改在PARAM→WAIT_GO处双写命令(见下) */
		}
		break;

	default:
		g_stUsart3FiberSts.byMoveState = FIBER_ST_IDLE;/* 非法态自愈 */
		break;
	}
}

/*==================== 光纤行走对外接口 ====================*/
/*@AI 2026-09-05 用户要求封装为单函数入口: 以下四个请求函数转为模块内部(static),
 * 统一经 KS_Usart3Fiber_Cmd 按命令码分发(FIBER_CMD_* 定义见 .h, 与 UR42 指令值/人机模式字同构) */
/*@AI 2026-09-05 Codex 评审#6(中危): 浮点入口校验——NaN(自反不等判)/Inf/超幅值上限拒收,
 * 未做校验时 NaN/Inf 到 uint32 的转换在 C 标准下是未定义行为, 且超范围值会静默截断 */
static uint8_t KS_Usart3FiberChkVal(float f_iVal, float f_iMax)
{
	if (f_iVal != f_iVal)/*NaN: 唯一不等于自身的值*/
		return 1;
	if (f_iVal > f_iMax || f_iVal < -f_iMax)/*Inf/超大/超小*/
		return 1;
	return 0;
}

static uint8_t KS_Usart3Fiber_MovePos(float f_iPos_mm, float f_iVel_mm_s)
{
	if (g_stUsart3FiberSts.byMoveState != FIBER_ST_IDLE || g_xUsart3ReqValid)
		return 1;/* 忙 */
	if (KS_Usart3FiberChkVal(f_iPos_mm, USART3_FIBER_POS_MAX_MM) ||
		KS_Usart3FiberChkVal(f_iVel_mm_s, USART3_FIBER_VEL_MAX_MMS))
		return 1;/* 参数非法(NaN/Inf/超范围) */
	if (f_iPos_mm == 0.0f)
		return 1;/* 定长行程为 0 拒收(无意义命令, Codex 评审#6) */
	if (KS_Usart3MmToPulse((f_iPos_mm >= 0) ? f_iPos_mm : -f_iPos_mm) == 0u)
		return 1;/*@AI 2026-09-05 评审: 行程幅值<1/150mm 换算脉冲为 0 拒收——受理后写出"行程 0 的定长命令"
	(手册未定义), 且从站立即完成时到位位不消失, WAIT_GO 3s 误报超时; 人机接口 0.1mm 粒度天然无此问题,
	float 化后须在换算边界拦(负值先取幅值防负数转 uint32 未定义)*/
	g_fUsart3ReqPos = f_iPos_mm;
	g_fUsart3ReqVel = f_iVel_mm_s;
	g_byUsart3ReqType = 1;
	g_xUsart3ReqValid = 1;
	return 0;
}

static uint8_t KS_Usart3Fiber_MoveVel(float f_iVel_mm_s)
{
	if (g_stUsart3FiberSts.byMoveState != FIBER_ST_IDLE || g_xUsart3ReqValid)
		return 1;/* 忙 */
	if (KS_Usart3FiberChkVal(f_iVel_mm_s, USART3_FIBER_VEL_MAX_MMS))
		return 1;/* 参数非法(NaN/Inf/超范围) */
	g_fUsart3ReqVel = f_iVel_mm_s;
	g_byUsart3ReqType = 2;
	g_xUsart3ReqValid = 1;
	return 0;
}

static uint8_t KS_Usart3Fiber_Home(uint8_t i_byDir)
{
	if (g_stUsart3FiberSts.byMoveState != FIBER_ST_IDLE || g_xUsart3ReqValid)
		return 1;/* 忙 */
	if (i_byDir != UR42_HOME_FORLIMIT && i_byDir != UR42_HOME_REVLIMIT)
		return 1;/* 方向参数错 */
	g_byUsart3ReqDir = i_byDir;
	g_byUsart3ReqType = 3;
	g_xUsart3ReqValid = 1;
	return 0;
}

static uint8_t KS_Usart3Fiber_Stop(uint8_t i_xImmi)
{
	g_xUsart3ReqImmi = i_xImmi ? 1 : 0;
	g_byUsart3ReqType = 4;
	g_xUsart3ReqValid = 1;/* 停止随时受理(任务里最高优先) */
	return 0;
}

static uint8_t KS_Usart3Fiber_Servo(uint8_t i_xOn)/*@AI 2026.11.04.175307//xi.hy.AI//批1: 伺服脱机/在线(随时受理, 任务 1.4b 段消费; 在线的 0→1沿=reg6清故障) */
{
	g_byUsart3ReqType = i_xOn ? 6 : 5;
	g_xUsart3ReqValid = 1;
	return 0;
}

/*@AI 2026.11.06.143305//xi.hy.AI//批1入口1: 主站光纤行走命令解析(原经人机300ms脚本中转, 现wDirAndMode自PDU直达ARM)。
 *电平语义=人机同款: 模式持续非0则IDLE时重复受理(忙拒防重), 模式0仅运动态发停止(防IDLE下反复进STOP_WAIT);
 *方向位=1时速度/距离取反(人机199-207行同款); 参数由app.c从stStGlobalParam传入(rVel/rDistanceOut已÷10为mm浮点) */
void KS_Usart3Fiber_ParseMasterCmd(uint16_t i_wDirAndMode, float f_iVelMmS, float f_iPosMm)
{
	static uint8_t s_byPrevMasterMode = 0;/*@AI 2026.11.12.193000//上一拍主站模式, mode=0的STOP改为沿触发 */
	uint8_t byDir = (uint8_t)(i_wDirAndMode & 0x00FFu);
	uint8_t byMode = (uint8_t)((i_wDirAndMode >> 8) & 0x00FFu);
	float fVel = f_iVelMmS;
	float fPos = f_iPosMm;

	if (byDir == 1u)
	{
		fVel = -fVel;
		fPos = -fPos;
	}

	switch (byMode)
	{
	case 1: (void)KS_Usart3Fiber_Cmd(FIBER_CMD_VEL, 0.0f, fVel); break;
	case 2: (void)KS_Usart3Fiber_Cmd(FIBER_CMD_POS, fPos, fVel); break;
	case 3: (void)KS_Usart3Fiber_Cmd(FIBER_CMD_HOME_FOR, 0.0f, 0.0f); break;
	case 4: (void)KS_Usart3Fiber_Cmd(FIBER_CMD_HOME_REV, 0.0f, 0.0f); break;
	default:
		/*@AI 2026.11.12.193000//xi.hy.AI//改为沿触发: 主站 mode 从非0跳到0 才发 STOP。
		 *原实现每周期都发 STOP——HMI 按钮刚把状态机推到 PARAM, 20ms 后主站的 mode=0 就把它杀了
		 *(回零能动是因为主站持续发 mode=3 不被 mode=0 覆盖, 速度/定长被 mode=0 周期性杀死=777)。
		 *现在: mode 持续为 0 时不干扰(人机按钮的运动由 ParseHmiBtn 的松开检测来停);
		 *mode 从 1/2/3/4 跳回 0 时才主动停(主站主动撤回运动指令)。 */
		if (s_byPrevMasterMode != 0u &&
			(g_stUsart3FiberSts.byMoveState == FIBER_ST_PARAM ||
			 g_stUsart3FiberSts.byMoveState == FIBER_ST_WAIT_GO ||
			 g_stUsart3FiberSts.byMoveState == FIBER_ST_RUN ||
			 g_stUsart3FiberSts.byMoveState == FIBER_ST_HOME_WAIT))
			(void)KS_Usart3Fiber_Cmd(FIBER_CMD_STOP, 0.0f, 0.0f);
		break;
	}
	s_byPrevMasterMode = byMode;/*@AI 2026.11.12.193000//记录上一拍主站模式, 供沿触发判定 */
}

/*@AI 2026.11.07.145822//xi.hy.AI//批2入口2: 人机按钮位字解析(人机 3182 通道电平/边沿→请求槽)。
 *电平位: 左/右走=单键按住发对应方向 VEL(IDLE 忙拒防重, 按住期间重复发被拒), 全松→速度模式 RUN 中发 STOP;
 *脱机开关=变化沿发 SERVO_OFF/ON(在线沿=reg6 清故障);
 *边沿位: 置 1 即执行并计入返回掩码, 调用方(modbus485.c)回写清零→总线差异机制推送人机, 支持同值重复触发。
 *速度取主站下发值(0133 同源, 调用方传 stStGlobalParam.rVel_FiberMove); 定长距离=3183 字(整数mm, 人机float截断——MCGS通道无比例因子,换算历来靠脚本; 1mm粒度) */
uint16_t KS_Usart3Fiber_ParseHmiBtn(uint16_t i_wBtn, uint16_t i_wDisMm, float f_iVelMmS)
{
	static uint16_t s_wBtnPrev = 0u;
	uint16_t wChanged = (uint16_t)(i_wBtn ^ s_wBtnPrev);
	uint16_t wConsumed = 0u;
	uint8_t xLeft = (i_wBtn & FIBERBTN_LEFT) ? 1u : 0u;
	uint8_t xRight = (i_wBtn & FIBERBTN_RIGHT) ? 1u : 0u;
	s_rFiberHomeRetVel = f_iVelMmS;/*@AI 2026.11.17.200000//1637: 缓存人机设定速度(与点动同源, 调用方每拍传rVel_FiberMove)
	供自动返回用(用户要求返回跟随设定速度而非原版默认40); 无效值(<0.5或超上限)由使用处兜底回40 */

	/*---- 电平位: 左/右走 ----*/
	if (xLeft != xRight)/* 单键按住=该方向速度命令(带符号, 方向翻转由状态机 DIR_FLIP 统一处理) */
		(void)KS_Usart3Fiber_Cmd(FIBER_CMD_VEL, 0.0f, xLeft ? -f_iVelMmS : f_iVelMmS);
	else if ((s_wBtnPrev & (FIBERBTN_LEFT | FIBERBTN_RIGHT)) != 0u)
	{
		/*@AI 2026.11.17.160000//xi.hy.AI//松手停覆盖PARAM/WAIT_GO(1632, 真机连点跑飞案ARM侧漏洞):
		 *原判定只认RUN——快速连点时松开沿落在PARAM/WAIT_GO(电机刚起步未进RUN)则STOP被整个丢弃,
		 *随后运动照常进RUN=无人再发停→跑飞(真机两案实测: 状态机RUN而电机狂转);
		 *vel模式三态全收(仅按钮发起的速度模式, 防误停主站发起的运动语义保留) */
		if (g_xFiberIsVelMode &&
			(g_stUsart3FiberSts.byMoveState == FIBER_ST_PARAM ||
			 g_stUsart3FiberSts.byMoveState == FIBER_ST_WAIT_GO ||
			 g_stUsart3FiberSts.byMoveState == FIBER_ST_RUN))
			(void)KS_Usart3Fiber_Cmd(FIBER_CMD_STOP, 0.0f, 0.0f);
	}

	/*@AI 2026.11.13.101030//xi.hy.AI//伺服控制第3轮定版(运行时修复后复验: 脱机为自锁开关电平语义, ON=脱/OFF=使能;
	 *第2轮"点动翻转"是被半死运行时的污染数据误导, 作废):
	 *IDLE电平跟随(原版L570-583同构)——不运动时使能上下双向自由(用户需求);
	 *运动中脱机沿立即脱(不经请求槽, 批1"故障时要能脱"保留);
	 *下降沿无动作(IDLE电平跟随自然处理重新使能);
	 *运动意图出现时.7仍挂1→回写清位(原版L579: 运动起强制清xDisableOffline→开关复位,
	 *兼避免运动间隙使能闪烁与"脱机保持下连续运动"的使能拉锯);
	 *运动受理强制使能+使能ACK落地门保留(171030/172310) */
	if (g_stUsart3FiberSts.byMoveState == FIBER_ST_IDLE)
		g_wUsart3Enable = (i_wBtn & FIBERBTN_SERVO_OFF) ? 0u : 1u;
	else if ((wChanged & FIBERBTN_SERVO_OFF) != 0u && (i_wBtn & FIBERBTN_SERVO_OFF) != 0u)
		g_wUsart3Enable = 0u;
	if ((i_wBtn & FIBERBTN_SERVO_OFF) != 0u)/*@AI 运动意图出现→清脱机位(原版L579同义) */
	{
		if (xLeft != xRight ||
			(i_wBtn & (FIBERBTN_POS_GO | FIBERBTN_HOME_FOR | FIBERBTN_HOME_REV)) != 0u)
			wConsumed |= FIBERBTN_SERVO_OFF;
	}

	/*---- 边沿位: 执行并消费 ----*/
	if (i_wBtn & FIBERBTN_POS_GO)
	{
		(void)KS_Usart3Fiber_Cmd(FIBER_CMD_POS, (float)i_wDisMm, f_iVelMmS);
		wConsumed |= FIBERBTN_POS_GO;
	}
	if (i_wBtn & FIBERBTN_HOME_FOR)
	{
		(void)KS_Usart3Fiber_Cmd(FIBER_CMD_HOME_FOR, 0.0f, 0.0f);
		wConsumed |= FIBERBTN_HOME_FOR;
	}
	if (i_wBtn & FIBERBTN_HOME_REV)
	{
		(void)KS_Usart3Fiber_Cmd(FIBER_CMD_HOME_REV, 0.0f, 0.0f);
		wConsumed |= FIBERBTN_HOME_REV;
	}
	if (i_wBtn & FIBERBTN_STOP)
	{
		(void)KS_Usart3Fiber_Cmd(FIBER_CMD_STOP, 0.0f, 0.0f);
		wConsumed |= FIBERBTN_STOP;
	}
	if (i_wBtn & FIBERBTN_STOP_IMMI)
	{
		(void)KS_Usart3Fiber_Cmd(FIBER_CMD_STOP_IMMI, 0.0f, 0.0f);
		wConsumed |= FIBERBTN_STOP_IMMI;
	}

	s_wBtnPrev = i_wBtn;
	return wConsumed;
}
/*@AI 2026.11.12.162420//xi.hy.AI//批3: 第二按钮字解析——.0基准确认(边沿,挂起到下次回零测距后上报)/.1基准定位(电平镜像, 原版策略无消费仅保留) */
uint16_t KS_Usart3Fiber_ParseHmiBtn2(uint16_t i_wBtn2)
{
	uint16_t wConsumed = 0u;
	if (i_wBtn2 & FIBERBTN2_BASE_CONFIRM)
	{
		s_xBaseConfirmPend = 1u;
		wConsumed |= FIBERBTN2_BASE_CONFIRM;
	}
	s_xBaseLocating = (i_wBtn2 & FIBERBTN2_BASE_LOCATING) ? 1u : 0u;
	s_xHomeRetEn = (i_wBtn2 & FIBERBTN2_HOME_RET_EN) ? 1u : 0u;/*@AI 2026.11.12.164652//xi.hy.AI//批3增补: 自动返回使能电平镜像 */
	s_xPosClosedLoop = (i_wBtn2 & FIBERBTN2_POS_CLOSED) ? 1u : 0u;/*@AI 2026.11.13.113540//xi.hy.AI//批4: 闭环位置模式电平镜像 */
	/*@AI 2026.11.13.111530//定位清除消费迁至KS_SetData_485(本函数调用点仅在RW窗变化时运行, 见ConsumeLocClear注) */
	return wConsumed;
}

/*@AI 2026.11.12.162420//xi.hy.AI//批3: 基准上报事件消费(读走即清; 值=最近一次回零测距mm) */
uint8_t KS_Usart3Fiber_ConsumeBasePosEvt(float* o_rValMm)
{
	if (s_xBasePosEvt)
	{
		s_xBasePosEvt = 0u;
		if (o_rValMm != 0)
			*o_rValMm = s_rBasePosValMm;
		return 1u;
	}
	return 0u;
}

/*@AI 2026.11.12.162420//xi.hy.AI//批3: 调试模式喂入(3181.10, 由modbus485合并处每拍同步, 门控自动返回) */
void KS_Usart3Fiber_SetDbgMode(uint8_t i_xDbg)
{
	s_xFiberDbgMode = i_xDbg ? 1u : 0u;
}

/*@AI 2026.11.13.111530//xi.hy.AI//批3勘误: 定位标志清除事件消费(读走即清)——原挂在ParseHmiBtn2, 其调用点KsUpdateDataRw(HMI→本地分支)仅在RW窗数据变化时运行, 按钮静止后永不执行(真机: LOCCLEAR恒挂起) */
uint8_t KS_Usart3Fiber_ConsumeLocClear(void)
{
	if (s_xBaseLocClearPend)
	{
		s_xBaseLocClearPend = 0u;
		return 1u;
	}
	return 0u;
}


uint8_t KS_Usart3Fiber_Cmd(uint8_t i_byCmd, float f_iPos_mm, float f_iVel_mm_s)
{
	switch (i_byCmd)
	{
	case FIBER_CMD_STOP:      return KS_Usart3Fiber_Stop(0);/* 减速停止 */
	case FIBER_CMD_VEL:       return KS_Usart3Fiber_MoveVel(f_iVel_mm_s);/* 连续运动 */
	case FIBER_CMD_POS:       return KS_Usart3Fiber_MovePos(f_iPos_mm, f_iVel_mm_s);/* 定长运动 */
	case FIBER_CMD_HOME_FOR:  return KS_Usart3Fiber_Home(UR42_HOME_FORLIMIT);/* 正限位回零 */
	case FIBER_CMD_HOME_REV:  return KS_Usart3Fiber_Home(UR42_HOME_REVLIMIT);/* 负限位回零 */
	case FIBER_CMD_STOP_IMMI: return KS_Usart3Fiber_Stop(1);/* 立即停止 */
	case FIBER_CMD_SERVO_OFF: return KS_Usart3Fiber_Servo(0);/*@AI 2026.11.04.175307//xi.hy.AI//批1: 伺服脱机 */
	case FIBER_CMD_SERVO_ON:  return KS_Usart3Fiber_Servo(1);/*@AI 批1: 伺服在线(0→1=reg6清故障) */
	default:                  return 1;/* 未知命令码 */
	}
}

const StUsart3FiberSts* KS_Usart3Fiber_GetSts(void)
{
	return &g_stUsart3FiberSts;
}

/*@AI 2026.11.17.160000//xi.hy.AI//当前位置访问器重构(1632, 用户架构定版): 返回真实值float mm本体不换算不饱和;
 *换算只发生在发送边界——人机16位通道×10(0.1mm口径, modbus485.c填充处显式饱和)/主站邮箱×10(comm.c:586边界饱和);
 *原GetPosCurX10(批1, 0.1mm通道专用饱和帮手)废止: 11-07起其×10/÷10往返被复用进主站float路径,
 *把显示通道的int16饱和(±3276.7mm)泄漏进数据链(真机跑飞案位置卡3276实锤), 历史功能并入本注释 */
float KS_Usart3Fiber_GetPosCur(void)
{
	return g_rFiberPosCur;
}

/*@AI 2026.11.04.175307//xi.hy.AI//批1: 人机值域状态字映射(PARAM 1/2; WAIT_GO 10/20; RUN 11/21;
 *HOME_WAIT 30未启动/31已启动; DONE 666; TIMEOUT 777)——供 3185 上报, 与人机 iCtlSts 语义一致 */
uint16_t KS_Usart3Fiber_GetCtlStsHmi(void)
{
	switch (g_stUsart3FiberSts.byMoveState)
	{
	case FIBER_ST_PARAM:     return g_xFiberIsVelMode ? 2u : 1u;
	case FIBER_ST_WAIT_GO:   return g_xFiberIsVelMode ? 20u : 10u;
	case FIBER_ST_RUN:       return g_xFiberIsVelMode ? 21u : 11u;
	case FIBER_ST_HOME_WAIT: return g_xFiberHomeStarted ? 31u : 30u;
	case FIBER_ST_HOME_SETTLE: return 31u;/*@AI 2026.11.12.162420//xi.hy.AI//批3: 判稳期按"回零已启动"报(短暂过渡态) */
	case FIBER_ST_DONE:      return 666u;
	case FIBER_ST_TIMEOUT:   return 777u;
	default:                 return 0u;/* IDLE 与 STOP_WAIT: STOP_WAIT 报0=对齐人机按停后立即归0(联调核对项) */
	}
}

#endif /* BSP_CPU_H5 */
