/*
 * usart3_comm.c
 *
 *  Created on: Dec 16, 2026
 *      Author: 24556
 */
#include "usart3_comm.h"
#include "string.h"//内存操作

#if BSP_CPU_H5

extern UART_HandleTypeDef huart3;//usart.c(H5工程)定义的串口3句柄

//全局变量@和人机那路485(modbus485.c)顶部的同名变量一一对应
uint8_t g_abySendDataBuff_Ur42[SENDBUFF_NUM]={0};//发送buff
uint16_t g_iNeedSendNum_Ur42 = 0;//需要发送的个数
uint16_t g_iSendNum_Act_Ur42 = 0;//实际发送的个数
uint8_t g_xDataSendDne_Ur42 = FALSE;//串口数据发送完成标志
uint8_t g_abyCycleQueue_Ur42[CYCLEQUEUE_NUM] = {0};//队列大小@从sa下一个开始写最新的
int16_t g_iQueueSa_Ur42 = 0,g_iQueueEd_Ur42 = 0;//队列起始
uint8_t g_xInitCycleQueue_Ur42 = FALSE;//初始化队列@开机在KS_DataInit_Comm_Ur42里做了
uint8_t g_byCycleQueueFullCnt_Ur42 = 0;//队列满计数
uint16_t g_uiORECnt_Ur42 = 0;//上溢中断发生次数
volatile uint16_t g_uiCycleCommTimer_Ur42 = 0,g_uiTimeOutTimer_Ur42 = 0;//循环通讯计时器(ms)、超时计时器(ms)@在时间中断中处理

uint16_t g_uiSendDataCnt_Ur42 = 0;//发送的计数
uint16_t g_uiRecvDataCnt_Ur42 = 0;//接收的计数
uint16_t g_uiRecvErrDataCnt_Ur42 = 0;//接收出错的计数
uint16_t g_uiTimeOutDataCnt_Ur42 = 0;//超时计数
uint8_t g_xConnectOk_Ur42 = 0;//通讯正常标志

StData_Comm g_stData_Comm_Ur42 = {0};//串口3的通讯数据@一个站
Ur42Data g_stUr42Data = {0};//UR42寄存器镜像
uint8_t g_axResend_Ur42[USART3_REGIDX_CMD] = {0};//只写区的重发标志@下标就是区号
uint32_t g_dwEncRdCnt_Ur42 = 0;//编码器采样计数@每读一次加1
uint8_t g_xEncMove_Ur42 = 0;//读完状态字之后编码器动过

//定时器4@1ms@串口3发送前给方向脚留切换时间@485用的是定时器2,两路各用各的互不打扰
TIM_HandleTypeDef htim4;

//@AI 2026.12.16.141637//xi.hy.AI//新建:定时器4初始化@只开更新中断不启动计数,等发送时再启动
void KS_Tim4Init(void)
{
	__HAL_RCC_TIM4_CLK_ENABLE();

	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 100 - 1;//100MHz/100=1MHz
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.Period = 1000 - 1;//1MHz*1000=1ms
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if(HAL_TIM_Base_Init(&htim4) != HAL_OK)
		return;

	HAL_NVIC_SetPriority(TIM4_IRQn, 3, 3);
	HAL_NVIC_EnableIRQ(TIM4_IRQn);

	htim4.Instance->SR = 0u;//先开中断向量 再清标志 最后开中断@反过来会在初始化时提前进一次中断
	__HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
}

//定时器4@1ms@时间到了写发送首字节
void TIM4_IRQHandler(void)
{
	if(__HAL_TIM_GET_IT_SOURCE(&htim4, TIM_IT_UPDATE)!=RESET &&//中断使能了
		__HAL_TIM_GET_FLAG(&htim4, TIM_FLAG_UPDATE))//更新中断有效
	{
		if(huart3.Instance != NULL)//串口3没初始化时不能写发送寄存器
			BSP_UART_TX(huart3.Instance) = g_abySendDataBuff_Ur42[0];

		__HAL_TIM_DISABLE(&htim4);//计时器取消使能,等下次发送的时候在使能
		__HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);//清除更新中断标志
		if(__HAL_TIM_GET_FLAG(&htim4, TIM_FLAG_UPDATE))//清完回读还是有效就补一次中断
			NVIC_SetPendingIRQ(TIM4_IRQn);
		HAL_TIM_IRQHandler(&htim4);
	}
}

//@AI 2026.12.16.141637//xi.hy.AI//新建:启动一帧中断发送@切发送方向 1ms后由定时器4中断写首字节,后面的字节在发送完成中断里续发
//返回0已启动 1串口3未初始化或帧长非法
uint8_t KSStartSendBuffByIRQ_Ur42(void)
{
	if(huart3.Instance == 0)
		return 1;
	if(g_iNeedSendNum_Ur42 == 0 || g_iNeedSendNum_Ur42 > SENDBUFF_NUM)
		return 1;

	g_xDataSendDne_Ur42 = FALSE;//开始新的一帧
	g_iSendNum_Act_Ur42 = 0;//首字节由定时器4中断发出,这里还是0

	USART3_TX_EN(TRANSMIT_EN_USART3);//切换为发送总线

	__HAL_TIM_SET_COUNTER(&htim4, 0);
	__HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
	if(__HAL_TIM_GET_FLAG(&htim4, TIM_FLAG_UPDATE))//清完回读还是有效就补一次中断
		NVIC_SetPendingIRQ(TIM4_IRQn);

	__HAL_TIM_ENABLE(&htim4);//启动1ms延时

	return 0;
}

//@AI 2026.12.16.141637//xi.hy.AI//新建:接收队列里还没处理的字节数
uint16_t KS_GetRecvNum_Ur42()
{
	return (uint16_t)(((uint32_t)g_iQueueEd_Ur42+CYCLEQUEUE_NUM-(uint32_t)g_iQueueSa_Ur42)%CYCLEQUEUE_NUM);
}

//串口3中断函数@逐分支同人机那路的USART2_IRQHandler
void USART3_IRQHandler()
{
	uint8_t byRecBuff;
	int16_t index = 0;

	//队列初始化,外部标记控制@主要用于接收
	if(g_xInitCycleQueue_Ur42)
	{
		KS_InitQueue((uint32_t)g_abyCycleQueue_Ur42,(sizeof(g_abyCycleQueue_Ur42)),&g_iQueueSa_Ur42,&g_iQueueEd_Ur42);//初始化队列
		g_xInitCycleQueue_Ur42 = FALSE;
		g_byCycleQueueFullCnt_Ur42 = 0;
	}

	if(((BSP_UART_SR(huart3.Instance)>>5) & 0x1u)==1u)//接收有数据了
	{
		//将数据写入到循环队列中去
		byRecBuff = (uint8_t)BSP_UART_RX(huart3.Instance);
		index = g_iQueueEd_Ur42 + 1;//计算写入的位置
		if(index >= CYCLEQUEUE_NUM)//非法值处理
			index = 0;

		if(index == g_iQueueSa_Ur42)//队列满了,不更新写入位置|增加一个满的计数
		{
			g_abyCycleQueue_Ur42[index] = byRecBuff;//写入@最后一个值会被覆盖
			g_byCycleQueueFullCnt_Ur42 += 1;//记录满
			//不更新g_iQueueEd_Ur42
		}
		else//还有地方
		{
			g_abyCycleQueue_Ur42[index] = byRecBuff;//写入
			g_iQueueEd_Ur42 = index;//更新队列值
		}
	}
	else if(__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TC) != RESET)//发送完成@至少已经发送了一个
	{
		//清除发送完成标志位@准备发送下一个
		__HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_TC);

		if(g_iNeedSendNum_Ur42 == 0)//没有在发的帧@是使能发送器时的空闲帧
			return;

		g_iSendNum_Act_Ur42 += 1;//统计实际发送的个数@第一次进入的时候,应该已经发送了一个了

		if(g_iNeedSendNum_Ur42 <= g_iSendNum_Act_Ur42)//一帧发完
		{
			g_xDataSendDne_Ur42 = TRUE;//发送完成了
			USART3_TX_EN(RECEIVE_EN_USART3);//切换为接收状态
			g_iSendNum_Act_Ur42 = 0;//发送完成的时候清除实际发送计数
		}
		else
		{
			if(g_iSendNum_Act_Ur42>=0 && g_iSendNum_Act_Ur42<SENDBUFF_NUM)//索引合法性判断
				BSP_UART_TX(huart3.Instance) = g_abySendDataBuff_Ur42[g_iSendNum_Act_Ur42];
		}
	}
	else//接收溢出中断
	{
		if(__HAL_UART_GET_FLAG(&huart3, UART_FLAG_ORE)!= RESET)//清除上溢中断
		{
			__HAL_UART_CLEAR_FLAG(&huart3,UART_FLAG_ORE);
			byRecBuff = (uint8_t)BSP_UART_RX(huart3.Instance);
			g_uiORECnt_Ur42 += 1;//上溢次数加1
		}
	}
}

//@AI 2026.12.16.141637//xi.hy.AI//新建:设置一个寄存器区@数据格式固定是保持寄存器
void KS_SetRegArea_Ur42(LP_StRegisterAreaAttibute i_pstStRegisterArea,//寄存器区的属性
						uint8_t i_byType_RW,//读写方式@0只读 1只写 2读写
						uint16_t i_wModbusAdr,//寄存器的首地址
						int16_t i_iRegisterNum,//寄存器的个数
						uint32_t i_dwDataAdrSa,//数据的起始地址
						uint32_t i_dwxNeedReSendAdr)//重发标志的地址@只读区填0
{
	i_pstStRegisterArea->byType_RW = i_byType_RW;
	i_pstStRegisterArea->byType_Data = 4;
	i_pstStRegisterArea->xCommEn = TRUE;
	i_pstStRegisterArea->wModbusAdr = i_wModbusAdr;
	i_pstStRegisterArea->iRegisterNum = i_iRegisterNum;
	i_pstStRegisterArea->dwDataAdrSa = i_dwDataAdrSa;
	i_pstStRegisterArea->dwxNeedReSendAdr = i_dwxNeedReSendAdr;
	memset(i_pstStRegisterArea->awBackData,0,sizeof(i_pstStRegisterArea->awBackData));
}

//@AI 2026.12.16.141637//xi.hy.AI//新建:串口3通讯初始化
void KS_DataInit_Comm_Ur42(void)
{
	memset(&g_stData_Comm_Ur42,0,sizeof(g_stData_Comm_Ur42));
	g_stData_Comm_Ur42.xCommEn = TRUE;//通讯使能
	g_stData_Comm_Ur42.byModbusId = USART3_MODBUS_ID;

	KS_Tim4Init();
	KS_InitQueue((uint32_t)g_abyCycleQueue_Ur42,(sizeof(g_abyCycleQueue_Ur42)),(int16_t *)&g_iQueueSa_Ur42,(int16_t *)&g_iQueueEd_Ur42);//初始化队列

	//只写区@挂重发标志:开机和掉线重连后全量下发
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_EN],1,USART3_WO_EN_ADR,1,(uint32_t)&g_stUr42Data.wEn,(uint32_t)&g_axResend_Ur42[USART3_REGIDX_EN]);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_VEL_L],1,USART3_WO_VEL_ADR,1,(uint32_t)&g_stUr42Data.wVel_L,(uint32_t)&g_axResend_Ur42[USART3_REGIDX_VEL_L]);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_VEL_H],1,USART3_WO_VEL_ADR+1,1,(uint32_t)&g_stUr42Data.wVel_H,(uint32_t)&g_axResend_Ur42[USART3_REGIDX_VEL_H]);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_DIST_L],1,USART3_WO_DIST_ADR,1,(uint32_t)&g_stUr42Data.wDist_L,(uint32_t)&g_axResend_Ur42[USART3_REGIDX_DIST_L]);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_DIST_H],1,USART3_WO_DIST_ADR+1,1,(uint32_t)&g_stUr42Data.wDist_H,(uint32_t)&g_axResend_Ur42[USART3_REGIDX_DIST_H]);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_MODE],1,USART3_WO_MODE_ADR,1,(uint32_t)&g_stUr42Data.wMode,(uint32_t)&g_axResend_Ur42[USART3_REGIDX_MODE]);
	//读写区@不挂重发标志:命令开机先读后写,不盲写
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_CMD],2,USART3_RW_CMD_ADR,1,(uint32_t)&g_stUr42Data.wMoveCmd,0);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_HOME],2,USART3_RW_HOME_ADR,1,(uint32_t)&g_stUr42Data.wHomeCmd,0);
	//只读区
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_ENC],0,USART3_RO_ENC_ADR,1,(uint32_t)&g_stUr42Data.wEncPos,0);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_STS],0,USART3_RO_STS_ADR,1,(uint32_t)&g_stUr42Data.wSts,0);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_ALM],0,USART3_RO_ALM_ADR,1,(uint32_t)&g_stUr42Data.wAlarmCode,0);
	KS_SetRegArea_Ur42(&g_stData_Comm_Ur42.astStRegisterArea[USART3_REGIDX_POS],0,USART3_RO_POS_ADR,2,(uint32_t)&g_stUr42Data.wEncPosOpenLoop_L,0);
}

//@AI 2026.12.16.141637//xi.hy.AI//新建:UR42寄存器镜像读到整机参数
void KsUpdateDataUr42(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	uint16_t wSts = g_stUr42Data.wSts;//UR42状态字

	i_pstStGlobalParam->wSts_FiberMove = wSts;
	i_pstStGlobalParam->wEncPos_FiberMove = g_stUr42Data.wEncPos;
	i_pstStGlobalParam->wEncPosOpenLoop_L_FiberMove = g_stUr42Data.wEncPosOpenLoop_L;
	i_pstStGlobalParam->wEncPosOpenLoop_H_FiberMove = g_stUr42Data.wEncPosOpenLoop_H;
	i_pstStGlobalParam->wAlarmCode_FiberMove = g_stUr42Data.wAlarmCode;
	i_pstStGlobalParam->wMoveCmd_FiberMove = g_stUr42Data.wMoveCmd;//读回:6已执行
	i_pstStGlobalParam->wHomeCmd_FiberMove = g_stUr42Data.wHomeCmd;//读回:4回零完成
	i_pstStGlobalParam->dwEncRdCnt_FiberMove = g_dwEncRdCnt_Ur42;
	i_pstStGlobalParam->xEncMove_FiberMove = g_xEncMove_Ur42;
	i_pstStGlobalParam->xLinkOk_FiberMove = g_xConnectOk_Ur42;

	i_pstStGlobalParam->wUr42Status_FiberMove = wSts&0x00FF;//通道0138:低8位状态字
	KSSetDataBit(&i_pstStGlobalParam->wUr42Status_FiberMove,(uint8_t)g_stUr42Data.wEn,8);//bit8伺服使能
	KSSetDataBit(&i_pstStGlobalParam->wUr42Status_FiberMove,g_xConnectOk_Ur42,9);//bit9链路正常

	//通道0143~0146:串口3通讯计数
	i_pstStGlobalParam->wU3_SendCnt_FiberMove = g_uiSendDataCnt_Ur42;
	i_pstStGlobalParam->wU3_RecvCnt_FiberMove = g_uiRecvDataCnt_Ur42;
	i_pstStGlobalParam->wU3_TimeoutCnt_FiberMove = g_uiTimeOutDataCnt_Ur42;
	i_pstStGlobalParam->wU3_ErrCnt_FiberMove = g_uiRecvErrDataCnt_Ur42;
}

//@AI 2026.12.16.141637//xi.hy.AI//新建:整机参数写到UR42寄存器镜像
void KS_SetData_Ur42(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	g_stUr42Data.wEn = i_pstStGlobalParam->wEn_FiberMove;
	g_stUr42Data.wVel_L = (uint16_t)(i_pstStGlobalParam->dwVelCmd_FiberMove&0xFFFF);
	g_stUr42Data.wVel_H = (uint16_t)(i_pstStGlobalParam->dwVelCmd_FiberMove>>16);
	g_stUr42Data.wDist_L = (uint16_t)(i_pstStGlobalParam->dwMovePulseCmd_FiberMove&0xFFFF);
	g_stUr42Data.wDist_H = (uint16_t)(i_pstStGlobalParam->dwMovePulseCmd_FiberMove>>16);
	g_stUr42Data.wMoveCmd = i_pstStGlobalParam->wMoveCmd_FiberMove;
	g_stUr42Data.wHomeCmd = i_pstStGlobalParam->wHomeCmd_FiberMove;
}

//@AI 2026.12.16.141637//xi.hy.AI//新建:串口3通讯@主循环每圈调用,流程同人机那路的KSModbus485_Master
void KSModbusUr42Comm()
{
	uint8_t abyRecvData[RECEIVEBUFF_NUM] = {0};//收到的数据
	uint8_t abyData_Wr[SENDBUFF_NUM] = {0};//写入的数据数组
	uint8_t bySendNum = 0;//发送的字节个数
	uint8_t byErrCodeFrSlav = 0;//设备返回错误码
	uint8_t xDataRecvDne = FALSE;//一帧接收正确
	uint8_t xThrowDataRdBack = FALSE;//读回的数据扔掉
	uint8_t byRWSts = 0;//读写状态@0无动作 1写入 2读取
	uint8_t i = 0;
	int16_t iRtn = 0;//收包函数的返回值
	LP_StRegisterAreaAttibute pstStRegisterArea = 0;//寄存器区的属性

	//静态变量
	static uint8_t byCurRegisterIndex = 0;//当前的寄存器区索引
	static uint8_t xNextRegister = TRUE;//切换下个寄存器区标志
	static uint8_t xWring = FALSE;//写入中
	static uint8_t xRding = FALSE;//读取中
	static uint8_t byRecvDataNum = 0,byFunCode = 0,byRegisterNum = 0;//在途帧的期望接收字节数 功能码 寄存器个数
	static uint16_t wAdrSa = 0;//在途帧的寄存器首地址
	static uint8_t bySessRegIdx = 0xFF;//在途帧的寄存器区索引
	static uint8_t abyData_Wr_Tx[MODBUS_VAR_MAX*2] = {0};//在途写帧实际发出去的数据
	static uint8_t byTimeOutCnt = 0;//连续超时次数
	static uint8_t xEncChanged = FALSE;//上一个编码器采样有没有变化
	static uint16_t wEncPos_Pre = 0;//上一个编码器采样的值

	if(xWring || xRding)//处于读写过程中
	{
		if(g_uiTimeOutTimer_Ur42>USART3_MODBUS_TIMEOUT)//超时了
		{
			g_uiTimeOutDataCnt_Ur42 = g_uiTimeOutDataCnt_Ur42+1;
			byTimeOutCnt = byTimeOutCnt+1;
			if(byTimeOutCnt>=10)//连续10帧超时@认为断线了
			{
				g_xConnectOk_Ur42 = FALSE;
			}
		}
		else if(KS_GetRecvNum_Ur42()>=byRecvDataNum)//够数了才收@收包函数把队列里现有的字节都取走
		{
			iRtn = KS_GetRecvData_Comm(abyRecvData,
									byRecvDataNum,
									(int16_t *)&g_iQueueSa_Ur42,//队列起始
									(int16_t *)&g_iQueueEd_Ur42,//队列结束
									g_abyCycleQueue_Ur42,//队列中的数据
									&byErrCodeFrSlav,
									&xDataRecvDne,
									USART3_MODBUS_ID,
									byFunCode,
									wAdrSa,
									byRegisterNum,
									TRUE,
									NULL);
			if(xDataRecvDne)//数据成功接收了
			{
				pstStRegisterArea = &g_stData_Comm_Ur42.astStRegisterArea[bySessRegIdx];
				if(iRtn==1)//写入的数据返回来了
				{
					//备份取实际发出去的内容@命令在途时业务改了值,差异留着下一帧接着写
					memcpy(pstStRegisterArea->awBackData,abyData_Wr_Tx,(size_t)pstStRegisterArea->iRegisterNum*2);
				}
				else if(iRtn==2)//读取的数据返回来了
				{
					//只检查有写入需求的@备份值变化了认为需要写入,则丢掉读回来的数据
					xThrowDataRdBack = FALSE;
					if(pstStRegisterArea->byType_RW == 1 || pstStRegisterArea->byType_RW == 2)
					{
						if(KS_DataCmp(pstStRegisterArea))
							xThrowDataRdBack = TRUE;
					}

					if(!xThrowDataRdBack)
					{
						//读取到的数据更新到镜像
						memcpy((void*)pstStRegisterArea->dwDataAdrSa,abyRecvData,pstStRegisterArea->iRegisterNum * 2);
						KS_UpdateBackData(pstStRegisterArea);//更新备份值

						if(bySessRegIdx == USART3_REGIDX_ENC)//读到编码器:记下这次有没有变化,有变化置动过标志
						{
							g_dwEncRdCnt_Ur42 = g_dwEncRdCnt_Ur42+1;
							xEncChanged = (uint8_t)(g_stUr42Data.wEncPos != wEncPos_Pre);
							wEncPos_Pre = g_stUr42Data.wEncPos;
							if(xEncChanged)
							{
								g_xEncMove_Ur42 = TRUE;
							}
						}
						else if(bySessRegIdx == USART3_REGIDX_STS)//读到状态字:清动过标志
						{
							g_xEncMove_Ur42 = FALSE;
						}
					}
				}
				else if(iRtn<0)//帧完整但校验或协议错
				{
					g_uiRecvErrDataCnt_Ur42 = g_uiRecvErrDataCnt_Ur42+1;
				}

				if(iRtn == 1 || iRtn == 2)//真收到应答才算链路通
				{
					g_xConnectOk_Ur42 = TRUE;
					byTimeOutCnt = 0;
					g_uiRecvDataCnt_Ur42 = g_uiRecvDataCnt_Ur42+1;
				}
			}
			else//防御:够数了却没收成@按出错处理
			{
				g_uiRecvErrDataCnt_Ur42 = g_uiRecvErrDataCnt_Ur42+1;
			}
		}
		else
		{
			return;//等数据
		}

		//这一帧结束了
		xWring = FALSE;//写入中
		xRding = FALSE;//读取中
		xNextRegister = TRUE;//切换
		g_uiTimeOutTimer_Ur42 = 0;//清除超时计数
		g_xDataSendDne_Ur42 = FALSE;//清除发送完成标志
		bySessRegIdx = 0xFF;
		//清掉队列里的残留数据@防影响下一帧
		KS_InitQueue((uint32_t)g_abyCycleQueue_Ur42,(sizeof(g_abyCycleQueue_Ur42)),(int16_t *)&g_iQueueSa_Ur42,(int16_t *)&g_iQueueEd_Ur42);
	}

	if(!xNextRegister)//上一帧还没结束
	{
		return;
	}
	//两帧之间至少隔USART3_MODBUS_CYCLE
	if(g_uiCycleCommTimer_Ur42<USART3_MODBUS_CYCLE)
	{
		return;
	}

	//离线就启动重发@开机和掉线重连后只写区全量下发
	if (!g_xConnectOk_Ur42)
	{
		for(i = 0;i < USART3_REGIDX_CMD;i++)
			g_axResend_Ur42[i] = TRUE;
	}

	//选区@有待写的区先写,按区号先后:参数区排在命令区前面,电机不会带着旧参数走
	byRWSts = 0;
	for(i=0;i<USART3_REGAREA_NUM;i++)
	{
		pstStRegisterArea = &g_stData_Comm_Ur42.astStRegisterArea[i];
		if(pstStRegisterArea->byType_RW == 1 || pstStRegisterArea->byType_RW == 2)
		{
			if(KS_CheckRWSts_V2(pstStRegisterArea) == 1)//重发标志 > 数据有变化
			{
				byCurRegisterIndex = i;
				byRWSts = 1;
				break;
			}
		}
	}
	if(byRWSts == 0 && xEncChanged)//上一个编码器采样有变化@只读编码器:插一帧别的就分不清转向
	{
		byCurRegisterIndex = USART3_REGIDX_ENC;
		byRWSts = 2;
	}
	if(byRWSts == 0)//其余从上一个区的下一个区号起轮询@只读区和读写区才有读动作
	{
		for(i=1;i<=USART3_REGAREA_NUM;i++)
		{
			byCurRegisterIndex = (uint8_t)((byCurRegisterIndex+1)%USART3_REGAREA_NUM);
			pstStRegisterArea = &g_stData_Comm_Ur42.astStRegisterArea[byCurRegisterIndex];
			if(pstStRegisterArea->byType_RW == 0 || pstStRegisterArea->byType_RW == 2)
			{
				byRWSts = 2;
				break;
			}
		}
		if(byRWSts == 0)//没有可通讯的区
			return;
	}
	pstStRegisterArea = &g_stData_Comm_Ur42.astStRegisterArea[byCurRegisterIndex];

	if(byRWSts == 1)//执行写入
	{
		memcpy(abyData_Wr,(void*)pstStRegisterArea->dwDataAdrSa,pstStRegisterArea->iRegisterNum * 2);//拷贝到目标数组中
		//拼包
		if(KS_PackDataToSend(TRUE,1,TRUE,USART3_MODBUS_ID,
				0,0,pstStRegisterArea->wModbusAdr,pstStRegisterArea->iRegisterNum,
				abyData_Wr,g_abySendDataBuff_Ur42,&bySendNum,&byRecvDataNum,&byFunCode) != 0 || bySendNum == 0)
		{
			g_uiRecvErrDataCnt_Ur42 = g_uiRecvErrDataCnt_Ur42+1;//组帧失败
			return;
		}
		memcpy(abyData_Wr_Tx,abyData_Wr,(size_t)pstStRegisterArea->iRegisterNum*2);//记下实际发出去的内容
	}
	else//执行读取
	{
		//拼包
		if(KS_PackDataToSend(FALSE,1,TRUE,USART3_MODBUS_ID,
				pstStRegisterArea->wModbusAdr,pstStRegisterArea->iRegisterNum,0,0,
				abyData_Wr,g_abySendDataBuff_Ur42,&bySendNum,&byRecvDataNum,&byFunCode) != 0 || bySendNum == 0)
		{
			g_uiRecvErrDataCnt_Ur42 = g_uiRecvErrDataCnt_Ur42+1;//组帧失败
			return;
		}
	}

	wAdrSa = pstStRegisterArea->wModbusAdr;
	byRegisterNum = (uint8_t)(pstStRegisterArea->iRegisterNum);
	bySessRegIdx = byCurRegisterIndex;
	g_iNeedSendNum_Ur42 = bySendNum;
	xWring = (uint8_t)(byRWSts == 1);
	xRding = (uint8_t)(byRWSts == 2);
	if(KSStartSendBuffByIRQ_Ur42() != 0)//启动失败@串口3未就绪或帧长非法,撤销这一帧,差异还在下一帧重发
	{
		xWring = FALSE;
		xRding = FALSE;
		bySessRegIdx = 0xFF;
		g_uiRecvErrDataCnt_Ur42 = g_uiRecvErrDataCnt_Ur42+1;
		return;
	}
	xNextRegister = FALSE;
	g_uiTimeOutTimer_Ur42 = 0;//读写数据的时候清除
	g_uiCycleCommTimer_Ur42 = 0;//两帧间隔从这里起算
	g_uiSendDataCnt_Ur42 = g_uiSendDataCnt_Ur42+1;
}

#endif
