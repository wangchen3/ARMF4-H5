/*
 * 串口3通讯(KSModbusUr42Comm)宿主测试：假UR42、假时间，把发帧顺序和收发规则跑一遍。
 * usart3_comm.c 原样编进来；它调用的 modbus485.c 协议函数在这里给替身（那个文件依赖HAL，电脑上编不了）。
 * 时间按10ms一格走；UR42收到请求46ms后应答（实测它应答就这么慢）。
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "usart3_comm.h"

/* usart3_comm.c 里没在头文件里声明的全局量 */
extern int16_t g_iQueueSa_Ur42,g_iQueueEd_Ur42;
extern uint8_t g_abyCycleQueue_Ur42[CYCLEQUEUE_NUM];
extern uint8_t g_abySendDataBuff_Ur42[SENDBUFF_NUM];
extern uint16_t g_iNeedSendNum_Ur42;
extern Ur42Data g_stUr42Data;
extern uint16_t g_uiSendDataCnt_Ur42,g_uiRecvDataCnt_Ur42,g_uiTimeOutDataCnt_Ur42,g_uiRecvErrDataCnt_Ur42;
extern uint8_t g_xConnectOk_Ur42;
extern uint32_t g_dwEncRdCnt_Ur42;
extern uint8_t g_xEncMove_Ur42;
extern StData_Comm g_stData_Comm_Ur42;

/* 芯片替身的实体 */
StubTimReg stub_tim_regs;
int stub_tim_en;
int stub_tx_dir;
UART_HandleTypeDef huart3;
static StubUartReg stUartReg;
static StGlobalParam stStGlobalParam;//整机参数

/*---------------- modbus485.c 协议函数的替身 ----------------*/
void KS_InitQueue(uint32_t i_dwQueueAdrSa,int16_t i_iQueueLen,int16_t* i_piQueueSa,int16_t* i_piQueueEd)
{
	if(i_piQueueSa!=0 && i_piQueueEd!=0 && i_dwQueueAdrSa!=0 && i_iQueueLen>0)
	{
		*i_piQueueSa=0;
		*i_piQueueEd=0;
		memset((void*)i_dwQueueAdrSa,0,(int32_t)i_iQueueLen);
	}
}

static uint16_t Crc16(const uint8_t* pbyData,int iLen)
{
	uint16_t wCrc=0xFFFF;
	int i,j;

	for(i=0;i<iLen;i++)
	{
		wCrc=(uint16_t)(wCrc^pbyData[i]);
		for(j=0;j<8;j++)
		{
			if(wCrc&1)
				wCrc=(uint16_t)((wCrc>>1)^0xA001);
			else
				wCrc=(uint16_t)(wCrc>>1);
		}
	}
	return wCrc;
}

int16_t KS_PackDataToSend(uint8_t i_xFlag_DataCmd,uint8_t i_byType_RegisterOrCoils,uint8_t i_xBigEndian,uint8_t i_byModbusId,
								uint16_t i_wAdr_Rd,uint8_t i_byRegisterNum_Rd,uint16_t i_wAdr_Wr,uint8_t i_byRegisterNum_Wr,
								uint8_t i_pabyData_Wr[SENDBUFF_NUM],uint8_t i_pabySendData_Buff[SENDBUFF_NUM],
								uint8_t* i_pbySendDataNum,uint8_t* i_pbyRecvDataNum,uint8_t* i_pbyFunCode)
{
	int n=0;
	uint16_t wCrc;

	i_pabySendData_Buff[n++]=i_byModbusId;
	if(i_xFlag_DataCmd)
	{
		i_pabySendData_Buff[n++]=0x10;
		i_pabySendData_Buff[n++]=(uint8_t)(i_wAdr_Wr>>8);
		i_pabySendData_Buff[n++]=(uint8_t)i_wAdr_Wr;
		i_pabySendData_Buff[n++]=0;
		i_pabySendData_Buff[n++]=i_byRegisterNum_Wr;
		i_pabySendData_Buff[n++]=(uint8_t)(i_byRegisterNum_Wr*2);
		memcpy(&i_pabySendData_Buff[n],i_pabyData_Wr,i_byRegisterNum_Wr*2);
		if(i_xBigEndian)/* 线上先发高字节 */
		{
			int k;
			for(k=0;k<i_byRegisterNum_Wr;k++)
			{
				uint8_t by=i_pabySendData_Buff[n+2*k];
				i_pabySendData_Buff[n+2*k]=i_pabySendData_Buff[n+2*k+1];
				i_pabySendData_Buff[n+2*k+1]=by;
			}
		}
		n+=i_byRegisterNum_Wr*2;
		*i_pbyRecvDataNum=8;
		*i_pbyFunCode=0x10;
	}
	else
	{
		i_pabySendData_Buff[n++]=0x03;
		i_pabySendData_Buff[n++]=(uint8_t)(i_wAdr_Rd>>8);
		i_pabySendData_Buff[n++]=(uint8_t)i_wAdr_Rd;
		i_pabySendData_Buff[n++]=0;
		i_pabySendData_Buff[n++]=i_byRegisterNum_Rd;
		*i_pbyRecvDataNum=(uint8_t)(5+2*i_byRegisterNum_Rd);
		*i_pbyFunCode=0x03;
	}
	wCrc=Crc16(i_pabySendData_Buff,n);
	i_pabySendData_Buff[n++]=(uint8_t)wCrc;
	i_pabySendData_Buff[n++]=(uint8_t)(wCrc>>8);
	*i_pbySendDataNum=(uint8_t)n;
	return 0;
}

/* 行为照真函数：队列里现有的字节全取走；收够期望字节数才算收成并提交读指针 */
int16_t KS_GetRecvData_Comm(uint8_t i_pabyRecvData[RECEIVEBUFF_NUM],uint8_t i_byRecvDataNum,int16_t* i_piQueueSa,int16_t* i_piQueueEd,
								uint8_t i_pabyCycleQueue[CYCLEQUEUE_NUM],uint8_t* i_pbyErrCodeFrSlaver,uint8_t* i_xRecvDataOk,
								uint8_t i_byModbusId,uint8_t i_byFunCode,uint16_t i_wAdrSa,uint8_t i_byRegisterNum,uint8_t i_xBigEndian,
								uint8_t i_pabyRecvDataAct[CYCLEQUEUE_NUM])
{
	int16_t iSa=*i_piQueueSa,iEd=*i_piQueueEd,iRtn=0;
	int n=(int)((iEd+CYCLEQUEUE_NUM-iSa)%CYCLEQUEUE_NUM),i;
	uint8_t abyFr[RECEIVEBUFF_NUM],xOk=FALSE,byErr=0;

	if(n>RECEIVEBUFF_NUM)
		n=RECEIVEBUFF_NUM;
	for(i=0;i<n;i++)
	{
		iSa++;
		if(iSa>=CYCLEQUEUE_NUM)
			iSa=0;
		abyFr[i]=i_pabyCycleQueue[iSa];
	}
	if(n>=i_byRecvDataNum && i_byRecvDataNum!=0)
	{
		xOk=TRUE;
		if(abyFr[0]!=i_byModbusId)
			iRtn=-1;
		else if(abyFr[1]&0x80)
		{
			iRtn=-2;
			byErr=abyFr[2];
		}
		else if((abyFr[1]&0x7F)!=i_byFunCode)
			iRtn=-3;
		else if(i_byFunCode==0x10)
			iRtn=(uint16_t)((abyFr[2]<<8)|abyFr[3])==i_wAdrSa?1:-5;
		else if(i_byFunCode==0x03)
		{
			if(abyFr[2]==i_byRegisterNum*2)
			{
				int k;
				memcpy(i_pabyRecvData,&abyFr[3],abyFr[2]);
				if(i_xBigEndian)/* 收回来的是高字节在前,换成内存里的低字节在前 */
				{
					for(k=0;k<i_byRegisterNum;k++)
					{
						uint8_t by=i_pabyRecvData[2*k];
						i_pabyRecvData[2*k]=i_pabyRecvData[2*k+1];
						i_pabyRecvData[2*k+1]=by;
					}
				}
				iRtn=2;
			}
			else
				iRtn=-4;
		}
		if(Crc16(abyFr,n)!=0)
			iRtn=-6;
	}
	if(xOk)
	{
		*i_piQueueSa=iSa;
		*i_piQueueEd=iEd;
	}
	*i_xRecvDataOk=xOk;
	if(i_pbyErrCodeFrSlaver!=0)
		*i_pbyErrCodeFrSlaver=byErr;
	(void)i_pabyRecvDataAct;
	return iRtn;
}

uint8_t KS_DataCmp(LP_StRegisterAreaAttibute pstStRegisterArea)
{
	uint16_t awDataTmp[MODBUS_VAR_MAX] = {0};
	uint16_t uiLenth = (uint16_t)(pstStRegisterArea->iRegisterNum * 2);

	memcpy(awDataTmp,(void*)pstStRegisterArea->dwDataAdrSa,uiLenth);
	return (uint8_t)(memcmp(awDataTmp,(void*)pstStRegisterArea->awBackData,sizeof(awDataTmp))!=0);
}

void KS_UpdateBackData(LP_StRegisterAreaAttibute pstStRegisterArea)
{
	memcpy(&pstStRegisterArea->awBackData,(void*)pstStRegisterArea->dwDataAdrSa,(size_t)pstStRegisterArea->iRegisterNum * 2);
}

uint8_t KS_CheckRWSts_V2(LP_StRegisterAreaAttibute pstStRegisterArea)
{
	uint8_t rtn = 0,byRWSts = 0;
	uint8_t* pxNeedReSend = (uint8_t*)pstStRegisterArea->dwxNeedReSendAdr;

	if(pxNeedReSend!=0)
	{
		if(*pxNeedReSend)
		{
			*pxNeedReSend = FALSE;
			if(pstStRegisterArea->byType_RW==1 || pstStRegisterArea->byType_RW==2)
				byRWSts = 1;
		}
	}
	if(byRWSts==0)
	{
		if(pstStRegisterArea->byType_RW == 1 || pstStRegisterArea->byType_RW == 2)
		{
			rtn = KS_DataCmp(pstStRegisterArea);
			if(rtn)
				byRWSts = 1;
		}
	}
	if(byRWSts==0)
	{
		if(pstStRegisterArea->byType_RW==0 || pstStRegisterArea->byType_RW==2)
			byRWSts = 2;
	}
	return byRWSts;
}

/* 位函数照抄自 modbus485.c（行走业务要用）*/
uint8_t KSGetDataBit(void* pData,uint8_t BitId)
{
	const uint8_t* pbyData = (const uint8_t*)pData;

	if (BitId>31)
		return FALSE;
	return (uint8_t)(((pbyData[BitId / 8u] >> (BitId % 8u)) & 0x01u) ? TRUE:FALSE);
}

void KSSetDataBit(void* pData,uint8_t value,uint8_t BitId)
{
	uint8_t* pbyData = (uint8_t*)pData;
	uint8_t byMask;

	if (BitId>31)
		return;
	byMask = (uint8_t)(1u << (BitId % 8u));
	if(value != 0u)
		pbyData[BitId / 8u] |= byMask;
	else
		pbyData[BitId / 8u] &= (uint8_t)(~byMask);
}

/*---------------- 假UR42 ---------------- */
struct tagFrame{
	uint8_t byWr;/* 1写 0读 */
	uint16_t wAdr;
	uint16_t wVal;
	int iMs;/* 请求发出的时刻 */
};
static struct tagFrame astLog[8000];
static int iLogNum;
static int iTimeMs;
static int xSilent;/* 1不应答 */
static uint16_t awSlaveReg[128];
static int xCmdConsumed;/* 写过reg70之后第一次读回6 */
static int xHomeDone;/* reg71读回4 */
static int iEncStep;/* 编码器每读一次走多少 */
static int xPend;
static uint8_t abyPend[SENDBUFF_NUM];
static int iPendLen,iPendAt;

static uint16_t SlaveRead(int iAdr)
{
	if(iAdr==11)
		awSlaveReg[11]=(uint16_t)(awSlaveReg[11]+iEncStep);
	if(iAdr==70 && xCmdConsumed)/* 运动命令执行后寄存器自清回6,一直保持到下次写 */
	{
		xCmdConsumed=0;
		awSlaveReg[70]=6;
	}
	if(iAdr==71)
		return (uint16_t)(xHomeDone?4:awSlaveReg[71]);
	return awSlaveReg[iAdr];
}

static void SlaveOnRequest(const uint8_t* pbyFrame,int iLen)
{
	uint16_t wAdr=(uint16_t)((pbyFrame[2]<<8)|pbyFrame[3]);
	uint8_t byNum=pbyFrame[5],i;

	assert(pbyFrame[0]==USART3_MODBUS_ID);
	assert(Crc16(pbyFrame,iLen-2)==(uint16_t)((pbyFrame[iLen-1]<<8)|pbyFrame[iLen-2]));
	astLog[iLogNum].byWr=(uint8_t)(pbyFrame[1]==0x10);
	astLog[iLogNum].wAdr=wAdr;
	astLog[iLogNum].iMs=iTimeMs;
	if(pbyFrame[1]==0x10)
	{
		uint16_t wVal=(uint16_t)((pbyFrame[7]<<8)|pbyFrame[8]);/* 0x10帧:站号 功能码 地址2字 个数2字 字节数 数据 */
		assert(byNum==1);
		astLog[iLogNum].wVal=wVal;
		awSlaveReg[wAdr]=wVal;
		if(wAdr==70)
			xCmdConsumed=1;
		iPendLen=0;
		abyPend[iPendLen++]=pbyFrame[0];
		abyPend[iPendLen++]=pbyFrame[1];
		abyPend[iPendLen++]=pbyFrame[2];
		abyPend[iPendLen++]=pbyFrame[3];
		abyPend[iPendLen++]=0;
		abyPend[iPendLen++]=1;
	}
	else
	{
		astLog[iLogNum].wVal=SlaveRead(wAdr);
		iPendLen=0;
		abyPend[iPendLen++]=pbyFrame[0];
		abyPend[iPendLen++]=pbyFrame[1];
		abyPend[iPendLen++]=(uint8_t)(byNum*2);
		for(i=0;i<byNum;i++)
		{
			uint16_t wVal=SlaveRead((int)(wAdr+i));
			abyPend[iPendLen++]=(uint8_t)(wVal>>8);
			abyPend[iPendLen++]=(uint8_t)wVal;
		}
	}
	iLogNum++;
	{
		uint16_t wCrc=Crc16(abyPend,iPendLen);
		abyPend[iPendLen++]=(uint8_t)wCrc;
		abyPend[iPendLen++]=(uint8_t)(wCrc>>8);
	}
	xPend=1;
	iPendAt=iTimeMs+46;
}

static void SlaveRespond(void)
{
	int i;

	if(!xPend || xSilent || iTimeMs<iPendAt)
		return;
	for(i=0;i<iPendLen;i++)/* 和串口中断一样往环形队列里放 */
	{
		int16_t index=(int16_t)(g_iQueueEd_Ur42+1);
		if(index>=CYCLEQUEUE_NUM)
			index=0;
		if(index!=g_iQueueSa_Ur42)
		{
			g_abyCycleQueue_Ur42[index]=abyPend[i];
			g_iQueueEd_Ur42=index;
		}
	}
	xPend=0;
}

/* 行走业务在这里写整机参数（真工程里是 KsUpdateDataUr42 和 KS_SetData_Ur42 之间的 KS_FB_FiberMove） */
static void (*pfnBusiness)(StGlobalParam* i_pstStGlobalParam);

static void Loop(void)
{
	if(stub_tim_en)/* 一帧开始发了 */
	{
		stub_tim_en=0;
		SlaveOnRequest(g_abySendDataBuff_Ur42,g_iNeedSendNum_Ur42);
	}
	KsUpdateDataUr42(&stStGlobalParam);
	if(pfnBusiness!=0)
		pfnBusiness(&stStGlobalParam);
	KS_SetData_Ur42(&stStGlobalParam);
	KSModbusUr42Comm();
}

static void RunMs(int iMs)
{
	int t,k;

	for(t=0;t<iMs/10;t++)
	{
		iTimeMs+=10;
		g_uiCycleCommTimer_Ur42+=10;
		g_uiTimeOutTimer_Ur42+=10;
		SlaveRespond();
		for(k=0;k<20;k++)
		{
			Loop();
			SlaveRespond();
		}
	}
}

static int LogFind(int iFrom,uint8_t byWr,uint16_t wAdr)
{
	int i;
	for(i=iFrom;i<iLogNum;i++)
	{
		if(astLog[i].byWr==byWr && astLog[i].wAdr==wAdr)
			return i;
	}
	return -1;
}

/* 定长：速度15000 行程20000 命令1 */
static void BizPosMove(StGlobalParam* i_pstStGlobalParam)
{
	pfnBusiness=0;
	i_pstStGlobalParam->dwVelCmd_FiberMove=15000;
	i_pstStGlobalParam->dwMovePulseCmd_FiberMove=20000;
	i_pstStGlobalParam->wMoveCmd_FiberMove=1;
}

static void BizSet2(StGlobalParam* i_pstStGlobalParam)
{
	pfnBusiness=0;
	i_pstStGlobalParam->wMoveCmd_FiberMove=2;
}

static void BizSet0(StGlobalParam* i_pstStGlobalParam)
{
	pfnBusiness=0;
	i_pstStGlobalParam->wMoveCmd_FiberMove=0;
}

int main(void)
{
	int i,j,i0,i1,iEnc0,iSilent0,iMinGap,nRead;
	static const uint16_t awFirst[6]={6,64,65,68,69,72};

	setvbuf(stdout,NULL,_IONBF,0);
	huart3.Instance=&stUartReg;
	KS_DataInit_Comm_Ur42();
	stStGlobalParam.wEn_FiberMove=1;

	/* 1. 开机：只写区按区号顺序各写一次 */
	RunMs(3000);
	assert(iLogNum>=6);
	for(i=0;i<6;i++)
	{
		assert(astLog[i].byWr==1 && astLog[i].wAdr==awFirst[i]);
	}
	printf("开机下发顺序: ");
	for(i=0;i<6;i++)
		printf("%d ",astLog[i].wAdr);
	printf("\n");

	/* 2. 轮询：命令 回零 编码器 状态字 报警码 脉冲总数 六个区一圈一圈转 */
	nRead=0;
	for(i=6;i<iLogNum && nRead<12;i++)
	{
		if(astLog[i].byWr==0)
		{
			int k=(nRead)%6;
			uint16_t want[6]={70,71,11,75,60,39};
			assert(astLog[i].wAdr==want[k]);
			nRead++;
		}
	}
	assert(nRead==12);
	printf("轮询顺序: ");
	for(i=6;i<12;i++)
		printf("%d ",astLog[i].wAdr);
	printf("\n");

	/* 3. 链路：发一帧收一帧，编码器每6帧读一次 */
	printf("3秒: 发%u 收%u 超时%u 错%u 连通%d 编码器读%lu次 链路%d\n",
		g_uiSendDataCnt_Ur42,g_uiRecvDataCnt_Ur42,g_uiTimeOutDataCnt_Ur42,g_uiRecvErrDataCnt_Ur42,g_xConnectOk_Ur42,
		(unsigned long)g_dwEncRdCnt_Ur42,g_stData_Comm_Ur42.astStRegisterArea[0].byType_RW);
	assert(g_xConnectOk_Ur42==1);
	assert(g_uiTimeOutDataCnt_Ur42==0 && g_uiRecvErrDataCnt_Ur42==0);
	assert(g_uiSendDataCnt_Ur42-g_uiRecvDataCnt_Ur42<=1);
	assert(g_dwEncRdCnt_Ur42>=5);

	/* 4. 参数先于命令：速度 行程 命令同一拍变，先写64 68 再写70 */
	i0=iLogNum;
	pfnBusiness=BizPosMove;
	RunMs(800);
	i1=LogFind(i0,1,70);
	assert(i1>0 && astLog[i1].wVal==1);
	assert(LogFind(i0,1,64)>0 && LogFind(i0,1,64)<i1);
	assert(LogFind(i0,1,68)>0 && LogFind(i0,1,68)<i1);
	assert(astLog[LogFind(i0,1,64)].wVal==15000 && astLog[LogFind(i0,1,68)].wVal==20000);
	printf("参数先于命令: 第%d帧写64 第%d帧写68 第%d帧写70\n",LogFind(i0,1,64),LogFind(i0,1,68),i1);
	assert(LogFind(LogFind(i0,1,70)+1,1,70)<0);/* 这一段只写了一次70 */

	/* 5. 命令读回：UR42执行后reg70读回6，镜像和整机参数都变成6 */
	i0=LogFind(i0,0,70);
	assert(i0>0 && astLog[i0].wVal==6);
	assert(g_stUr42Data.wMoveCmd==6 && stStGlobalParam.wMoveCmd_FiberMove==6);

	/* 6. 写帧在途时业务改了值：应答回来后新值接着写出去 */
	i0=iLogNum;
	pfnBusiness=BizSet2;/* 业务写70=2 */
	for(j=0;LogFind(i0,1,70)<0 && j<200;j++)
		RunMs(10);
	assert(j<200);
	pfnBusiness=BizSet0;/* 70=2还在路上,业务改成0 */
	RunMs(800);
	i1=LogFind(i0,1,70);
	assert(i1>0 && astLog[i1].wVal==2);
	i1=LogFind(i1+1,1,70);
	assert(i1>0 && astLog[i1].wVal==0);
	printf("在途改值: 70=2 之后第%d帧补写 70=0\n",i1);

	/* 7. 编码器在动：只读编码器；停了以后下一帧是状态字，动过标志清掉 */
	iEnc0=(int)g_dwEncRdCnt_Ur42;
	iEncStep=100;
	RunMs(1000);
	for(i=1;i<=5;i++)
		assert(astLog[iLogNum-i].byWr==0 && astLog[iLogNum-i].wAdr==11);
	assert(g_dwEncRdCnt_Ur42-iEnc0>=8);
	assert(g_xEncMove_Ur42==1);
	iEncStep=0;
	i0=iLogNum;
	RunMs(300);
	i1=LogFind(i0,0,11);
	assert(i1>0 && astLog[i1+1].wAdr==75);
	assert(g_xEncMove_Ur42==0);
	printf("编码器在动1秒只读编码器%lu次，停后下一帧是%d\n",(unsigned long)(g_dwEncRdCnt_Ur42-iEnc0),astLog[i1+1].wAdr);

	/* 8. 掉线：连续超时判离线；回来后只写区重新全量下发，再接着轮询 */
	iSilent0=(int)g_uiTimeOutDataCnt_Ur42;
	i0=iLogNum;
	xSilent=1;
	RunMs(3000);
	assert(g_uiTimeOutDataCnt_Ur42-iSilent0>=10);
	assert(g_xConnectOk_Ur42==0);
	xSilent=0;
	RunMs(1500);
	assert(g_xConnectOk_Ur42==1);
	i1=-1;/* 掉线期间每帧都是区0的超时写,回来后紧跟一次成功的区0和后面五个区 */
	for(j=i0;j+6<=iLogNum;j++)
	{
		for(i=0;i<6;i++)
		{
			if(!(astLog[j+i].byWr==1 && astLog[j+i].wAdr==awFirst[i]))
				break;
		}
		if(i==6)
		{
			i1=j;
			break;
		}
	}
	assert(i1>0);
	printf("掉线%u次超时，回来后重新下发: ",(unsigned)(g_uiTimeOutDataCnt_Ur42-iSilent0));
	for(i=0;i<6;i++)
		printf("%d ",astLog[i1+i].wAdr);
	printf("\n");

	/* 9. 两帧之间至少隔50ms */
	iMinGap=10000;
	for(i=1;i<iLogNum;i++)
	{
		int d=astLog[i].iMs-astLog[i-1].iMs;
		if(d>0 && d<iMinGap)
			iMinGap=d;
	}
	printf("最小帧间隔%dms，共%d帧\n",iMinGap,iLogNum);
	assert(iMinGap>=50);

	(void)stub_tx_dir;
	(void)huart3;
	printf("UR42_ENGINE_TEST_OK\n");
	return 0;
}
