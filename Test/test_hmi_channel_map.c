/*
 * 人机通道位置锁定（光纤行走相关的字段）。
 * 这些字段在通讯结构体里的位置就是人机通道地址；退役的字段原位留预留字，后面的字段不许挪。
 * 谁改了字段顺序，这里编译就不过。区表首地址见 modbus485.c 的 KS_DataInit_Comm_485_V2。
 */

#include <stddef.h>
#include "modbus485.h"

#define EX_OFF(ch)	(2*((ch)-1-120))	/* 只写扩展区首地址(0基)120 */
#define RW_OFF(ch)	(2*((ch)-1-3120))	/* 读写区首地址(0基)3120 */

_Static_assert(sizeof(DynaData_WO_485_Ex)==240, "只写扩展区是120个字");
_Static_assert(sizeof(Data_RW)==240, "读写区是120个字");
_Static_assert(sizeof(VisuCommData)==6085, "通讯数据结构体总大小");

/* 只写扩展区 */
_Static_assert(offsetof(DynaData_WO_485_Ex,wDirAndMode_FiberMove)==EX_OFF(132), "通道0132");
_Static_assert(offsetof(DynaData_WO_485_Ex,uiVel_FiberMove)==EX_OFF(133), "通道0133");
_Static_assert(offsetof(DynaData_WO_485_Ex,uiDistanceOut_FiberMove)==EX_OFF(134), "通道0134");
_Static_assert(offsetof(DynaData_WO_485_Ex,uiPulsePerCycle_FiberMove)==EX_OFF(135), "通道0135");
_Static_assert(offsetof(DynaData_WO_485_Ex,uiDistancePerCycle_FiberMove)==EX_OFF(136), "通道0136");
_Static_assert(offsetof(DynaData_WO_485_Ex,uiWaveWidth)==EX_OFF(137), "通道0137");
_Static_assert(offsetof(DynaData_WO_485_Ex,wUr42Status_FiberMove)==EX_OFF(138), "通道0138");
_Static_assert(offsetof(DynaData_WO_485_Ex,iHomeDis_FiberMove)==EX_OFF(139), "通道0139 回零距离");
_Static_assert(offsetof(DynaData_WO_485_Ex,wRsv_0140)==EX_OFF(140), "通道0140(已退役)");
_Static_assert(offsetof(DynaData_WO_485_Ex,iPosCur_FiberMove)==EX_OFF(141), "通道0141");
_Static_assert(offsetof(DynaData_WO_485_Ex,iRsv_0142)==EX_OFF(142), "通道0142(已退役)");
_Static_assert(offsetof(DynaData_WO_485_Ex,wU3_SendCnt)==EX_OFF(143), "通道0143");
_Static_assert(offsetof(DynaData_WO_485_Ex,wU3_RecvCnt)==EX_OFF(144), "通道0144");
_Static_assert(offsetof(DynaData_WO_485_Ex,wU3_TimeoutCnt)==EX_OFF(145), "通道0145");
_Static_assert(offsetof(DynaData_WO_485_Ex,wU3_ErrCnt)==EX_OFF(146), "通道0146");
_Static_assert(offsetof(DynaData_WO_485_Ex,wAlarmCode_FiberMove)==EX_OFF(147), "通道0147");
_Static_assert(offsetof(DynaData_WO_485_Ex,wMoveCmdEcho_FiberMove)==EX_OFF(148), "通道0148");
_Static_assert(offsetof(DynaData_WO_485_Ex,wHomeCmdEcho_FiberMove)==EX_OFF(149), "通道0149");
_Static_assert(offsetof(DynaData_WO_485_Ex,wHwId_FiberMove)==EX_OFF(150), "通道0150");
//Yang.zj 2026.12.23.120139 预留起始通道更正为0165(0151~0164已有字段)
_Static_assert(offsetof(DynaData_WO_485_Ex,aRsv_HignComm)==EX_OFF(165), "通道0165起是预留");

/* 读写区 */
_Static_assert(offsetof(Data_RW,wState_FiberMove)==RW_OFF(3181), "通道3181");
_Static_assert(offsetof(Data_RW,wAlarm_FiberMove)==RW_OFF(3182), "通道3182");
_Static_assert(offsetof(Data_RW,iDistanceIn_FiberMove)==RW_OFF(3183), "通道3183");
_Static_assert(offsetof(Data_RW,iPosCur_FiberMove)==RW_OFF(3184), "通道3184");
_Static_assert(offsetof(Data_RW,iStsSlave_FiberMove)==RW_OFF(3185), "通道3185");
_Static_assert(offsetof(Data_RW,iFiberMoveBasePosFromSlave)==RW_OFF(3186), "通道3186");
_Static_assert(offsetof(Data_RW,wBtn_FiberMove)==RW_OFF(3187), "通道3187");
_Static_assert(offsetof(Data_RW,wRsv_3188)==RW_OFF(3188), "通道3188(已退役)");
_Static_assert(offsetof(Data_RW,wBtn2_FiberMove)==RW_OFF(3189), "通道3189");
//Yang.zj 2026.12.23.120139 预留起始通道更正为3197(3190~3196已有字段)
_Static_assert(offsetof(Data_RW,awRsv_RdWr)==RW_OFF(3197), "通道3197起是预留");

int main(void)
{
	return 0;
}
