/*
 * bin_upgrade.c
 *
 *  Created on: Jul 29, 2024
 *      Author: 17500
 */

#include "bin_upgrade.h"
#include "f4_upgrade_validate.h"
#include "bsp_iap_guard.h"/*@AI 2026.10.10/固件身份校验 */
#include "upgrade_protocol.h"
#include "stdio.h"
#include "led.h"
#include "stdint.h"

StUpgrade_Para_Stype StUpGrade_Info;
#if IAP_GUARD_ENABLE
static uint32_t g_dwIapImageLen = 0u;/*@AI 2026.10.10/本次成功写入的最大镜像偏移 */
#endif
uint16_t Addr_Last = 0;

extern FLASH_EraseInitTypeDef EraseInitStruct;

HAL_StatusTypeDef Set_Iap_Flag(uint16_t Flag)
{
	uint32_t SECTORError = 0;
	HAL_StatusTypeDef eStatus;

	HAL_FLASH_Unlock();
	/* Fill EraseInit structure*/
	EraseInitStruct.TypeErase     = FLASH_TYPEERASE_SECTORS;
	EraseInitStruct.VoltageRange  = FLASH_VOLTAGE_RANGE_3;
	EraseInitStruct.Sector        = GetSector(IAP_FLAG_ADDR);
	EraseInitStruct.NbSectors     = 1;
	/* Note: If an erase operation in Flash memory also concerns data in the data or instruction cache,
	you have to make sure that these data are rewritten before they are accessed during code
	execution. If this cannot be done safely, it is recommended to flush the caches by setting the
	DCRST and ICRST bits in the FLASH_CR register. */
	eStatus = HAL_FLASHEx_Erase(&EraseInitStruct, &SECTORError);
	if(eStatus == HAL_OK)
	{
		eStatus = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,IAP_FLAG_ADDR,Flag);
	}
	HAL_FLASH_Lock();
	return eStatus;
}

uint8_t Upgrade_Handle(uint8_t*Data,uint16_t* Len)
{
	uint8_t Err = 0;
	uint16_t wFrameHead;
	uint16_t wCmd;

	if((Data == 0) || (Len == 0) ||
	   (*Len < UPGRADE_PROTOCOL_DISPATCH_MIN_LEN))
	{
		return UPGRADE_ERR_PROCESS_FRAME_PARA;
	}

	wFrameHead = (uint16_t)Data[STEP_HEAD+1]<<8 | Data[STEP_HEAD];
	wCmd = (uint16_t)Data[STEP_CMD+1]<<8 | Data[STEP_CMD];
	if(UpgradeProtocol_IsUpgradeFrame(wFrameHead, wCmd) == 0u)
	{
		return 0;/*非升级业务帧不进入升级状态机*/
	}

	if(*Len < UpgradeProtocol_GetMinFrameLen(wCmd))
	{
		return UPGRADE_ERR_PROCESS_FRAME_PARA;
	}

   switch(wCmd)
	 {
	   case UPGRADE_START:
			 Err = Upgrade_Start_Handle(Data,Len);
			 break;
		 case UPGRADE_PROCESS:
			 Err =Upgrade_Process_Handle(Data,Len);
			 break;
	   case UPGRADE_STOP:
			 if(StUpGrade_Info.Flag == 1)
			 {
				 Err = Upgrade_Stop_Handle(Data,Len);
			 }
			 break;
		 case UPGRADE_VERSON:
			 Err = Upgrade_Get_Version_Handle(Data,Len);
			 break;
		 default:
			 break;
	 }
	 return Err;
}

uint8_t Upgrade_Get_Version_Handle(uint8_t*Data,uint16_t* Len)
{
	uint8_t Err =0;
	int16_t Frame_CRC = 0;
	int16_t Caculate_CRC = 0;
	uint16_t Tmp_Len = 0;
	uint16_t Frame_Len = * Len;

	if(Frame_Len < UPGRADE_PROTOCOL_CONTROL_MIN_LEN)
	{
		/*@AI liu.yt.AI/2026.10.10/版本帧不足时先拒绝，不读取CRC。 */
		Err = UPGRADE_ERR_PROCESS_FRAME_PARA;
		goto VersionExit;
	}

	Frame_CRC = Data[Frame_Len-1]<<8|Data[Frame_Len-2];
	Generate_Check_Sum(Data,Frame_Len-2,&Caculate_CRC);
	if(Caculate_CRC!=Frame_CRC)
	{
		Err = UPGRADE_ERR_VERSION_FRAME_CRC;
	}
	Data[Tmp_Len++] = (uint8_t)FRAME_HEAD&0xff;
	Data[Tmp_Len++] = (uint16_t)FRAME_HEAD>>8;

	Data[Tmp_Len++] = (uint8_t)UPGRADE_STOP&0xff;
	Data[Tmp_Len++] = (uint16_t)UPGRADE_STOP>>8;

	Data[Tmp_Len++] = 6;  //datelen
	Data[Tmp_Len++] = 0;

	Data[Tmp_Len++] = Err;
	Data[Tmp_Len++] = 0;

	Data[Tmp_Len++] = SOFT_VERSION;
	Data[Tmp_Len++] = 0;

	Generate_Check_Sum(Data,Tmp_Len,&Caculate_CRC);
	Data[Tmp_Len++] = (uint8_t)Caculate_CRC&0xff;
	Data[Tmp_Len++] = (uint16_t)Caculate_CRC>>8;

	*Len= Tmp_Len;

VersionExit:
	if(Tmp_Len == 0u)
	{
		Data[Tmp_Len++] = (uint8_t)FRAME_HEAD & 0xff;
		Data[Tmp_Len++] = (uint16_t)FRAME_HEAD >> 8;
		Data[Tmp_Len++] = (uint8_t)UPGRADE_STOP & 0xff;
		Data[Tmp_Len++] = (uint16_t)UPGRADE_STOP >> 8;
		Data[Tmp_Len++] = 6;
		Data[Tmp_Len++] = 0;
		Data[Tmp_Len++] = Err;
		Data[Tmp_Len++] = 0;
		Data[Tmp_Len++] = SOFT_VERSION;
		Data[Tmp_Len++] = 0;
		Generate_Check_Sum(Data, Tmp_Len, &Caculate_CRC);
		Data[Tmp_Len++] = (uint8_t)Caculate_CRC & 0xff;
		Data[Tmp_Len++] = (uint16_t)Caculate_CRC >> 8;
		*Len = Tmp_Len;
	}
	return Err;
}

uint8_t Upgrade_Start_Handle(uint8_t*Data,uint16_t* Len)
{
	uint8_t Err = 0;
	int16_t Frame_CRC = 0;
	int16_t Caculate_CRC = 0;
	uint16_t Tmp_Len = 0;
	uint16_t Frame_Len = * Len;
	uint16_t wBlockNum;
	uint16_t wBlockSize;

	if(Frame_Len < UPGRADE_PROTOCOL_START_MIN_LEN)
	{
		/*@AI liu.yt.AI/2026.10.10/START帧不足时先拒绝，不读取CRC和块参数。 */
		Err = UPGRADE_ERR_START_FRAME_PARA;
		goto StartExit;
	}

	Frame_CRC = (uint16_t)Data[Frame_Len-1]<<8|Data[Frame_Len-2];
	Generate_Check_Sum(Data,Frame_Len-2,&Caculate_CRC);
	if(Caculate_CRC!=Frame_CRC)
	{
		 Err =  UPGRADE_ERR_START_FRAME_CRC;
	}

	wBlockNum = (uint16_t)Data[S_STEP_DATA+1]<<8 | Data[S_STEP_DATA+0];
	wBlockSize = (uint16_t)Data[S_STEP_DATA+3]<<8 | Data[S_STEP_DATA+2];

	if(UpgradeProtocol_IsStartParamValid(wBlockNum, wBlockSize,
			F4_UPGRADE_STORE_MAX_LEN) == 0u)
	{
		Err = UPGRADE_ERR_START_FRAME_PARA;
	}

	if(Err != 0u)
	{
		/*@AI 2026.10.10/CRC 或参数失败时不得置会话标志，防止后续 PROCESS 误写入。 */
		goto StartExit;
	}

	if(UpgradeProtocol_ShouldClearOldFlag(*(volatile uint16_t *)IAP_FLAG_ADDR) != 0u)
	{
		/*@AI liu.yt.AI/2026.10.12/新会话写暂存区前撤销历史升级请求，防止断电后boot搬运混合镜像。 */
		if(Set_Iap_Flag(STAT_RUN) != HAL_OK)
		{
			Err = UPGRADE_ERR_START_CLEAR_FLAG;
			goto StartExit;
		}
	}

	StUpGrade_Info.Flash_Block_Num = wBlockNum;
	StUpGrade_Info.Flash_Block_Size = wBlockSize;
	StUpGrade_Info.Rec_Flash_Block_Cnt = 0;
	StUpGrade_Info.Flag = 1;
#if IAP_GUARD_ENABLE
	IapGuard_SetChipIdError(0u);/*@AI liu.yt.AI/2026.10.16.101500/新升级会话清旧芯片错误提示 */
	g_dwIapImageLen = 0u;/*@AI 新升级会话重新统计真实写入范围 */
#endif

StartExit:
	Data[Tmp_Len++] = (uint8_t)FRAME_HEAD&0xff;
	Data[Tmp_Len++] = (uint16_t)FRAME_HEAD>>8;
	Data[Tmp_Len++] = (uint8_t)UPGRADE_START&0xff;
	Data[Tmp_Len++] = (uint16_t)UPGRADE_START>>8;
	Data[Tmp_Len++] = 4;  //datelen
	Data[Tmp_Len++] = 0;
	Data[Tmp_Len++] = Err;
	Data[Tmp_Len++] = 0;
	Generate_Check_Sum(Data,Tmp_Len,&Caculate_CRC);
	Data[Tmp_Len++] = (uint8_t)Caculate_CRC&0xff;
	Data[Tmp_Len++] = (uint16_t)Caculate_CRC>>8;
	*Len= Tmp_Len;
	return Err;
}

uint8_t Upgrade_Process_Handle(uint8_t*Data,uint16_t* Len)
{
	uint8_t Err =0;
	int16_t Frame_CRC = 0;
	int16_t Caculate_CRC = 0;
	uint16_t Tmp_Len = 0;
	uint16_t Frame_Len = * Len;
	uint32_t Flash_Block_Addr = 0;
	uint32_t *Flash_Data;
	uint16_t Flash_Data_Num ;
	uint8_t Ret = 0;
	uint16_t i;
	uint32_t SECTORError = 0;
#if IAP_GUARD_ENABLE
	uint32_t dwImageEnd = 0u;
#endif
	if(StUpGrade_Info.Flag == 1) //
	{
		if(Frame_Len < UPGRADE_PROTOCOL_PROCESS_MIN_LEN)
		{
			/*@AI liu.yt.AI/2026.10.10/PROCESS帧不足时先拒绝，不读取地址、长度和CRC。 */
			Err = UPGRADE_ERR_PROCESS_FRAME_PARA;
			goto ProcessExit;
		}

		Frame_CRC = Data[Frame_Len-1]<<8|Data[Frame_Len-2];
		Generate_Check_Sum(Data,Frame_Len-2,&Caculate_CRC);
		if(Caculate_CRC!=Frame_CRC)
		{
			 Err = UPGRADE_ERR_PROCESS_FRAME_CRC;
			 goto ProcessExit;
		}
		//Flash_Block_Addr =(u32) Data[STEP_ADDR]<<8|Data[STEP_ADDR+1];
		Flash_Block_Addr =(uint32_t) Data[STEP_ADDR+3]<<24|Data[STEP_ADDR+2]<<16|Data[STEP_ADDR+1]<<8|Data[STEP_ADDR];
		//Flash_Data_Num = (((uint16_t)Data[STEP_LEN+1]<<8) | Data[STEP_LEN]-1)*2/4;//
		Flash_Data_Num = ((((uint16_t)Data[STEP_LEN+1]<<8) | Data[STEP_LEN])-1)*2/4;//2025.9.9.131348+ 优化警告 by liu.yt
		Flash_Data =(uint32_t*)(Data+STEP_DATA);
		if(F4_Upgrade_ValidateProcess(Flash_Block_Addr,
				(uint32_t)Flash_Data_Num * 4u, Frame_Len) != 0u)
		{
			/*@AI 2026.10.10/帧声明长度超过实际数据或目标越过暂存区时拒绝，防止越界读写。 */
			Err = UPGRADE_ERR_PROCESS_FRAME_PARA;
			goto ProcessExit;
		}
#if IAP_GUARD_ENABLE
		dwImageEnd = Flash_Block_Addr + ((uint32_t)Flash_Data_Num * 4u);/*@AI 本帧结束偏移 */

		if(IapGuard_HasForeignChip(&Data[STEP_DATA],
				(uint32_t)Flash_Data_Num * 4u) != 0u)
		{
			/*@AI 2026.10.10/当前块已确认写给异芯片：立即失败且不写暂存区 */
			Err = UPGRADE_ERR_CHIP_ID;
			IapGuard_SetChipIdError(1u);/*@AI liu.yt.AI/2026.10.16.101500/数码管站号持续闪烁提示 */
			goto ProcessExit;
		}
#endif

		HAL_FLASH_Unlock();
		if(Flash_Block_Addr == 0)
		{
			// 2024.7.30.141333
			//Flash_Erase(BIN_STORE_BASE_ADDR);

			/* Fill EraseInit structure*/
			EraseInitStruct.TypeErase     = FLASH_TYPEERASE_SECTORS;
			EraseInitStruct.VoltageRange  = FLASH_VOLTAGE_RANGE_3;
			EraseInitStruct.Sector        = GetSector(BIN_STORE_BASE_ADDR);
			EraseInitStruct.NbSectors     = 1;
			/* Note: If an erase operation in Flash memory also concerns data in the data or instruction cache,
			you have to make sure that these data are rewritten before they are accessed during code
			execution. If this cannot be done safely, it is recommended to flush the caches by setting the
			DCRST and ICRST bits in the FLASH_CR register. */
			if(HAL_FLASHEx_Erase(&EraseInitStruct, &SECTORError) != HAL_OK)
			{
				Err = UPGRADE_ERR_PROCESS_FRAME_WRITE_FLASH;
				goto FlashExit;
			}
		}

		for(i=0;i<Flash_Data_Num;i++)
		{
			// 2024.7.30.141554
			//Ret = Flash_Write_Word(BIN_STORE_BASE_ADDR+Flash_Block_Addr,i,Flash_Data[i]);
			Ret = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,BIN_STORE_BASE_ADDR + Flash_Block_Addr,Flash_Data[i]);
			Flash_Block_Addr = Flash_Block_Addr + 4;
			if(Ret!=0)
			{
				Err = UPGRADE_ERR_PROCESS_FRAME_WRITE_FLASH;
				break;
			}
		}
#if IAP_GUARD_ENABLE
		if((Err == 0u) && (Flash_Data_Num > 0u) && (dwImageEnd > g_dwIapImageLen))
		{
			g_dwIapImageLen = dwImageEnd;/*@AI 仅成功帧推进搜索边界 */
		}
#endif
FlashExit:
		HAL_FLASH_Lock();

		if((Err == 0u) && (Flash_Data_Num > 0u))
		{
			StUpGrade_Info.Rec_Flash_Block_Cnt++;/*@AI 仅成功写入帧计入 STOP 相等校验 */
		}
	}
	else
	{
	      Err = UPGRADE_ERR_PROCESS_FRAME_START_CMD; //no receive upgrade start command
	}

ProcessExit:/*@AI 2026.10.10/统一组PROCESS应答 */
	Data[Tmp_Len++] = (uint8_t)FRAME_HEAD&0xff;
	Data[Tmp_Len++] = (uint16_t)FRAME_HEAD>>8;

	Data[Tmp_Len++] = (uint8_t)UPGRADE_PROCESS&0xff;
	Data[Tmp_Len++] = (uint16_t)UPGRADE_PROCESS>>8;

	Data[Tmp_Len++] = 4;  //datelen
	Data[Tmp_Len++] = 0;

	Data[Tmp_Len++] = Err;
	Data[Tmp_Len++] = 0;

	Generate_Check_Sum(Data,Tmp_Len,&Caculate_CRC);

	Data[Tmp_Len++] = (uint8_t)Caculate_CRC&0xff;
	Data[Tmp_Len++] = (uint16_t)Caculate_CRC>>8;
	*Len= Tmp_Len;
	return Err;
}

uint8_t Upgrade_Stop_Handle(uint8_t*Data,uint16_t* Len)
{
	uint8_t Err =0;
	int16_t Frame_CRC = 0;
	int16_t Caculate_CRC = 0;
	uint16_t Tmp_Len = 0;
	uint16_t Frame_Len = * Len;

	if(Frame_Len < UPGRADE_PROTOCOL_CONTROL_MIN_LEN)
	{
		/*@AI liu.yt.AI/2026.10.10/STOP帧不足时先拒绝，不读取CRC。 */
		Err = UPGRADE_ERR_PROCESS_FRAME_PARA;
	}
	else if(StUpGrade_Info.Flash_Block_Num== StUpGrade_Info.Rec_Flash_Block_Cnt)
	{
		Frame_CRC = Data[Frame_Len-1]<<8|Data[Frame_Len-2];
		Generate_Check_Sum(Data,Frame_Len-2,&Caculate_CRC);
		if(Caculate_CRC!=Frame_CRC)
		{
			Err = UPGRADE_ERR_STOP_FRAME_CRC;
		}
	}
	else
	{
		Err = UPGRADE_ERR_STOP_FRAME_LOST_FLASH_SETOR;////flash block receive no enough
	}

#if IAP_GUARD_ENABLE
	if(Err == 0u)
	{
		if(IapGuard_SearchImage((const void *)BIN_STORE_BASE_ADDR,
				g_dwIapImageLen) == 0u)
		{
			/*@AI 2026.10.10/STOP兜底：镜像无本机身份则失败，不写升级标志 */
			Err = UPGRADE_ERR_CHIP_ID;
			IapGuard_SetChipIdError(1u);/*@AI liu.yt.AI/2026.10.16.101500/无标记镜像也在STOP后持续闪烁 */
		}
		else
		{
			IapGuard_SetChipIdError(0u);/*@AI liu.yt.AI/2026.10.16.101500/身份正确即退出错误闪烁 */
		}
	}
#endif

	Data[Tmp_Len++] = (uint8_t)FRAME_HEAD&0xff;
	Data[Tmp_Len++] = (uint16_t)FRAME_HEAD>>8;

	Data[Tmp_Len++] = (uint8_t)UPGRADE_STOP&0xff;
	Data[Tmp_Len++] = (uint16_t)UPGRADE_STOP>>8;

	Data[Tmp_Len++] = 4;  //datelen
	Data[Tmp_Len++] = 0;

	Data[Tmp_Len++] = Err;
	Data[Tmp_Len++] = 0;

	Generate_Check_Sum(Data,Tmp_Len,&Caculate_CRC);
	Data[Tmp_Len++] = (int8_t)Caculate_CRC&0xff;
	Data[Tmp_Len++] = (int16_t)Caculate_CRC>>8;

	*Len= Tmp_Len;

	if(Err == 0u)/*@AI 2026.10.10/身份校验失败不请求boot搬运 */
	{
		if(Set_Iap_Flag(STAT_UPGRADE) != HAL_OK)
		{
			Err = UPGRADE_ERR_STOP_FLAG_WRITE;
		}
		else
		{
			StUpGrade_Info.Flag = 0;/* 只有升级请求成功落盘才结束会话，失败可重发 STOP。 */
		}
	}
	return Err;
}

int16_t  Generate_Check_Sum(uint8_t *Data, uint16_t Data_Len, int16_t *Check_Sum)
{
	int16_t err = 0;
	uint16_t cy_k;
	uint32_t cSum = 0;
	for (cy_k = 0; cy_k<Data_Len; cy_k++)
	{
		cSum += Data[cy_k];
	}
	*Check_Sum = 0x0100 - (cSum & 0x00FF);
	return err;
}

void Sys_Soft_Reset(void)
{
	__set_FAULTMASK(1);				// mask all interrupts
	//NVIC_PriorityGroupConfig(0x04);	// system soft reset
	//HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
}
