/*
 * KS_FB_VISU.c
 *
 *  Created on: Jun 5, 2025
 *      Author: 24556
 */
#include "KS_FB_VISU.h"

uint16_t GetBit(uint16_t wData,uint8_t bitnum)									//unsigned short(WORD)取位
{
	uint8_t byResult;
	byResult = (uint8_t)((wData>>bitnum) & (uint16_t)0x01) ;
	return byResult;
}
uint16_t SetBit(uint8_t byBit,uint16_t wData,uint8_t bitnum)						//unsigned short(WORD)置位
{
	uint16_t wResult = wData;/*@AI 2026.10.10/非法bit值时保持原值，避免未初始化告警 */
	if(byBit==0)
	{
		wResult = wData & (~(1<<bitnum));
	}
	else if(byBit==1)
	{
		wResult = wData | (1<<bitnum);
	}
	return wResult;
}

uint32_t GetBit_DWORD(uint32_t dwData,uint8_t bitnum)							//unsigned int(DWORD)取位
{
	uint8_t byResult;
	byResult = (uint8_t)((dwData>>bitnum) & (uint32_t)0x01) ;
	return byResult;
}
uint32_t SetBit_DWORD(uint8_t byBit,uint32_t dwData,uint8_t bitnum)				//unsigned int(DWORD)置位
{
	uint32_t dwResult = dwData;/*@AI 2026.10.10/非法bit值时保持原值，避免未初始化告警 */
	if(byBit==0)
	{
		dwResult = dwData & (~(1<<bitnum));
	}
	else if(byBit==1)
	{
		dwResult = dwData | (1<<bitnum);
	}
	return dwResult;
}




