/*
 * bin_upgrade.h
 *
 *  Created on: Jul 29, 2024
 *      Author: 17500
 */

#ifndef BIN_UPGRADE_H_
#define BIN_UPGRADE_H_

#include "flash.h"
//2026.6.12.172709|wei.n+
#include "stm32h5xx_hal.h"
#include "stm32h5xx_hal_flash_ex.h"

#define SOFT_VERSION 0x12

#define STAT_INIT        0xFFFF
#define STAT_RUN         0x0000
#define STAT_RUN_BEFORE  0xF00F //upgrade finish,before enter code
#define STAT_UPGRADE     0x5AA5

#define FRAME_HEAD 0xf0f0
#define FRAME_CRC 0X06

#define BIN_STORE_BASE_ADDR STAGING_BANK_BASE/*@AI 2026-09-02: 镜像暂存区改指 bank2(0x08114000)——F4 的 USER_CODE_ADDRESS_1(0x08040000, bank1 代码区)不再使用*/

#define HTONS(x) ((((x)>>8)&0xff)|(((x)&0xff)<<8))

enum upgrade_err_list
{
   UPGRADE_ERR_NO = 0,
	 UPGRADE_ERR_START_FRAME_CRC   =1,
	 UPGRADE_ERR_START_FRAME_PARA  =2,
	 UPGRADE_ERR_PROCESS_FRAME_CRC =3,
	 UPGRADE_ERR_PROCESS_FRAME_START_CMD =4,
	 UPGRADE_ERR_PROCESS_FRAME_WRITE_FLASH =5,
	 UPGRADE_ERR_STOP_FRAME_CRC =6,
	 UPGRADE_ERR_STOP_FRAME_LOST_FLASH_SETOR =7,
	 UPGRADE_ERR_VERSION_FRAME_CRC = 8,
	 UPGRADE_ERR_PROCESS_FRAME_PARA = 9,/*@AI 2026-09-03 评审#8: PROCESS 帧长度声明与实际帧长不符*/
	 UPGRADE_ERR_STOP_FLUSH = 10,/*@AI 2026-09-04 Codex 修复#3: STOP 收尾 Flush 失败(尾块擦/写, 会话保留可重发补完成)*/
	 UPGRADE_ERR_STOP_INFO_WRITE = 11,/*@AI Codex 修复: 升级信息写 Flash 失败(会话保留可重发补完成)*/
	 UPGRADE_ERR_STOP_FLAG_WRITE = 12,/*@AI Codex 修复: 升级标志写 Flash 失败(会话保留可重发补完成)*/
	 UPGRADE_ERR_START_CLEAR_FLAG = 13,/*@AI 2026-09-05 Codex 评审#1: START 清旧 FLAG 失败(拒绝建立会话, 防 boot 搬混合镜像)*/
	 UPGRADE_ERR_START_CLEAR_INFO = 14,/*@AI 2026-09-05 Codex 评审#1: START 清旧 INFO 失败(拒绝建立会话, 防 boot 搬混合镜像)*/
	 UPGRADE_ERR_CHIP_ID = 0x20,/*@AI liu.yt.AI/2026.10.8.153000/升级镜像目标芯片不匹配*/
};


typedef enum  frame_format_analy_step
{
    STEP_HEAD  = 0,
	  STEP_CMD   = 2,
	  STEP_ADDR  = 4,
	  STEP_LEN   = 8,
	  STEP_DATA  = 10,
}Frame_Format_Analy_Step_Stype;

typedef enum start_frame_format_analy_step
{
    S_STEP_HEAD  = 0,
	  S_STEP_CMD   = 2,
	  S_STEP_LEN   = 4,
	  S_STEP_DATA  = 6,
}EnStart_Frame_Format_Analy_Step_Stype;



typedef enum Upgrade_Cmd_Analy_Step
{
    UPGRADE_START   = 0x0001,
	  UPGRADE_PROCESS = 0x0004,
	  UPGRADE_STOP    = 0x0008,
	  UPGRADE_VERSON  = 0x0010,
}Upgrade_Cmd_Analy_Step_Stype;

typedef struct
{
	 uint16_t Rec_Flash_Block_Cnt;
	 uint16_t Flash_Block_Size;
	 uint16_t Flash_Block_Num;
	 uint16_t Flag;
}StUpgrade_Para_Stype;


void Set_Iap_Flag(uint16_t Flag);
uint8_t Upgrade_Start_Handle(uint8_t*Data,uint16_t *Len);
uint8_t Upgrade_Process_Handle(uint8_t*Data,uint16_t* Len);
uint8_t Upgrade_Stop_Handle(uint8_t*Data,uint16_t* Len);
uint8_t Upgrade_Handle(uint8_t*Data,uint16_t* Len);
uint8_t Upgrade_Get_Version_Handle(uint8_t*Data,uint16_t* Len);
int16_t Generate_Check_Sum(uint8_t *Data, uint16_t Data_Len, int16_t *Check_Sum);
void Sys_Soft_Reset(void);

#endif /* BIN_UPGRADE_H_ */
