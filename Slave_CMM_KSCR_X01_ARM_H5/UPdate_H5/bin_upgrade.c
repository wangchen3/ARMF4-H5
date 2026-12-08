/*
 * bin_upgrade.c
 *
 *  Created on: Jul 29, 2024
 *      Author: 17500
 */

#include "bin_upgrade.h"
#include "bsp_iap_guard.h"/*@AI liu.yt.AI/2026.10.8.153000/引入固件身份校验*/
#include "upgrade_protocol.h"
#include "stdio.h"
#include "stdint.h"
//2026.6.12.172709|wei.n+
#include "stm32h5xx_hal_flash.h"
#include "stm32h5xx_hal_flash_ex.h"

StUpgrade_Para_Stype StUpGrade_Info;
uint16_t Addr_Last = 0;
/*@AI 2026-09-02: extern EraseInitStruct 已删——新版 flash.c 用局部擦除结构(H5_FlashEraseSectors 内部), 无全局依赖*/

/*@AI 2026-09-02 H5 IAP 实装: Set_Iap_Flag 恢复实体(boot+APP 架构已建立, 消费者=bootloader)。
 * 实现: 经 flash.c 的 Iap_Flag_Write()——擦 bank2 扇区8(0x08110000) + 16B QUADWORD 写
 * (首半字=标志值 F4 语义兼容, 其余 0xFF)。值未变时跳过(免每次开机磨 Flash)。
 * 历史: 2026-08-26 曾整体停用(当时 APP 直跑 0x08000000 无 boot, 且 F4 扇区表算错扇区擦代码)——
 * 2026-09-02 起 H5 Boot 消费标志, 本函数为 app↔boot 协议接口。 */
void Set_Iap_Flag(uint16_t Flag)
{
	(void)Iap_Flag_Write(Flag);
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

	/*@AI 2026-09-03 评审修复(低危#9): 三重防护——
	 * ① FRAME_HEAD(0xF0F0) 帧头预检: m_update_en=1 期间所有 RN_AWR 邮件都会进本函数,
	 *   业务帧前两字节(0xF0F0 位置)是共享内存地址等数据, 若恰与小整数命令字(0x0001/0x0004)撞上
	 *   会误触发升级处理。帧头预检把非升级帧挡在门外。
	 * ② STOP 门控: 只在会话进行中(Flag==1)才接受 STOP, 防止残留旧帧重复触发收尾。
	 * ③ VERSON 例外: 查版本不需要会话, 也不受帧头限制(主站在升级前查版本是合法操作)。 */
	if(UpgradeProtocol_IsUpgradeFrame(wFrameHead, wCmd) == 0u)
	{
		return 0;/*非升级帧(帧头不匹配): 静默忽略, 不组应答(避免覆写业务数据)*/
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
			 if(StUpGrade_Info.Flag == 1)/*@AI 门控: 仅会话中接受 STOP*/
			 {
				 Err = Upgrade_Stop_Handle(Data,Len);
				 /*@AI 2026-09-04 修复#11(注释与事实对齐): 本模块不写 m_update_en——它由主站经环网
					 *0x100 命令(RN_LMWR→RingNetGeneralKesaiCmd)控制开/关, APP 侧无独立 setter。
					 *旧注释宣称"通过全局变量地址直接写自清"并无对应代码, 已删; 会话防误触发
					 *实际由上方 Flag 门控+帧头预检承担。 */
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

	if(UpgradeProtocol_IsStartParamValid(wBlockNum, wBlockSize, STAGING_SIZE) == 0u)
	{
		Err = UPGRADE_ERR_START_FRAME_PARA;
	}

	/*@AI 2026-09-04 修复#7(Codex 中危): 任一前置校验失败(CRC/参数)立即早退——不置 Flag、
	 * 不复位暂存区、不清 FLAG/INFO, 坏 START 帧不破坏既有升级状态(原实现只置 Err 仍走完
	 * 全部会话状态变更, 与 PROCESS 的 CRC 早退修复不对称)。 */
	if (Err != 0)
		goto StartExit;

	/*@AI 2026-09-03 评审修复(中危#2): 新会话动暂存区前清旧 FLAG+INFO——
	 * 二次升级场景: 会话1 STOP 成功(INFO_v1+flag=0x5AA5)但未断电 → 主站直接发会话2 START →
	 * PROCESS 从 offset0 覆写暂存区前段 → 中途断电 → 上电 boot 读到 0x5AA5+旧 INFO_v1 →
	 * 按 length_v1 搬运"新头+旧尾"混合镜像 → 逐 QUADWORD 回读全过(数据一致)但终 CRC 失败
	 * → 原完好的 APP 被混合垃圾覆盖。
	 * 修复: START 时先把 FLAG 写回 RUN(0x0000,使 boot 不搬运)+清 INFO magic(使 INFO 无效)。
	 * 这样中断电后 boot 读到 flag=0x0000 → 直接跳旧 APP(未被动过) → 安全。
	 *@AI 2026-09-05 Codex 评审#1(高危): 原实现对两处清理的返回值 (void) 吞掉, 且会话建立
	 * (Flag=1)原本在清理之前——清理一旦失败: ①旧 FLAG/INFO 残留 ②会话照常建立 → PROCESS
	 * 覆写暂存区前段后断电 → boot 仍按旧 INFO 搬"新头+旧尾"混合镜像, 终 CRC 失败时原 APP
	 * 已毁(变砖, 只能调试器救援)。修复: 清理提前到会话建立之前 + 任一失败即置 Err 拒绝
	 * 建立会话(应答带错误码 13/14, 主站可重试 START)。 */
	if(Iap_Flag_Read() != STAT_RUN)
	{
		if(Iap_Flag_Write(STAT_RUN) != HAL_OK)/*清 FLAG: boot 不再搬运旧残留 */
		{
			Err = UPGRADE_ERR_START_CLEAR_FLAG;
			goto StartExit;
		}
	}
	{
		UpgradeInfo clearInfo = {0};/*全零 magic → INFO 无效*/
		if(Upgrade_Info_Write(&clearInfo) != HAL_OK)/*清 INFO magic(全零使 boot INFO 校验必败) */
		{
			Err = UPGRADE_ERR_START_CLEAR_INFO;
			goto StartExit;
		}
	}

	/*@AI 2026-09-05 Codex 评审#1: 会话建立移到旧元数据清理成功之后——清理失败时 Flag 保持 0,
	 * 后续 PROCESS 帧被其入口的 Flag==1 检查整体拒绝, 暂存区零触碰 */
	StUpGrade_Info.Flash_Block_Num = wBlockNum;
	StUpGrade_Info.Flash_Block_Size = wBlockSize;
	StUpGrade_Info.Rec_Flash_Block_Cnt = 0;
	StUpGrade_Info.Flag = 1;
	Staging_Reset();/*@AI 2026-09-02: START 时复位暂存区状态机(偏移基点/擦除水位/CRC 初值), PROCESS 帧按序追加*/
#if IAP_GUARD_ENABLE
	IapGuard_SetChipIdError(0u);/*@AI liu.yt.AI/2026.10.16.101500/新升级会话清旧芯片错误提示 */
#endif
StartExit:/*@AI 修复#7: 统一出口(校验失败/正常完成都在此组应答) */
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
	uint16_t Flash_Data_Num ;
	uint8_t Ret = 0;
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
			 goto ProcessExit;/*@AI 2026-09-03 评审修复(中危#4): CRC 失败早退——
				 * 原实现只置 Err 继续执行, 坏数据仍被 Staging_Write 写入暂存区并计入 CRC;
				 * 且坏帧的偏移被消费后, 主站重发同帧会因 offset 不匹配被判乱序→会话死锁 */
		}

		/*@AI 2026-09-03 评审修复(低危#8): STEP_LEN 与实际帧长交叉校验——
		 * 原实现不校验长度字段与 Frame_Len 的一致性, 单字节翻转可使 Flash_Data_Num
		 * 暴涨到 32767, Staging_Write 从 m_ram 8KB 缓冲越读约 120KB 相邻 RAM */
		Flash_Block_Addr =(uint32_t) Data[STEP_ADDR+3]<<24|Data[STEP_ADDR+2]<<16|Data[STEP_ADDR+1]<<8|Data[STEP_ADDR];
		Flash_Data_Num = ((((uint16_t)Data[STEP_LEN+1]<<8) | Data[STEP_LEN])-1)*2/4;//2025.9.20.132239 优化警告，增加括号
		{
			/* 帧内数据区实际字节数 = Frame_Len - STEP_DATA - 2(CRC); Flash_Data_Num*4 不应超过它 */
			uint16_t wActualDataBytes = (Frame_Len > (STEP_DATA + 2)) ? (Frame_Len - STEP_DATA - 2) : 0;
			if((uint32_t)Flash_Data_Num * 4U > (uint32_t)wActualDataBytes)
			{
				Err = UPGRADE_ERR_PROCESS_FRAME_PARA;/*@AI 长度声明超实际帧长: 拒收防越读*/
				goto ProcessExit;
			}
		}

#if IAP_GUARD_ENABLE
		if(IapGuard_HasForeignChip(&Data[STEP_DATA], (uint32_t)Flash_Data_Num * 4U) != 0u)
		{
			/*@AI liu.yt.AI/2026.10.8.153000/当前块已确认写给异芯片: 立即失败且不写暂存区,
			 *上位机逐段检查可在本块收到0x20。 */
			Err = UPGRADE_ERR_CHIP_ID;
			IapGuard_SetChipIdError(1u);/*@AI liu.yt.AI/2026.10.16.101500/数码管站号持续闪烁提示 */
			goto ProcessExit;
		}
#endif

		/*@AI 2026-09-02 H5 IAP 实装: 镜像数据经 Staging 流式状态机写入 bank2 暂存区(0x08114000)——
		 * 内部完成攒 16B→递进擦→QUADWORD 编程+CRC 累计; 首块擦除已内含于递进擦(无需 F4 式
		 * "偏移==0 时显式擦大扇区"), 擦除按需 8KB/次(ISR 内单次阻塞最小化); 重发帧幂等跳过、
		 * 乱序/超 944K 拒收(替代 F4 版裸写循环的全部语义)。 */
		HAL_FLASH_Unlock();
		Ret = (uint8_t)Staging_Write(Flash_Block_Addr, &Data[STEP_DATA], (uint32_t)Flash_Data_Num * 4U);
		HAL_FLASH_Lock();
		if(Ret == 1)
		{
			Ret = 0;/*重发帧幂等跳过(Staging_Write 返回 1): 非错误, 但也不计数*/
		}
		else if(Ret == 0 && Flash_Data_Num > 0)
		{
			StUpGrade_Info.Rec_Flash_Block_Cnt++;/*@AI 2026-09-03 评审#5: 仅新写成功才计数——
			 * 原实现在写入前无条件 Cnt++, 被幂等跳过的重发帧也计数, STOP 的精确相等校验永败 */
		}
		else if(Ret > 1)
		{
			Err = UPGRADE_ERR_PROCESS_FRAME_WRITE_FLASH;
		}
	}
	else
	{
	      Err = UPGRADE_ERR_PROCESS_FRAME_START_CMD; //no receive upgrade start command
	}

ProcessExit:/*@AI 2026-09-03 评审#4: 统一出口(正常流/早退均到达)——组应答帧+返回错误码*/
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

	/*@AI 2026-09-04 修复#4+#8+#3+#1(Codex 高危): STOP 收尾链重排——
	 * ① 先完成全部持久化动作(Flush→INFO→FLAG), 全部成功后才清会话 Flag、最后组应答:
	 *    原实现"先组应答(Err=0 上线)→后收尾"使 Flush/INFO/FLAG 失败无法反映到线上,
	 *    主站误判升级成功; 且 Flag 在收尾前清零, 失败后重发 STOP 被 Flag 门控拒绝, 无法补完成。
	 * ② info.length 改用 Staging_RealLen()(真实字节, 与 CRC 同口径)——原用 Flush 返回值
	 *    (16 取整含补齐), 与 Staging_Crc(只算真实字节)口径不一致, 非 16 对齐镜像搬运后
	 *    终 CRC 必败(boot 按 length 算 CRC 多算补齐字节)。
	 * ③ Staging_Flush 语义已改为 0=成功/非 0=错误码(原返回 flushed_end, 成功值与失败
	 *    截断值同形, 尾块写失败会带着截断长度写 INFO/FLAG)。
	 * ④ 失败路径保留 Flag=1: Flush(幂等)/INFO/FLAG 写均可重入, 主站重发 STOP 即补完成。 */
	if(Err == 0)
	{
		UpgradeInfo info;
		/*@AI 2026-09-05 16系列评审回迁修复(高危): Staging_Flush 内部不含 Flash 锁控制(依赖调用方),
		 * 本调用点此前无 HAL_FLASH_Unlock——最后一次 Lock 在 PROCESS 路径, 镜像总长非 16 的倍数时
		 * 尾块擦/写发生在 LOCK=1 下静默失败(HAL 写 NSCR 被忽略), STOP 却仍写 INFO+FLAG 报成功,
		 * 断电后 boot 搬出终 CRC 必败的截断镜像(S8 真机当时镜像恰 16 对齐未暴露)。补 Unlock/Lock。 */
		HAL_FLASH_Unlock();
		if(Staging_Flush() != 0)/* 尾字节补 0xFF 写出末个 QUADWORD(0=成功) */
		{
			Err = UPGRADE_ERR_STOP_FLUSH;
		}
#if IAP_GUARD_ENABLE
		else if(IapGuard_SearchImage((const void *)BIN_STORE_BASE_ADDR, Staging_RealLen()) == 0u)
		{
			/*@AI liu.yt.AI/2026.10.8.153000/STOP兜底: 镜像内无本机身份则失败, 不写INFO/FLAG */
			Err = UPGRADE_ERR_CHIP_ID;
			IapGuard_SetChipIdError(1u);/*@AI liu.yt.AI/2026.10.16.101500/无标记镜像也在STOP后持续闪烁 */
		}
		else
#endif
		{
			IapGuard_SetChipIdError(0u);/*@AI liu.yt.AI/2026.10.16.101500/身份正确即退出错误闪烁 */
			info.magic = INFO_MAGIC;
			info.length = Staging_RealLen();/*真实镜像长度(与 CRC 同口径, 不含尾块补齐)*/
			info.crc32 = Staging_Crc();/* Flush 后=全镜像 CRC32(真实字节逐个累计) */
			info.rsv = 0xFFFFFFFFUL;

			if(Upgrade_Info_Write(&info) != HAL_OK)
			{
				Err = UPGRADE_ERR_STOP_INFO_WRITE;
			}
			else if(Iap_Flag_Write(STAT_UPGRADE) != HAL_OK)
			{
				Err = UPGRADE_ERR_STOP_FLAG_WRITE;
			}
		}
		HAL_FLASH_Lock();/*@AI 回迁修复: Lock 移到收尾块尾(INFO/FLAG 写自带锁控制, 外层 Lock 兜底归位*/
	}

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

	/*@AI 修复#8: 仅全部收尾成功才结束会话——失败保留 Flag=1, 主站重发 STOP 走幂等收尾补完成 */
	if(Err == 0)
	{
		StUpGrade_Info.Flag = 0;//clear start upgrade flag
	}

	/*@AI 用户决策(维持): 不自复位(与 F4 一致, 靠主站/人工断电重启, boot 读 0x5AA5 搬运) */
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
	/*@AI 2026-09-02 H5 IAP 实装: 保持不调用、不补全——用户决策 STOP 后不自复位(与 F4 现网一致,
	 * 靠主站/人工断电重启; boot 开机凭 0x5AA5 标志搬运)。此函数保留 F4 原样以维持接口兼容。 */
}
