/*
 * flash.c
 *
 * @AI 2026-09-02 H5 在线升级实装版——按 H5 扇区语义全新编写(原 F4 版 GetSector/位掩码表作废)。
 * 提供: 扇区换算(bank1/2 自动判)/16B QUADWORD 编程/IAP 标志读写/升级信息写入/
 *       镜像暂存区流式写状态机(攒16B→递进擦→写+回读+CRC累计)/CRC32 逐位实现。
 * 与 boot 侧(Slave_CMM_KSCR_X01_ARM_H5_Boot/Core/Src/main.c)的同名逻辑保持算法一致。
 */

#include "flash.h"

/*@AI 共用断言风格: 无断言, 错误经返回值传递 */

/*==================== 扇区换算(H5 语义) ====================*/
/*@AI 返回地址所在 bank(擦除时 Banks 参数须独占传入) */
uint32_t GetSectorBank(uint32_t Address)
{
	return (Address >= FLASH_BANK2_BASE) ? FLASH_BANK_2 : FLASH_BANK_1;
}

/*@AI 返回 bank 内纯索引(H5 HAL 的 Sector 字段语义; bank2 扇区号从 0 重计) */
uint32_t GetSector(uint32_t Address)
{
	if (Address >= FLASH_BANK2_BASE)
		return (Address - FLASH_BANK2_BASE) / H5_SECTOR_SIZE;
	return (Address - STM32_FLASH_BASE) / H5_SECTOR_SIZE;
}

/*==================== 基础读(保留原接口) ====================*/
uint32_t Flash_Read_Word(uint32_t faddr)
{
	return *(volatile uint32_t *)faddr;
}

uint16_t Flash_Read_Buf(uint32_t ReadAddr, uint32_t *pBuffer, uint32_t NumToRead)
{
	uint32_t i;
	uint16_t DatLenth = 0;
	for (i = 0; i < NumToRead; i++)
	{
		pBuffer[i] = Flash_Read_Word(ReadAddr);
		ReadAddr += 4;
		if (0xffffffff == pBuffer[i])
			DatLenth++;
		else
			DatLenth = 0;
	}
	return DatLenth;
}

/*==================== H5 擦写原语 ====================*/
/*@AI 擦指定 bank 的连续扇区——Banks 必须独占(FLASH_BANK_1/2 二选一, H5 HAL 断言要求) */
HAL_StatusTypeDef H5_FlashEraseSectors(uint32_t Banks, uint32_t firstSector, uint32_t nbSectors)
{
	FLASH_EraseInitTypeDef e;
	uint32_t err = 0;

	e.TypeErase = FLASH_TYPEERASE_SECTORS;
	e.Banks = Banks;
	e.Sector = firstSector;
	e.NbSectors = nbSectors;
	return HAL_FLASHEx_Erase(&e, &err);
}

/*@AI 16 字节 QUADWORD 编程——H5 唯一主 Flash 编程粒度:
 * dst 须 16B 对齐(H5 HAL 硬要求), 第 3 参是源数据地址(非数值, 与 F4 的 WORD 语义不同)。
 * src 不要求对齐(HAL 内部按字节拷入 128bit 缓冲), 但调用方惯例传 16B 对齐缓冲。 */
HAL_StatusTypeDef H5_FlashWriteQuad(uint32_t dst, const void *src16)
{
	if (dst & 0x0FUL)
		return HAL_ERROR;/* 目标未 16B 对齐——直接拒绝, 防错位写 */
	return HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, dst, (uint32_t)(uintptr_t)src16);
}

/*==================== IAP 标志 / 升级信息 ====================*/
uint16_t Iap_Flag_Read(void)
{
	return *(volatile uint16_t *)IAP_FLAG_ADDR;/* 首半字=F4 语义兼容(STAT_*) */
}

/*@AI 擦 bank2 扇区8 + QUADWORD 写标志(首半字=值, 其余 0xFF)。
 * 值未变时跳过——开机 RingNetCreate 每次调 Set_Iap_Flag(STAT_RUN), 免除每次开机磨 Flash(H5 耐擦~1万次)。 */
HAL_StatusTypeDef Iap_Flag_Write(uint16_t flag)
{
	uint8_t buf[16] __attribute__((aligned(16)));
	uint32_t i;

	for (i = 0; i < 16; i++) buf[i] = 0xFF;
	buf[0] = (uint8_t)(flag & 0xFF);
	buf[1] = (uint8_t)(flag >> 8);

	if (Iap_Flag_Read() == flag && ((volatile uint8_t *)IAP_FLAG_ADDR)[2] == 0xFF)
		return HAL_OK;/* 值已是目标且扇区未脏——免擦写 */

	HAL_FLASH_Unlock();
	/*@AI 2026-09-04 修复#6: 擦失败立即返回(原 (void) 吞掉→对未擦区编程必 PROGERR,
	 *错误还被外层当整体结果掩盖——旧元数据残留/状态错乱) */
	if (H5_FlashEraseSectors(FLASH_BANK_2, GetSector(IAP_FLAG_ADDR), 1) != HAL_OK)
	{
		HAL_FLASH_Lock();
		return HAL_ERROR;
	}
	{
		HAL_StatusTypeDef st = H5_FlashWriteQuad(IAP_FLAG_ADDR, buf);
		HAL_FLASH_Lock();
		return st;
	}
}

/*@AI 擦 bank2 扇区9 + 1 QUADWORD 写升级信息 */
HAL_StatusTypeDef Upgrade_Info_Write(const UpgradeInfo *info)
{
	uint8_t buf[16] __attribute__((aligned(16)));
	const uint8_t *p = (const uint8_t *)info;
	uint32_t i;
	for (i = 0; i < 16; i++) buf[i] = p[i];/* 结构恰 16B, 拷入对齐缓冲 */

	HAL_FLASH_Unlock();
	if (H5_FlashEraseSectors(FLASH_BANK_2, GetSector(UPGRADE_INFO_ADDR), 1) != HAL_OK)/*@AI 修复#6: 擦失败立即返回(同 Iap_Flag_Write)*/
	{
		HAL_FLASH_Lock();
		return HAL_ERROR;
	}
	{
		HAL_StatusTypeDef st = H5_FlashWriteQuad(UPGRADE_INFO_ADDR, buf);
		HAL_FLASH_Lock();
		return st;
	}
}

/*==================== CRC32(IEEE 802.3, 逐位, 与 boot 侧一致) ====================*/
static uint32_t Crc32Step(uint32_t crc, uint8_t b)
{
	uint8_t k;
	for (k = 0; k < 8; k++)
	{
		/*@AI 2026-09-03 CRC v2: 弃掩码技巧, if/else 消除编译器差异(与 boot 侧 v2 同步) */
		if ((crc ^ b) & 1)
			crc = (crc >> 1) ^ 0xEDB88320UL;
		else
			crc >>= 1;
		b >>= 1;
	}
	return crc;
}

uint32_t Crc32(const void *buf, uint32_t len)
{
	const uint8_t *p = (const uint8_t *)buf;
	uint32_t crc = 0xFFFFFFFFUL;
	uint32_t i;
	for (i = 0; i < len; i++)
		crc = Crc32Step(crc, p[i]);
	return ~crc;
}

/*==================== 镜像暂存区流式写状态机 ====================*/
/*@AI 状态机设计(适配 H5 QUADWORD 粒度 + 协议的字节流):
 * - 主站 PROCESS 帧按 32 位字对齐发数据(偏移 4 的倍数), 累计字节流按 16B 组装写出;
 * - 递进擦: 写入目标跨入未擦区时才擦下一扇区(单次 ISR 阻塞 ~25ms/8KB);
 * - 幂等: 主站重发已写区间 → 直接跳过(H5 Flash 不可二次编程, F4 原版重复写是隐患);
 * - 乱序: 偏移不连续拒收(F4 同不支持乱序);
 * - 超限: 超镜像暂存区容量(944K)拒收;
 * - CRC: 边写边逐字节累计真实字节(不含尾块补齐 0xFF), Flush 后即全镜像 CRC;
 *   real_len 同步累计真实字节数——info.length 用它(2026-09-04 修复#1: 取整长度与 CRC
 *   口径不一致曾致非 16 对齐镜像升级必败, S8 通过纯属当时镜像恰好对齐)。 */
static struct
{
	uint32_t fill;         /* 当前 16B 组已攒字节数(0..15) */
	uint32_t expected_off; /* 下一帧期望的镜像偏移(连续性校验) */
	uint32_t flushed_end;  /* 已完整写出到 Flash 的字节尾(16 的倍数) */
	uint32_t next_erase;   /* 暂存区下一待擦扇区的绝对地址(擦除水位) */
	uint32_t crc;          /* 逐字节累计的 CRC 中间值(初值 0xFFFFFFFF) */
	uint32_t real_len;     /* 真实收到的镜像字节数(不含 Flush 尾块补齐, = info.length 口径) */
	uint8_t  buf[16] __attribute__((aligned(16)));/* 16B 组装缓冲(QUADWORD 写源, 须对齐) */
} st_staging;

void Staging_Reset(void)
{
	st_staging.fill = 0;
	st_staging.expected_off = 0;
	st_staging.flushed_end = 0;
	st_staging.next_erase = STAGING_BANK_BASE;/* 首扇区(bank2 10)未擦——首次写入时擦 */
	st_staging.crc = 0xFFFFFFFFUL;
	st_staging.real_len = 0;
}

uint32_t Staging_Write(uint32_t img_off, const uint8_t *src, uint32_t n)
{
	uint32_t crc_snapshot = st_staging.crc;/*@AI 2026-09-04 修复#5: 帧入口 CRC 快照——
	 *帧内中途失败(擦/编程)时回滚, 使重发帧的字节不被二次累计(buf 半块同理丢弃) */
	uint32_t reallen_snapshot = st_staging.real_len;/*@AI 2026-09-05 16系列评审回迁修复: real_len 同步快照回滚——
	 *帧内失败点的 fill 半块字节已 real_len++ 但未落盘即被清, 续传重发若不回滚会重复计数,
	 * info.length 虚增 → boot 按 length 算 CRC 多算 → 终校验必败 */
	uint32_t fill_snapshot = st_staging.fill;/*@AI 2026-09-05 Codex 评审#2(高危): 帧入口 fill/buf 快照——
	 *失败路径原直接 fill=0, 会把帧入口时 buf 里上一帧遗留的半块字节(已喂过 crc/计入 real_len
	 *但未落盘)一并丢弃: 主站重发本帧后 Flash 实际镜像比 crc/length 口径永久少这截字节,
	 *终校验必败。恢复入口快照后, 重发帧从相同组边界重新凑 16B, 半块字节可重建 */
	uint8_t  buf_snapshot[16];
	{
		uint32_t k;
		for (k = 0; k < fill_snapshot; k++)
			buf_snapshot[k] = st_staging.buf[k];/*只拷有效部分(fill_snapshot 恒 <16) */
	}

	/* 幂等: 整帧落在已写区间内 → 重发帧, 跳过(不可二次编程)
	 * @AI 2026-09-03 评审#5: 返回 1(区别于新写成功的 0)——调用方据此不递增 Rec_Flash_Block_Cnt
	 * @AI 2026-09-05 16系列评审回迁修复: 幂等上限补上组装缓冲(fill)——原条件只看 flushed_end,
	 * 尾帧(长度非 16 的倍数, 数据尚在 fill 未写出)成功后重发: img_off+n > flushed_end 又
	 * != expected_off, 被误判乱序拒收, 主站重试永败、会话报废。 */
	if (img_off + n <= st_staging.flushed_end + st_staging.fill)
		return 1;/* 重发跳过(非错误, 但调用方不应计数) */

	/* 乱序拒收(仅允许恰好衔接或整段重发) */
	if (img_off != st_staging.expected_off)
		return 0x10004UL;/* UPGRADE_ERR_PROCESS_FRAME_START_CMD+1 区间外的自定义错误码: 乱序 */

	/* 超限拒收 */
	if (img_off + n > STAGING_SIZE)
		return 0x10005UL;/* 超镜像暂存区容量 */

	/*@AI 2026-09-04 修复#5(续传): 帧内部分失败后重发同帧——以 flushed_end 为界跳过已写前缀
	 *续写, 避免对已落盘 QUADWORD 二次编程(H5 对非擦除态编程必 PROGERR, 原实现重发=会话死)。
	 *flushed_end 恒为 16 倍数, 跳过量也 16 对齐, 续写起点仍按 QUADWORD 粒度对齐。
	 *@AI 2026-09-05 16系列评审回迁修复(CRC 缺段): 帧内失败路径已把 crc 回滚到帧入口快照,
	 *但 flushed_end 已推进——续传直接跳过 [img_off, flushed_end) 段会使终 CRC 永缺该段
	 *(该段字节只在第一次尝试时喂过 crc, 回滚即丢), "失败保留会话可重发补完成"无法兑现。
	 *该段在 Flash 中已写成功, 从暂存区回读逐字节补喂 CRC。 */
	if (img_off < st_staging.flushed_end)
	{
		uint32_t skip = st_staging.flushed_end - img_off;/* 已写前缀(含上帧失败的已写块) */
		uint32_t j;
		for (j = 0; j < skip; j++)
			st_staging.crc = Crc32Step(st_staging.crc,
					((const uint8_t *)STAGING_BANK_BASE)[img_off + j]);/*跳过段回读补喂 CRC*/
		/*@AI 2026-09-05 审查修复(real_len 缺口): 续传分支补了 crc 却漏补 real_len——
		 *失败回滚把本帧已写前几块的长度也回滚掉了(real_len=帧入口快照), 续传跳过该段时
		 *若不加回, info.length 偏小→boot 终校验必败(数值: 帧 4 块前 3 成功第 4 失败, 续传后
		 *real_len 少 48)。与 crc 回读补喂对称, 此处把跳过段的长度补回。 */
		st_staging.real_len += skip;
		src += skip;
		n -= skip;
		img_off += skip;
	}

	{
		uint32_t i;
		for (i = 0; i < n; i++)
		{
			st_staging.buf[st_staging.fill++] = src[i];
			st_staging.crc = Crc32Step(st_staging.crc, src[i]);/* 边写边累计(真实字节) */
			st_staging.real_len++;/*@AI 修复#1: 真实长度与 CRC 同口径累计 */

			if (st_staging.fill == 16)
			{
				uint32_t dst = STAGING_BANK_BASE + st_staging.flushed_end;

				/* 递进擦: 写入目标进入未擦区才擦该扇区(一次一片, ISR 阻塞最小化) */
				while (dst >= st_staging.next_erase)
				{
					if (H5_FlashEraseSectors(FLASH_BANK_2,
							(st_staging.next_erase - FLASH_BANK2_BASE) / H5_SECTOR_SIZE, 1) != HAL_OK)
					{
						st_staging.crc = crc_snapshot;/* 失败回滚: 丢弃本帧已累计的 CRC */
						st_staging.real_len = reallen_snapshot;/* @AI 2026-09-05 回迁修复: real_len 同步回滚(防续传重复计数) */
						st_staging.fill = fill_snapshot;/* @AI 2026-09-05 Codex 评审#2: 恢复入口半块(非清零, 防上一帧遗留字节永久丢失) */
						{
							uint32_t k;
							for (k = 0; k < fill_snapshot; k++)
								st_staging.buf[k] = buf_snapshot[k];
						}
						return 0x10006UL;/* 擦失败 */
					}
					st_staging.next_erase += H5_SECTOR_SIZE;
				}

				if (H5_FlashWriteQuad(dst, st_staging.buf) != HAL_OK)
				{
					st_staging.crc = crc_snapshot;
					st_staging.real_len = reallen_snapshot;/* @AI 2026-09-05 回迁修复: real_len 同步回滚 */
					st_staging.fill = fill_snapshot;/* @AI 2026-09-05 Codex 评审#2: 恢复入口半块(非清零, 防上一帧遗留字节永久丢失) */
					{
						uint32_t k;
						for (k = 0; k < fill_snapshot; k++)
							st_staging.buf[k] = buf_snapshot[k];
					}
					return 0x10007UL;/* 编程失败 */
				}

				st_staging.flushed_end += 16;
				st_staging.fill = 0;
			}
		}
	}

	st_staging.expected_off = img_off + n;
	return 0;
}

/*@AI 2026-09-04 修复#3: 语义重定义——返回 0=成功(含"无尾块"幂等重入), 非 0=错误码;
 *真实镜像长度经 Staging_RealLen() 获取(原返回 flushed_end 的设计使成功值与失败截断值同形,
 *调用方无法区分, 尾块写失败仍会带着截断长度写 INFO/FLAG)。 */
uint32_t Staging_Flush(void)
{
	/* 尾部不足 16B: 补 0xFF 写出末个 QUADWORD(与 boot 侧搬运的尾部补齐语义一致;
	 *补齐字节只落盘, 不入 CRC 也不入 real_len——boot 终校验按 real_len 口径) */
	if (st_staging.fill > 0)
	{
		uint32_t k;
		uint32_t dst = STAGING_BANK_BASE + st_staging.flushed_end;

		for (k = st_staging.fill; k < 16; k++)
			st_staging.buf[k] = 0xFF;

		while (dst >= st_staging.next_erase)
		{
			if (H5_FlashEraseSectors(FLASH_BANK_2,
					(st_staging.next_erase - FLASH_BANK2_BASE) / H5_SECTOR_SIZE, 1) != HAL_OK)
				return 0x10008UL;/* @AI 修复#6: 擦失败立即报错(原 (void) 吞掉→编程未擦区必 PROGERR */
			st_staging.next_erase += H5_SECTOR_SIZE;
		}

		if (H5_FlashWriteQuad(dst, st_staging.buf) != HAL_OK)
			return 0x10009UL;/* 尾块编程失败(显式错误, STOP 侧不写 INFO/FLAG) */

		st_staging.flushed_end += 16;
		st_staging.fill = 0;
	}
	return 0;
}

/*@AI 2026-09-04 修复#1 新增: 真实镜像长度(= CRC 同口径)——STOP 写 info.length 用它,
 *boot 终校验按它算 CRC; 区别于 flushed_end(含尾块 16B 取整, 仅作搬运/续传物理边界) */
uint32_t Staging_RealLen(void)
{
	return st_staging.real_len;
}

uint32_t Staging_Crc(void)
{
	return ~st_staging.crc;/* 最终 CRC = 中间值取反(标准 CRC32 收尾) */
}
