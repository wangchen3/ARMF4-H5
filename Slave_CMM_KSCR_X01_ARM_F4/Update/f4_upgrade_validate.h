#ifndef F4_UPGRADE_VALIDATE_H_
#define F4_UPGRADE_VALIDATE_H_

#include <stdint.h>

/* F4 PROCESS 帧的数据区从第 10 字节开始；暂存扇区为 0x08040000~0x0805FFFF。 */
#define F4_UPGRADE_STEP_DATA       10u
#define F4_UPGRADE_STORE_MAX_LEN   0x20000u

/*
 * 返回 0 表示帧内声明长度和目标偏移都合法。
 * 先比较“声明长度 <= 帧内实际长度”，再用减法检查暂存区上界，避免 offset+len 溢出。
 */
static inline uint8_t F4_Upgrade_ValidateProcess(uint32_t i_dwOffset,
		uint32_t i_dwDataLen, uint16_t i_wFrameLen)
{
	uint32_t dwActualDataLen;

	if(i_dwDataLen == 0u)
	{
		return 1u;
	}

	if(i_wFrameLen <= (uint16_t)(F4_UPGRADE_STEP_DATA + 2u))
	{
		return 1u;
	}

	dwActualDataLen = (uint32_t)i_wFrameLen - F4_UPGRADE_STEP_DATA - 2u;
	if(i_dwDataLen > dwActualDataLen)
	{
		return 1u;
	}

	if((i_dwOffset > F4_UPGRADE_STORE_MAX_LEN) ||
	   (i_dwDataLen > F4_UPGRADE_STORE_MAX_LEN - i_dwOffset))
	{
		return 1u;
	}

	return 0u;
}

#endif
