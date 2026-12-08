#ifndef UPGRADE_PROTOCOL_H_
#define UPGRADE_PROTOCOL_H_

#include <stdint.h>

/*@AI liu.yt.AI/2026.10.10/升级协议统一入口校验规则，供F4/H5与RN_AWR共用。 */
#define UPGRADE_PROTOCOL_FRAME_HEAD       0xF0F0u
#define UPGRADE_PROTOCOL_CMD_START        0x0001u
#define UPGRADE_PROTOCOL_CMD_PROCESS      0x0004u
#define UPGRADE_PROTOCOL_CMD_STOP         0x0008u
#define UPGRADE_PROTOCOL_CMD_VERSION      0x0010u
#define UPGRADE_PROTOCOL_DISPATCH_MIN_LEN 4u
#define UPGRADE_PROTOCOL_START_MIN_LEN    12u
#define UPGRADE_PROTOCOL_PROCESS_MIN_LEN  16u
#define UPGRADE_PROTOCOL_CONTROL_MIN_LEN  8u

/* RN_AWR只认0为成功，所有升级非0返回都必须转为通信失败。 */
static inline uint8_t UpgradeProtocol_IsError(int16_t i_wResult)
{
	return (i_wResult != 0) ? 1u : 0u;
}

/* 返回命令解析前必须满足的最小帧长；未知命令仅需可安全读取命令字。 */
static inline uint16_t UpgradeProtocol_GetMinFrameLen(uint16_t i_wCmd)
{
	switch(i_wCmd)
	{
		case UPGRADE_PROTOCOL_CMD_START:
			return UPGRADE_PROTOCOL_START_MIN_LEN;
		case UPGRADE_PROTOCOL_CMD_PROCESS:
			return UPGRADE_PROTOCOL_PROCESS_MIN_LEN;
		case UPGRADE_PROTOCOL_CMD_STOP:
		case UPGRADE_PROTOCOL_CMD_VERSION:
			return UPGRADE_PROTOCOL_CONTROL_MIN_LEN;
		default:
			return UPGRADE_PROTOCOL_DISPATCH_MIN_LEN;
	}
}

/* START块数、块大小与总长度全部合法才允许提交会话。 */
static inline uint8_t UpgradeProtocol_IsStartParamValid(uint32_t i_dwBlockNum,
		uint32_t i_dwBlockSize, uint32_t i_dwMaxImageLen)
{
	if((i_dwBlockNum == 0u) || (i_dwBlockSize == 0u))
	{
		return 0u;
	}

	return (i_dwBlockNum * i_dwBlockSize <= i_dwMaxImageLen) ? 1u : 0u;
}

/* 判断新START前是否需要撤销历史升级请求，避免重复擦写FLAG扇区。 */
static inline uint8_t UpgradeProtocol_ShouldClearOldFlag(uint16_t i_wFlag)
{
	return (i_wFlag != 0u) ? 1u : 0u;
}

/* F4/H5共用帧头门控；VERSION维持既有例外，便于升级前查版本。 */
static inline uint8_t UpgradeProtocol_IsUpgradeFrame(uint16_t i_wFrameHead,
		uint16_t i_wCmd)
{
	return ((i_wFrameHead == UPGRADE_PROTOCOL_FRAME_HEAD) ||
			(i_wCmd == UPGRADE_PROTOCOL_CMD_VERSION)) ? 1u : 0u;
}

#endif /* UPGRADE_PROTOCOL_H_ */
