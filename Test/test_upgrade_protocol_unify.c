#include <assert.h>
#include <stdint.h>

#include "upgrade_protocol.h"

/*@AI liu.yt.AI/2026.10.10/升级协议统一规则冒烟测试。 */
int main(void)
{
	/* RN_AWR不能把任何升级非0正数错误码当成通信成功。 */
	assert(UpgradeProtocol_IsError(0) == 0u);
	assert(UpgradeProtocol_IsError(1) != 0u);
	assert(UpgradeProtocol_IsError(9) != 0u);
	assert(UpgradeProtocol_IsError(14) != 0u);
	assert(UpgradeProtocol_IsError(0x20) != 0u);

	/* 每类命令在解析CRC和参数前必须有确定的最小帧长。 */
	assert(UpgradeProtocol_GetMinFrameLen(UPGRADE_PROTOCOL_CMD_START) == 12u);
	assert(UpgradeProtocol_GetMinFrameLen(UPGRADE_PROTOCOL_CMD_PROCESS) == 16u);
	/* 上位机STOP/VERSION控制帧：帧头+命令+长度+CRC，共8字节。 */
	assert(UpgradeProtocol_GetMinFrameLen(UPGRADE_PROTOCOL_CMD_STOP) == 8u);
	assert(UpgradeProtocol_GetMinFrameLen(UPGRADE_PROTOCOL_CMD_VERSION) == 8u);

	/* START参数全部合法才允许提交会话。 */
	assert(UpgradeProtocol_IsStartParamValid(1u, 1u, 0x20000u) != 0u);
	assert(UpgradeProtocol_IsStartParamValid(0u, 1u, 0x20000u) == 0u);
	assert(UpgradeProtocol_IsStartParamValid(1u, 0u, 0x20000u) == 0u);
	assert(UpgradeProtocol_IsStartParamValid(2u, 0x10001u, 0x20000u) == 0u);

	/* 新START前必须撤销历史升级请求，运行态不需要重复擦写FLAG。 */
	assert(UpgradeProtocol_ShouldClearOldFlag(0x0000u) == 0u);
	assert(UpgradeProtocol_ShouldClearOldFlag(0x5AA5u) != 0u);
	assert(UpgradeProtocol_ShouldClearOldFlag(0xF00Fu) != 0u);

	/* F4升级帧必须有F0F0帧头；VERSION保持H5既有例外。 */
	assert(UpgradeProtocol_IsUpgradeFrame(0xF0F0u, UPGRADE_PROTOCOL_CMD_START) != 0u);
	assert(UpgradeProtocol_IsUpgradeFrame(0x1234u, UPGRADE_PROTOCOL_CMD_START) == 0u);
	assert(UpgradeProtocol_IsUpgradeFrame(0x1234u, UPGRADE_PROTOCOL_CMD_VERSION) != 0u);

	return 0;
}
