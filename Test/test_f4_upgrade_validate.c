#include <assert.h>
#include <stdint.h>

#include "f4_upgrade_validate.h"

int main(void)
{
	uint16_t wValidFrameLen = (uint16_t)(F4_UPGRADE_STEP_DATA + 4u + 2u);

	/* 正常帧：10 字节帧头 + 4 字节数据 + 2 字节校验。 */
	assert(F4_Upgrade_ValidateProcess(0u, 4u, wValidFrameLen) == 0u);

	/* 声明数据长度大于帧内实际数据长度时必须拒绝，防止读越界。 */
	assert(F4_Upgrade_ValidateProcess(0u, 8u, wValidFrameLen) != 0u);

	/* 帧太短时必须拒绝。 */
	assert(F4_Upgrade_ValidateProcess(0u, 1u, F4_UPGRADE_STEP_DATA) != 0u);

	/* 零长度 PROCESS 帧没有可写入数据，必须拒绝。 */
	assert(F4_Upgrade_ValidateProcess(0u, 0u, wValidFrameLen) != 0u);

	/* 暂存区最后 4 字节允许写入。 */
	assert(F4_Upgrade_ValidateProcess(
			F4_UPGRADE_STORE_MAX_LEN - 4u, 4u, wValidFrameLen) == 0u);

	/* 超出暂存区、以及 offset+len 的溢出边界都必须拒绝。 */
	assert(F4_Upgrade_ValidateProcess(
			F4_UPGRADE_STORE_MAX_LEN, 4u, wValidFrameLen) != 0u);
	assert(F4_Upgrade_ValidateProcess(
			F4_UPGRADE_STORE_MAX_LEN - 4u, 8u, wValidFrameLen) != 0u);

	return 0;
}
