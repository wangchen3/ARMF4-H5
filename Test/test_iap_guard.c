#include <assert.h>
#include <stdio.h>
#include "bsp_iap_guard.h"

int main(void)
{
	uint8_t abyLocal[8] =
		{0x57,0x46,0x53,0x4B,0x84,0x04,0x00,0x00};
	uint8_t abyForeign[8] =
		{0x57,0x46,0x53,0x4B,0x41,0x04,0x00,0x00};

	assert(IapGuard_IsChipIdError(0x20u) == 1u);
	assert(IapGuard_IsChipIdError(0x00u) == 0u);
	assert(IapGuard_IsChipIdError(0x01u) == 0u);

	assert(IapGuard_GetFrameScanLen(100u, 20u) == 20u);
	assert(IapGuard_GetFrameScanLen(20u, 100u) == 20u);
	assert(IapGuard_GetFrameScanLen(0u, 20u) == 0u);

	assert(IapGuard_GetChipIdError() == 0u);
	IapGuard_SetChipIdError(2u);
	assert(IapGuard_GetChipIdError() == 1u);
	IapGuard_SetChipIdError(0u);
	assert(IapGuard_GetChipIdError() == 0u);

	assert(IapGuard_SearchImage(abyForeign, sizeof(abyForeign)) == 0u);
	assert(IapGuard_HasForeignChip(abyForeign, sizeof(abyForeign)) == 1u);

	IapGuard_Init();
	assert(IapGuard_SearchImage(abyLocal, sizeof(abyLocal)) == 1u);
	assert(IapGuard_HasForeignChip(abyLocal, sizeof(abyLocal)) == 0u);

	(void)printf("IAP_GUARD_TEST_OK\n");
	return 0;
}
