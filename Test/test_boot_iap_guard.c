#include <assert.h>
#include <stdio.h>
#include <stdint.h>

#include "boot_iap_guard.h"

int main(void)
{
	uint8_t abyH5[8] =
		{0x57,0x46,0x53,0x4B,0x84,0x04,0x00,0x00};
	uint8_t abyF4[8] =
		{0x57,0x46,0x53,0x4B,0x41,0x04,0x00,0x00};

	Boot_IapGuard_Init();
	assert(Boot_IapGuard_SearchImage(abyH5, sizeof(abyH5)) == 1u);
	assert(Boot_IapGuard_SearchImage(abyF4, sizeof(abyF4)) == 0u);
	assert(Boot_IapGuard_SearchImage(abyH5, sizeof(abyH5) - 1u) == 0u);

	(void)printf("BOOT_IAP_GUARD_TEST_OK\n");
	return 0;
}
