/*
 * bsp_iap_guard.c
 *
 * 火眼系统 F4/H5 共享固件身份标记和搜索实现。
 */

#include "bsp_iap_guard.h"
#include "bsp_compat.h"

static volatile uint8_t g_xIapChipIdError = 0u;

void IapGuard_SetChipIdError(uint8_t i_xError)
{
	g_xIapChipIdError = (i_xError != 0u) ? 1u : 0u;
}

uint8_t IapGuard_GetChipIdError(void)
{
	return g_xIapChipIdError;
}

#if IAP_GUARD_ENABLE
/*@AI liu.yt.AI/2026.10.10/volatile防常量折叠；Init真实引用防链接裁剪 */
static const volatile IapGuard_Id_t g_stIapGuardId
__attribute__((used, section(".rodata.g_stIapGuardId"))) =
{
#if BSP_CPU_F4
	.dwMagic = IAP_GUARD_MAGIC,
	.dwChipId = IAP_GUARD_CHIP_F412
#elif BSP_CPU_H5
	.dwMagic = IAP_GUARD_MAGIC,
	.dwChipId = IAP_GUARD_CHIP_H562
#else
#error "IAP Guard: 未识别芯片目标。"
#endif
};

void IapGuard_Init(void)
{
	(void)g_stIapGuardId.dwMagic;/* volatile读，确保身份数据参与链接 */
}

static uint8_t IapGuard_MatchMagic(const uint8_t *i_pbyData)
{
	uint8_t byShift;

	for(byShift = 0u; byShift < 4u; byShift++)
	{
		if(i_pbyData[byShift] !=
				(uint8_t)(g_stIapGuardId.dwMagic >> (byShift * 8u)))
		{
			return 0u;
		}
	}

	return 1u;
}

static uint8_t IapGuard_MatchChip(const uint8_t *i_pbyData)
{
	uint8_t byShift;

	for(byShift = 0u; byShift < 4u; byShift++)
	{
		if(i_pbyData[byShift + 4u] !=
				(uint8_t)(g_stIapGuardId.dwChipId >> (byShift * 8u)))
		{
			return 0u;
		}
	}

	return 1u;
}

uint8_t IapGuard_HasForeignChip(const void *i_pvData, uint32_t i_dwLen)
{
	const uint8_t *i_pbyData = (const uint8_t *)i_pvData;
	uint32_t dwPos;

	if((i_pbyData == 0) || (i_dwLen < sizeof(IapGuard_Id_t)))
	{
		return 0u;
	}

	for(dwPos = 0u; dwPos <= (i_dwLen - sizeof(IapGuard_Id_t)); dwPos++)
	{
		if((IapGuard_MatchMagic(&i_pbyData[dwPos]) != 0u) &&
		   (IapGuard_MatchChip(&i_pbyData[dwPos]) == 0u))
		{
			return 1u;
		}
	}

	return 0u;
}

uint8_t IapGuard_SearchImage(const void *i_pvImage, uint32_t i_dwLen)
{
	const uint8_t *i_pbyImage = (const uint8_t *)i_pvImage;
	uint32_t dwPos;

	if((i_pbyImage == 0) || (i_dwLen < sizeof(IapGuard_Id_t)))
	{
		return 0u;
	}

	for(dwPos = 0u; dwPos <= (i_dwLen - sizeof(IapGuard_Id_t)); dwPos++)
	{
		if((IapGuard_MatchMagic(&i_pbyImage[dwPos]) != 0u) &&
		   (IapGuard_MatchChip(&i_pbyImage[dwPos]) != 0u))
		{
			return 1u;
		}
	}

	return 0u;
}
#endif
