/*
 * bsp_iap_guard.h
 *
 * 火眼系统 F4/H5 固件身份标记与在线升级防错接口。
 */

#ifndef BSP_IAP_GUARD_H_
#define BSP_IAP_GUARD_H_

#include <stdint.h>

/* 身份校验总开关：1=启用，0=关闭；也可由编译参数覆盖。 */
#ifndef IAP_GUARD_ENABLE
#define IAP_GUARD_ENABLE 1
#endif

#define IAP_GUARD_MAGIC        0x4B534657UL /* "KSFW" */
#define IAP_GUARD_CHIP_F412    0x00000441UL
#define IAP_GUARD_CHIP_H562    0x00000484UL
#define IAP_GUARD_ERR_CHIP_ID  0x20u

/*@AI liu.yt.AI/2026.10.10/8字节固件身份标记：魔数+目标芯片ID */
typedef struct
{
	uint32_t dwMagic;
	uint32_t dwChipId;
} IapGuard_Id_t;

/*@AI liu.yt.AI/2026.10.16.101500/供升级模块维护、显示层查询的芯片不匹配错误标志 */
void IapGuard_SetChipIdError(uint8_t i_xError);
uint8_t IapGuard_GetChipIdError(void);

#if IAP_GUARD_ENABLE
/* 通信初始化时真实读取一次标记，防止链接器裁剪。 */
void IapGuard_Init(void);

/* 当前块是否存在“魔数匹配但目标芯片非本机”的标记；1=存在。 */
uint8_t IapGuard_HasForeignChip(const void *i_pvData, uint32_t i_dwLen);

/* 镜像内是否存在本机完整身份标记；1=存在。 */
uint8_t IapGuard_SearchImage(const void *i_pvImage, uint32_t i_dwLen);
#endif

/* 通信层只把身份错误映射为负值，不改变其它旧升级错误语义。 */
static inline uint8_t IapGuard_IsChipIdError(uint8_t i_byResult)
{
#if IAP_GUARD_ENABLE
	return (i_byResult == IAP_GUARD_ERR_CHIP_ID) ? 1u : 0u;
#else
	(void)i_byResult;
	return 0u;
#endif
}

/* 身份扫描长度取声明长度与实际帧内数据长度的较小值，防止越界读取。 */
static inline uint32_t IapGuard_GetFrameScanLen(uint32_t i_dwDeclaredLen,
		uint32_t i_dwActualLen)
{
	return (i_dwDeclaredLen < i_dwActualLen) ? i_dwDeclaredLen : i_dwActualLen;
}

#endif /* BSP_IAP_GUARD_H_ */
