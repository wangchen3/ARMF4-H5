/*
 * flash.h
 *
 * @AI 2026-09-02 H5 在线升级实装版——按 H5 扇区语义全新改写(原 F4 布局表全部删除)。
 * Flash 布局(2MB 双 bank, 详见 .claude/plans/delegated-gathering-beaver.md):
 *   boot   : 0x08000000 ~ 0x0801FFFF (128K, bank1 扇区 0~15, 独立工程 Slave_CMM_KSCR_X01_ARM_H5_Boot)
 *   APP    : 0x08020000 ~ 0x0810FFFF (960K, bank1 16~127 + bank2 0~7, 跨 bank)
 *   FLAG   : 0x08110000 (bank2 扇区 8, IAP 升级标志)
 *   INFO   : 0x08112000 (bank2 扇区 9, 升级信息 magic+len+crc32)
 *   镜像   : 0x08114000 ~ 0x081FFFFF (944K, bank2 扇区 10~127, 暂存区=可升级上限)
 * H5 关键语义(与 F4 差异):
 *   每扇区 8KB; 擦除 Sector=bank 内纯索引且 Banks 独占; 编程仅 QUADWORD(16B/次, 16B 对齐, 第 3 参=源数据地址)。
 */

#ifndef FLASH_H_
#define FLASH_H_

#include "sys.h"
#include "stm32h5xx.h"
#include "stm32h5xx_hal_flash.h"
#include "stm32h5xx_hal_flash_ex.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================== Flash 布局常量(H5 定稿) ====================*/
#define STM32_FLASH_BASE        0x08000000UL /* Flash 总基址(bank1) */
#define FLASH_BANK2_BASE        0x08100000UL /* bank2 基址(CMSIS 无宏, =FLASH_BASE+1MB) */
#define H5_SECTOR_SIZE          0x2000UL     /* H5 每扇区 8KB */

#define USER_CODE_ADDRESS_0     0x08020000UL /* APP 起址(boot 跳转目标, 与 ld/system 的 VECT_TAB_OFFSET 联动) */
#define APP_SLOT_SIZE           0xF0000UL    /* APP 链接槽 960K(0x08020000~0x0810FFFF, 跨 bank, 与 ld 一致) */
#define APP_MAX_SIZE            0xEC000UL    /* 可升级镜像上限 944K(=镜像暂存区容量, PROCESS 拒收线/boot 校验线) */

#define STAGING_BANK_BASE       0x08114000UL /* 镜像暂存区起址(bank2 扇区 10) */
#define STAGING_SIZE            0xEC000UL    /* 暂存区容量 944K */

#define IAP_FLAG_ADDR           0x08110000UL /* IAP 升级标志(bank2 扇区 8, 读=首半字 F4 语义兼容, 写=16B QUADWORD) */
#define UPGRADE_INFO_ADDR       0x08112000UL /* 升级信息(bank2 扇区 9, 1 个 QUADWORD) */

#define INFO_MAGIC              0x48494D47UL /* 'HIMG': 升级信息有效标记(boot 与 APP 单一定义源) */

/*@AI 升级信息结构(恰 16 字节=1 QUADWORD; STOP 时 APP 写入, boot 搬运时消费)*/
typedef struct
{
	uint32_t magic;   /* INFO_MAGIC */
	uint32_t length;  /* 镜像总字节数(0 < length <= APP_MAX_SIZE) */
	uint32_t crc32;   /* 镜像 CRC32(IEEE 802.3, 多项式 0xEDB88320, 逐位实现) */
	uint32_t rsv;     /* 保留(0xFFFFFFFF) */
} UpgradeInfo;

/*==================== 错误码 ====================*/
#define FLASH_NO_ERR   0
#define FLASH_ADDR_ERR 1
#define FLASH_WT_ERR   2

/*==================== 基础读写(保留原接口) ====================*/
uint32_t GetSector(uint32_t Address);/*@AI H5 语义重写: 返回 bank 内纯索引(自动判 bank1/2; bank 判定用地址>=FLASH_BANK2_BASE, 配合 GetSectorBank 使用)*/
uint32_t GetSectorBank(uint32_t Address);/*@AI 新增: 返回地址所在 bank(FLASH_BANK_1/2, 擦除时独占传入)*/
uint16_t Flash_Read_Buf(uint32_t ReadAddr,uint32_t *pBuffer,uint32_t NumToRead);
uint32_t Flash_Read_Word(uint32_t faddr);

/*==================== H5 擦写原语 ====================*/
HAL_StatusTypeDef H5_FlashEraseSectors(uint32_t Banks, uint32_t firstSector, uint32_t nbSectors);/*@AI 擦指定 bank 的连续扇区(纯索引)*/
HAL_StatusTypeDef H5_FlashWriteQuad(uint32_t dst, const void *src16);/*@AI 16B QUADWORD 写(dst 须 16B 对齐, src 16B 可读缓冲)*/

/*==================== IAP 标志/升级信息 ====================*/
uint16_t Iap_Flag_Read(void);/*@AI 读标志(首半字, F4 语义兼容)*/
HAL_StatusTypeDef Iap_Flag_Write(uint16_t flag);/*@AI 擦 bank2 扇区8 + QUADWORD 写(值未变时跳过, 免磨 Flash)*/
HAL_StatusTypeDef Upgrade_Info_Write(const UpgradeInfo *info);/*@AI 擦 bank2 扇区9 + 1 QUADWORD 写*/

/*==================== 镜像暂存区流式写状态机 ====================*/
void     Staging_Reset(void);       /* UPGRADE_START 时调用: 清状态(偏移基点/擦除水位/CRC 初值/真实长度) */
uint32_t Staging_Write(uint32_t img_off, const uint8_t *src, uint32_t n);/*@AI 追加写入(攒 16B→递进擦 bank2→QUADWORD 写+CRC 逐真实字节累计, **不回读 Flash**——写侧完整性靠返回值, 搬运侧由 boot 逐 QUADWORD 回读保证); 返回 0=新写成功, 1=重发幂等跳过, 其他=错误码(帧内失败可安全重发续传) */
uint32_t Staging_Flush(void);       /* STOP 时调用: 尾字节补 0xFF 写出末个 QUADWORD; @AI 2026-09-04 修复#3 语义: 返回 0=成功(幂等可重入), 非 0=错误码 */
uint32_t Staging_RealLen(void);     /* @AI 2026-09-04 修复#1 新增: 真实镜像长度(与 CRC 同口径, 不含尾块补齐)——info.length 用它 */
uint32_t Staging_Crc(void);         /* 返回累计 CRC32(Flush 后为全镜像 CRC, 真实字节口径) */

/*==================== CRC32 ====================*/
uint32_t Crc32(const void *buf, uint32_t len);/*@AI IEEE 802.3 逐位实现(与 boot 侧一致)*/

#ifdef __cplusplus
}
#endif

#endif /* FLASH_H_ */
