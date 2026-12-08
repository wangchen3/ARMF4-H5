/*
 * H5 升级布局静态断言：防止后续改动误碰 Boot/APP/FLAG/INFO/暂存区边界。
 */

#include <stdint.h>

/* 布局必须与 UPdate_H5/flash.h 和 Boot 消费的地址完全一致。 */
_Static_assert((0x08112000UL - 0x08110000UL) == 0x2000UL,
		"H5 FLAG 与 INFO 必须各占一个 8K 扇区");
_Static_assert((0x08114000UL - 0x08112000UL) == 0x2000UL,
		"H5 INFO 与暂存区之间必须保留一个扇区边界");
_Static_assert((0x08200000UL - 0x08114000UL) == 0xEC000UL,
		"H5 暂存区容量必须为 944K");
_Static_assert((0x08110000UL - 0x08020000UL) == 0xF0000UL,
		"H5 APP 槽必须为 960K");
_Static_assert((0x08020000UL - 0x08000000UL) == 0x20000UL,
		"H5 Boot 槽必须为 128K");

int main(void)
{
	return 0;
}
