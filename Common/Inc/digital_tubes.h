/*
 * digital_tubes.h
 *
 * 数码管显示的纯逻辑辅助接口。
 */

#ifndef DIGITAL_TUBES_H_
#define DIGITAL_TUBES_H_

#include <stdint.h>

/*@AI liu.yt.AI/2026.10.16.101500/到达500ms时切换错误闪烁相位；调用方切换后应清零计时器 */
static inline uint8_t KS_DigitalTubesNextErrorPhase(uint8_t i_byPhase,
        uint16_t i_uiTime_ms)
{
	if(i_uiTime_ms < 500u)
	{
		return i_byPhase;
	}

	return (uint8_t)(i_byPhase ^ 1u);
}

#endif /* DIGITAL_TUBES_H_ */
