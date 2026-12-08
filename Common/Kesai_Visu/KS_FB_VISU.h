/*
 * KS_FB_VISU.h
 *
 *  Created on: Jun 5, 2025
 *      Author: 24556
 */

#ifndef KS_FB_VISU_H_
#define KS_FB_VISU_H_

#include "stdint.h"
#include "base.h"
#include "main.h"


uint16_t GetBit(uint16_t wData,uint8_t bitnum);
uint16_t SetBit(uint8_t byBit,uint16_t wData,uint8_t bitnum);
uint32_t GetBit_DWORD(uint32_t dwData,uint8_t bitnum);
uint32_t SetBit_DWORD(uint8_t byBit,uint32_t dwData,uint8_t bitnum);

#endif /* KS_FB_VISU_H_ */
