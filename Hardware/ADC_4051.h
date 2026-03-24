#ifndef __ADC_4051_H
#define __ADC_4051_H

#include "stm32f10x.h"

/* 初始化 4051 + ADC */
void HC4051_ADC_Init(void);

/* 读取指定通道（0~7）的 ADC 值 */
uint16_t HC4051_ReadChannel(uint8_t ch);

/* 读取 8 路 ADC 原始值 */
void HC4051_ReadAll(uint16_t *buf);

#endif
