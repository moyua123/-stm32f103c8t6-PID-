#ifndef __PA12TEST_H
#define __PA12TEST_H

#include "stm32f10x.h"

// 初始化 PA12 为推挽输出
void PA12_Test_Init(void);
// 循环翻转 PA12 电平（1秒高、1秒低）
void PA12_Toggle_Loop(void);

#endif