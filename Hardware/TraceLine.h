#ifndef __TraceLine_H
#define __TraceLine_H

#include "stm32f10x.h"                  // Device header
#include "PID.h"
// ====================== 参数配置 ======================

static char FrameBuf[128]; // 循迹模块接收缓冲区
static uint8_t Sensor;
extern PID_t TraceLinePID;
// 8 路传感器转成二进制
static uint8_t sensor_bits = 0;

void TraceLine_PID(uint8_t sensors);
float TraceLine_End(void);
void ParseFrame(char *frame);
void Serial_Receive_Task(void);
float TraceLine_GetOutput(void);
float TraceLine_GetKdput(void);

#endif
