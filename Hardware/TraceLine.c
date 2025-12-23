#include "stm32f10x.h"                  // Device header
#include "Motor.h"
#include "OLED.h"
#include "Uart.h"
#include <string.h>
#include <stdio.h>
#include "PID.h"


static char FrameBuf[128]; // 循迹模块接收缓冲区
static uint8_t Sensor;
static float Sum,Cnt;
static float Error;
// 8 路传感器转成二进制
static uint8_t sensor_bits = 0;
 
static float last_error = 0;

PID_t TraceLinePID={
	.Target=0,
	
	.Kp=1.6,
	.Ki=0.04,
	.Kd=0.4,
	
	.OutMax=100,
	.OutMin=-100,
};




void TraceLine_PID(uint8_t sensorBits)
{
    
	float sum = 0, cnt = 0;
	float error;
    // 黑 = 0
    if (!(sensorBits & 0x80)) { sum -= 7; cnt++; }
    if (!(sensorBits & 0x40)) { sum -= 5; cnt++; }
    if (!(sensorBits & 0x20)) { sum -= 3; cnt++; }
    if (!(sensorBits & 0x10)) { sum -= 1; cnt++; }
    if (!(sensorBits & 0x08)) { sum += 1; cnt++; }
    if (!(sensorBits & 0x04)) { sum += 3; cnt++; }
    if (!(sensorBits & 0x02)) { sum += 5; cnt++; }
    if (!(sensorBits & 0x01)) { sum += 7; cnt++; }

	if (cnt == 0) 
	{
		error = last_error;   // 丢线，保持方向
	}
	else if (cnt > 0) 
	{
		error = sum / cnt;
		last_error = error;
	}
	else 
	{
		error = 0; // 理论上不会进，但防御式编程
	}

	Error=error;
	Sum=sum;
	Cnt=cnt;
    TraceLinePID.Target = 0;
    TraceLinePID.Actual = error;
    PID_Update(&TraceLinePID);
}

static PID_t TraceLinePID;  // 只在本模块可见

float TraceLine_GetOutput(void)
{
    return TraceLinePID.Out1;
}
float TraceLine_GetKdput(void)
{
    return TraceLinePID.Kd;
}
float TraceLine_End(void)
{
    static uint8_t black_cnt = 0;
    static uint8_t end_flag = 0;

    if (!end_flag) {
        if (Sensor == 0x00) {
            black_cnt++;
            if (black_cnt > 20) {
                end_flag = 1;   // 确认终点
            }
        } else {
            black_cnt = 0;
        }
    }

    if (end_flag)
        return 0;
    else
        return 5;
}


// === 串口数据解析 ===
void ParseFrame(char *frame) {
    if (frame[0] == '$' && frame[1] == 'D') 
	{
        int x[8];
        if (sscanf(frame, "$D,x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d#",
                   &x[0],&x[1],&x[2],&x[3],&x[4],&x[5],&x[6],&x[7]) == 8) 
		{

			for(int i=0;i<8;i++)
			{
				OLED_ShowNum(0+8*i,16,x[i],1,OLED_8X16);
				
			}
			OLED_Update();
            // 转成二进制
            sensor_bits = 0;
            for (int i = 0; i < 8; i++) 
			{
                sensor_bits <<= 1;
                if (x[i]) sensor_bits |= 1;
            }
			// 调用 PID
            TraceLine_PID(sensor_bits);
        }
    }
}
void Serial_Receive_Task(void)
{
	PID_Init(&TraceLinePID);

	USART1_SendString("$0,0,1#\r\n");
	if (USART1_GetFrame(FrameBuf)) 
	{
		ParseFrame(FrameBuf);
    }
	OLED_Printf(0,32,OLED_8X16,"Kp:%5.2f",TraceLinePID.Kp);
	OLED_Printf(0,48,OLED_8X16,"Ki:%5.2f,Kd:%5.2f",TraceLinePID.Ki,TraceLinePID.Kd);
	OLED_Update();
}
