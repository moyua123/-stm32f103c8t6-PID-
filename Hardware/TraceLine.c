#include "TraceLine.h"
#include "ADC_4051.h"
#include "PID.h"
#include "OLED.h"
#include <math.h>

/* ---------- 参数 ---------- */
#define GRAY_THRESHOLD 2000

static uint16_t gray_adc[8];
static uint8_t  sensor_bits;

static float Error;
static float last_error;

/* ---------- PID ---------- */
PID_t TraceLinePID =
{
    .Target = 0,
    .Kp = 1.3,
    .Ki = 0.1,
    .Kd = 0.35,
    .OutMax = 100,
    .OutMin = -100,
};

/* ---------- 灰度 → 二进制 ---------- */
static uint8_t Gray_To_Bits(uint16_t *adc)
{
    uint8_t bits = 0;
    for (int i = 0; i < 8; i++)
    {
        bits <<= 1;
        if (adc[i] > GRAY_THRESHOLD)
            bits |= 1;
    }
    return bits;
}

/* ---------- PID 核心 ---------- */
static void TraceLine_PID(uint8_t bits)
{
    float sum = 0, cnt = 0, err;

    if (!(bits & 0x80)) { sum -= 7; cnt++; }
    if (!(bits & 0x40)) { sum -= 5; cnt++; }
    if (!(bits & 0x20)) { sum -= 3; cnt++; }
    if (!(bits & 0x10)) { sum -= 1; cnt++; }
    if (!(bits & 0x08)) { sum += 1; cnt++; }
    if (!(bits & 0x04)) { sum += 3; cnt++; }
    if (!(bits & 0x02)) { sum += 5; cnt++; }
    if (!(bits & 0x01)) { sum += 7; cnt++; }

    if (cnt == 0)
        err = last_error;
    else
    {
        err = sum / cnt;
        last_error = err;
    }

    Error = err;
    TraceLinePID.Actual = err;
    PID_Update(&TraceLinePID);
}

/* ---------- 对外接口 ---------- */
float TraceLine_GetOutput(void)
{
    return TraceLinePID.Out1;
}
float TraceLine_GetKdput(void)
{
    return TraceLinePID.Kd;
}

void TraceLine_Task(void)
{
    static uint8_t init = 0;
    if (!init)
    {
        PID_Init(&TraceLinePID);
        HC4051_ADC_Init();
        init = 1;
    }

    HC4051_ReadAll(gray_adc);
    sensor_bits = Gray_To_Bits(gray_adc);
    TraceLine_PID(sensor_bits);


    OLED_Printf(0,16, OLED_8X16, "Err:%5.2f", Error);
//    OLED_Printf(0,32, OLED_8X16, "Kp:%4.2f", TraceLinePID.Kp);
//    OLED_Printf(0,48, OLED_8X16, "Ki:%4.2f Kd:%4.2f",TraceLinePID.Ki, TraceLinePID.Kd);
	    OLED_Printf(0, 48, OLED_8X16, "S:%02X", sensor_bits);
                
    OLED_Update();
}
