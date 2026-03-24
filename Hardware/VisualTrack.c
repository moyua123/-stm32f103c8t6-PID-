#include "VisualTrack.h"
#include "Serial.h"
#include "PID.h"
#include "OLED.h"
#include <stdlib.h>
#include <math.h>


PID_t DXPID={
	.Target=0,
	
	.Kp=1,
	.Ki=0,
	.Kd=5,
	
	.OutMax=2,
	.OutMin=-2,
	.ErrorIntMax=100,
	.ErrorIntMin=-100,
};
PID_t DHPID={
	.Target=0,
	
	.Kp=2,
	.Ki=0,
	.Kd=0,
	
	.OutMax=2,
	.OutMin=-2,
	.ErrorIntMax=100,
	.ErrorIntMin=-100,
};
static float dx_lpf = 0;
static float dh_lpf = 0;


#define Raw_LPF_ALPHA 0.1f  // 0.05~0.2 之间试


#define DX_DEADZONE 100
static float turn_cmd = 0.0f;
static float speed_cmd=0.0f;
/* ===== 初始化 ===== */
void VisionTrack_Init(void)
{
    turn_cmd = 0.0f;
	speed_cmd=0.0f;
}
float Vision_DXPID(int16_t dx)
{
    float dx_use;

    /* ---------- 死区处理 ---------- */
    if (abs(dx) <= DX_DEADZONE)
    {
        dx_use = 0;
    }
    else
    {
        // 死区外“平移”，防止突跳
        if (dx > 0)
            dx_use = dx - DX_DEADZONE;
        else
            dx_use = dx + DX_DEADZONE;
    }

    /* ---------- PID 输入 ---------- */
    DXPID.Actual=dx_use;
    PID_Update(&DXPID);
	return DXPID.Out;
}
float Vision_DHPID(int16_t dh)
{
//    float dx_use;

//    /* ---------- 死区处理 ---------- */
//    if (abs(dx) <= DX_DEADZONE)
//    {
//        dx_use = 0;
//    }
//    else
//    {
//        // 死区外“平移”，防止突跳
//        if (dx > 0)
//            dx_use = dx - DX_DEADZONE;
//        else
//            dx_use = dx + DX_DEADZONE;
//    }

    /* ---------- PID 输入 ---------- */
    DHPID.Actual=dh;
    PID_Update(&DHPID);
	return DHPID.Out;
}
uint8_t Target_Judge(uint8_t ID)
{
	static uint8_t stable_cnt = 0;
	static uint8_t last_cls = 0;
	if (ID == last_cls && ID==1 ) 
	{
		if (stable_cnt < 10) stable_cnt++; 
	} 
	else
	{
		stable_cnt = 0; 
	} 
	last_cls = ID; 
// 连续 3 帧以上才认为目标有效 
	if (stable_cnt >= 3)
	{
		return 1; 
	} 
	else
	{ 
		return 0; 
	}
}

float Smooth_dx(float raw)
{
    dx_lpf += Raw_LPF_ALPHA * (raw - dx_lpf);
    return dx_lpf;
}

float Smooth_dh(float raw)
{
    dh_lpf += Raw_LPF_ALPHA * (raw - dh_lpf);
    return dh_lpf;
}


/* ===== 任务函数 ===== */
void VisionTrack_Task(void)
{
	uint8_t cls_id;
	int16_t dx;
	int16_t dh;
	OLED_Printf(0,16,OLED_6X8,"RxPacket");
	
	if (Serial_GetRxFlag() == 1)	//如果接收到数据包
	{
		
		cls_id= Serial_RxPacket[0];
		
		dx= (int16_t)(Serial_RxPacket[2] << 8 | Serial_RxPacket[1]);
		
		dh= (int16_t)(Serial_RxPacket[4] << 8 | Serial_RxPacket[3]);
		OLED_ShowHexNum(48,24,cls_id,2,OLED_6X8);
		OLED_ShowSignedNum(48,32,dx,4,OLED_6X8);
		OLED_ShowSignedNum(48,40,dh,4,OLED_6X8);
		// dx / dh → PID
		if(Target_Judge(cls_id))
		{
			turn_cmd=Vision_DXPID(Smooth_dx(dx));
			speed_cmd=-Vision_DHPID(Smooth_dh(dh));
		}
		else
		{
			turn_cmd=0;
			speed_cmd=0;
			PID_Init(&DXPID);
			PID_Init(&DHPID);
		}
	}
//	OLED_Printf(0,24,OLED_6X8,"Kp:%05.2f",DXPID.Kp);
//	OLED_Printf(0,32,OLED_6X8,"Ki:%05.2f",DXPID.Ki);
//	OLED_Printf(0,40,OLED_6X8,"Kd:%05.2f",DXPID.Kd);
//	OLED_Printf(0,48,OLED_6X8,"Out:%05.2f",DXPID.Out);
//	OLED_Printf(0,56,OLED_6X8,"INT:%05.2f",DXPID.ErrorInt);
	OLED_Printf(0,24,OLED_6X8,"Kp:%05.2f",DHPID.Kp);
	OLED_Printf(0,32,OLED_6X8,"Ki:%05.2f",DHPID.Ki);
	OLED_Printf(0,40,OLED_6X8,"Kd:%05.2f",DHPID.Kd);
	OLED_Printf(0,48,OLED_6X8,"Out:%05.2f",DHPID.Out);
	OLED_Printf(0,56,OLED_6X8,"INT:%05.2f",DHPID.ErrorInt);
	OLED_ShowString(0, 0, "视觉跟踪", OLED_8X16);
	OLED_Update();
}

/* ===== 对外输出 ===== */
float VisionTrack_GetTurnCmd(void)
{
    return turn_cmd;
}
float VisionTrack_GetSpeedCmd(void)
{
    return speed_cmd;
}
