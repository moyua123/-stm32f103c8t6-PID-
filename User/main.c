#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "NRF24L01.h"
#include "TraceLine.h"
#include <math.h>
#include "PID.h"
#include "VisualTrack.h"
#include <string.h>
#include <stdlib.h>


//#define SPEED_STEP  0.4f   // 每周期最大变化量

uint16_t KeyNum,RunFlag;
uint16_t Key;
uint16_t NRFKey;
uint8_t RunState;
int16_t LeftPWM,RightPWM;
int16_t AvePWM,DifPWM;
float AveSpeed,DifSpeed;
float LeftSpeed,RightSpeed;
int8_t NRLH,NRLV,NRRH,NRRV;
float AngleAcc;
float AngleGyro;
float Angle;

int16_t AX,AY,AZ,GX,GY,GZ;
uint16_t TimerErrorFLAG;
uint16_t TimerCount;
//uint16_t Count;
float SpeedTarget;        // 实际送入 SpeedPID 的目标


PID_t SpeedPID={
	.Target=0,
	
	.Kp=1.3,
	.Ki=0.2,
	.Kd=0,
	
	.OutMax=20,
	.OutMin=-20,
	.ErrorIntMax=200,
	.ErrorIntMin=-200,
	
};
PID_t TurnPID={
	.Target=0,
	
	.Kp=4.0,
	.Ki=3.5,
	.Kd=0,
	
	.OutMax=50,
	.OutMin=-50,
	.ErrorIntMax=20,
	.ErrorIntMin=-20,
};
PID_t AnglePID={
	.Target=0,
	
	.Kp=6,
	.Ki=0.2,
	.Kd=10,
	
	.OutMax=100,
	.OutMin=-100,
	.ErrorIntMax=400,
	.ErrorIntMin=-400,
	.OutOffset=3.5, 
};

//===========================
// 系统状态枚举
//===========================
typedef enum {
	STATE_MENU=0, // 默认菜单界面
	STATE_BALANCE, // 平衡模式
	STATE_BT_CONTROL, // 蓝牙遥控
	STATE_NRF_CONTROL, // 2.4G NRF 遥控
	STATE_LINE_TRACK, // 自动巡线
	STATE_VISION_TRACK // 图像跟踪
} SystemState;
SystemState SysState = STATE_MENU;
//---------------------------------
// 菜单项目
//---------------------------------
char *MenuList[] = {
	"平衡车模式",
	"蓝牙遥控模式",
	"2.4G 遥控模式",
	"自动巡线模式",
	"视觉跟踪模式"
};
#define MENU_COUNT 5
int MenuIndex = 0;
/*函数声明*/
void RunBalance(void);
void Balance_Control(void);
void BT_Control(void);
void NRF_Control(void);
void LineTrack_Control(void);
void VisionTrack_Control(void);
uint8_t Menu_GetKey(void);
void SpeedTarget_Update(float SpeedTargetCmd,float SPEED_STEP);
//---------------------------------
// OLED 菜单显示
//---------------------------------
void OLED_ShowMenu(void)
{
    OLED_Clear();

    // 第一行（黄区）固定显示 “菜单”
    OLED_ShowString(0, 0, "菜单", OLED_8X16);

    // 计算三行的菜单项索引
    int idx2 = (MenuIndex - 1 + MENU_COUNT) % MENU_COUNT;
    int idx3 = MenuIndex;
    int idx4 = (MenuIndex + 1) % MENU_COUNT;

    // 第二行（蓝区）显示上一个
    OLED_ShowString(0, 16, MenuList[idx2], OLED_8X16);

    // 第三行（蓝区）固定光标行，显示当前项
    OLED_ShowString(0, 32, ">", OLED_8X16);
    OLED_ShowString(16, 32, MenuList[idx3], OLED_8X16);

    // 第四行（蓝区）显示下一个
    OLED_ShowString(0, 48, MenuList[idx4], OLED_8X16);

    OLED_Update();
}
uint8_t Menu_GetKey(void)
{
    uint8_t key;

    /* 优先实体按键 */
    key = Key_GetNum();
    if (key)
    {
        return key;
    }

    /* 再检查 NRF 遥控 */
    key = NRFKey_GetNum();
    if (key)
    {
        return key;
    }

    return 0;
}

//---------------------------------
// 菜单按键处理
//---------------------------------
void Menu_KeyHandler(void)
{
    
    if(KeyNum == 0) return; // 无按键，不刷新

    switch(KeyNum)
    {
        case 1: // 上
            MenuIndex = (MenuIndex - 1 + MENU_COUNT) % MENU_COUNT;
            OLED_ShowMenu();
            break;

        case 2: // 下
            MenuIndex = (MenuIndex + 1) % MENU_COUNT;
            OLED_ShowMenu();
            break;

        case 3: // 确认
            // 进入对应模式，MenuIndex + 1 对应 SystemState
            SysState = (SystemState)(MenuIndex + 1);
            OLED_Clear(); // 清屏一次
            break;

        default:
            break;
    }
}


void SpeedTarget_Update(float SpeedTargetCmd,float SPEED_STEP)
{
    float diff = SpeedTargetCmd - SpeedTarget;

    if (diff > SPEED_STEP)
        diff = SPEED_STEP;
    else if (diff < -SPEED_STEP)
        diff = -SPEED_STEP;

    SpeedTarget += diff;
}

//---------------------------------
// 单个模式入口函数（你可以继续扩展）
//---------------------------------
void Mode_Balance(void) // ★ 在这里运行你的平衡车 PID 控制
{
	Balance_Control();
}


void Mode_BT(void) // ★ 蓝牙控制逻辑放这里
{
	BT_Control();
}


void Mode_NRF(void) // ★ NRF24L01 遥控逻辑放这里
{
	NRF_Control();
}


void Mode_LineTrack(void) // ★ 巡线算法放这里
{
	LineTrack_Control();
}


void Mode_Vision(void) // ★ 摄像头视觉跟踪放这里
{
	VisionTrack_Control();
}
//---------------------------------
// 主循环示例
//---------------------------------
int main(void)
{
    // 初始化
    OLED_Init();
	MPU6050_Init();
    Key_Init();
    Motor_Init();
    Encoder_Init();
	SystemInit();
	Serial_Init();
	BlueSerial_Init();
	NRF24L01_Init();
	VisionTrack_Init();
    Timer_Init();

    // 上电显示欢迎
    OLED_ShowString(0, 0, "欢迎使用平衡车", OLED_8X16);
    OLED_ShowString(0, 16, "请稍候", OLED_8X16);
    OLED_Update();
    Delay_ms(1000);

    // 上电默认进入菜单
    SysState = STATE_MENU;
    MenuIndex = 0;
    OLED_ShowMenu();

    while(1)
	{
		NRF_Receive_Task();
		KeyNum = Menu_GetKey();
		
		// 统一返回菜单处理
		if(SysState != STATE_MENU && KeyNum == 4)
		{
			SysState = STATE_MENU;
			MenuIndex = 0;   // 光标恢复到第一项
			OLED_ShowMenu();
			continue; // 返回菜单后跳过本轮循环
		}

		switch(SysState)
		{
			case STATE_MENU:
				Menu_KeyHandler();
				break;

			case STATE_BALANCE:
				Mode_Balance();
				break;

			case STATE_BT_CONTROL:
				Mode_BT();
				break;

			case STATE_NRF_CONTROL:
				Mode_NRF();
				break;

			case STATE_LINE_TRACK:
				Mode_LineTrack();
				break;

			case STATE_VISION_TRACK:
				Mode_Vision();
				break;

			default:
				break;
		}
	}

}

void RunBalance(void)
{

	if(RunFlag) 
	{
		OLED_Printf(104, 0, OLED_8X16, "Run");
		OLED_Update();
	}
	else 
	{
		OLED_Printf(104, 0, OLED_8X16, "OFF");
		OLED_Update();
	}
	if(KeyNum==1)
	{
		if(RunFlag==0)
		{
			PID_Init(&AnglePID);
			PID_Init(&SpeedPID);
			PID_Init(&TurnPID);
			RunFlag=1;
		}
		else
		{
			RunFlag=0;
		}
	}
}
void Balance_Control(void)
{
	RunBalance();
	OLED_Printf(0,0,OLED_6X8,"SA:%05.2f",SpeedPID.Actual);
	OLED_Printf(0,8,OLED_6X8,"ST:%05.2f",SpeedPID.Target);
	OLED_Printf(0,16,OLED_6X8,"TA:%05.2f",TurnPID.Actual);
	OLED_Printf(0,24,OLED_6X8,"TT:%05.2f",TurnPID.Target);
	OLED_Printf(0,32,OLED_6X8,"AA:%05.2f",Angle);
	OLED_Printf(0,40,OLED_6X8,"AT:%05.2f",AnglePID.Target);
//	OLED_Printf(0,48,OLED_6X8,"PA:%05.2f",PositionPID.Actual);
//	OLED_Printf(0,56,OLED_6X8,"PT:%05.2f",PositionPID.Target);
	OLED_Update();

}
void BT_Control(void)
{
	float INLV;
	RunBalance();
	if (BlueSerial_RxFlag == 1)
	{
		
		char *Tag = strtok(BlueSerial_RxPacket, ",");
		if (strcmp(Tag, "key") == 0)
		{
			char *Name = strtok(NULL, ",");
			char *Action = strtok(NULL, ",");
			
		}
		else if (strcmp(Tag, "slider") == 0)
		{
			char *Name = strtok(NULL, ",");
			char *Value = strtok(NULL, ",");
			if(strcmp(Name,"AngleKp")==0)
			{
				AnglePID.Kp=atof(Value);
			}
			else if(strcmp(Name,"AngleKi")==0)
			{
				AnglePID.Ki=atof(Value);
			}
			else if(strcmp(Name,"AngleKd")==0)
			{
				AnglePID.Kd=atof(Value);
			}
			else if(strcmp(Name,"Offset")==0)
			{
				AnglePID.OutOffset=atof(Value);
			}
			else if(strcmp(Name,"SpeedKp")==0)
			{
				SpeedPID.Kp=atof(Value);
			}
			else if(strcmp(Name,"SpeedKi")==0)
			{
				SpeedPID.Ki=atof(Value);
			}
			else if(strcmp(Name,"SpeedKd")==0)
			{
				SpeedPID.Kd=atof(Value);
			}
			else if(strcmp(Name,"TurnKp")==0)
			{
				TurnPID.Kp=atof(Value);
			}
			else if(strcmp(Name,"TurnKi")==0)
			{
				TurnPID.Ki=atof(Value);
			}
			else if(strcmp(Name,"TurnKd")==0)
			{
				TurnPID.Kd=atof(Value);
			}
			else if(strcmp(Name,"Kp")==0)
			{
				TraceLinePID.Kp=atof(Value);
			}
			else if(strcmp(Name,"Ki")==0)
			{
				TraceLinePID.Ki=atof(Value);
			}
			else if(strcmp(Name,"Kd")==0)
			{
				TraceLinePID.Kd=atof(Value);
			}
			
		}
		else if (strcmp(Tag, "joystick") == 0)
		{
			int8_t LH = atoi(strtok(NULL, ","));
			int8_t LV = atoi(strtok(NULL, ","));
			int8_t RH = atoi(strtok(NULL, ","));
			int8_t RV = atoi(strtok(NULL, ","));
			INLV=LV/12.5;
			SpeedTarget_Update(INLV,0.4f);
			SpeedPID.Target=SpeedTarget;
			TurnPID.Target=-RH/20.0;
		}
		
		BlueSerial_RxFlag = 0;
	}
//	BlueSerial_Printf("[plot,%f,%f]",AnglePID.Target,Angle);
	BlueSerial_Printf("[plot,%f,%f]",SpeedPID.Actual,SpeedPID.Target);
//	BlueSerial_Printf("[plot,%f,%f]",TurnPID.Actual,TurnPID.Target);
	OLED_Printf(0,16,OLED_6X8,"TA:%05.2f",TurnPID.Actual);
	OLED_Printf(0,24,OLED_6X8,"TT:%05.2f",TurnPID.Target);
	OLED_Printf(0,32,OLED_6X8,"AA:%05.2f",Angle);
	OLED_Printf(0,40,OLED_6X8,"AT:%05.2f",AnglePID.Target);
	OLED_Printf(56,56,OLED_6X8,"Offset:%02.0f",AnglePID.OutOffset);
	OLED_ShowString(0, 0, "蓝牙遥控", OLED_8X16);
	OLED_Update();
}
void NRF_Control(void)
{
	RunBalance();
	float INLV;
	INLV=NRLV/12.5;
	SpeedTarget_Update(INLV,0.4f);
	SpeedPID.Target=SpeedTarget;
	SpeedPID.Target=SpeedTarget;
	TurnPID.Target=-NRRH/20.0;
	OLED_ShowBinNum(0,16,NRF24L01_RxPacket[1],3,OLED_6X8);
	OLED_ShowBinNum(0,24,NRF24L01_RxPacket[2],3,OLED_6X8);
	OLED_ShowBinNum(0,32,NRF24L01_RxPacket[3],3,OLED_6X8);
	OLED_ShowBinNum(0,40,NRF24L01_RxPacket[4],3,OLED_6X8);
	OLED_Update();
	OLED_ShowString(0, 0, "2.4G遥控", OLED_8X16);
	OLED_Update();
	
}
void LineTrack_Control(void)
{
	if (BlueSerial_RxFlag == 1)
	{
		char *Tag = strtok(BlueSerial_RxPacket, ",");
		if (strcmp(Tag, "slider") == 0)
		{
			char *Name = strtok(NULL, ",");
			char *Value = strtok(NULL, ",");
			if(strcmp(Name,"AngleKp")==0)
			{
				AnglePID.Kp=atof(Value);
			}
			else if(strcmp(Name,"AngleKi")==0)
			{
				AnglePID.Ki=atof(Value);
			}
			else if(strcmp(Name,"AngleKd")==0)
			{
				AnglePID.Kd=atof(Value);
			}
			if(strcmp(Name,"SpeedKp")==0)
			{
				SpeedPID.Kp=atof(Value);
			}
			else if(strcmp(Name,"SpeedKi")==0)
			{
				SpeedPID.Ki=atof(Value);
			}
			else if(strcmp(Name,"SpeedKd")==0)
			{
				SpeedPID.Kd=atof(Value);
			}
			if(strcmp(Name,"TurnKp")==0)
			{
				TurnPID.Kp=atof(Value);
			}
			else if(strcmp(Name,"TurnKi")==0)
			{
				TurnPID.Ki=atof(Value);
			}
			else if(strcmp(Name,"TurnKd")==0)
			{
				TurnPID.Kd=atof(Value);
			}
			else if(strcmp(Name,"Kp")==0)
			{
				TraceLinePID.Kp=atof(Value);
			}
			else if(strcmp(Name,"Ki")==0)
			{
				TraceLinePID.Ki=atof(Value);
			}
			else if(strcmp(Name,"Kd")==0)
			{
				TraceLinePID.Kd=atof(Value);
			}
		}
		BlueSerial_RxFlag = 0;
	}
	TraceLine_Task();
	RunBalance();
	SpeedTarget_Update(4,0.05f);
	SpeedPID.Target=SpeedTarget;
	TurnPID.Target=TraceLine_GetOutput()-TraceLine_GetKdput()*DifSpeed;
	
	OLED_ShowString(0, 0, "巡线模式", OLED_8X16);
	OLED_Update();
}
void VisionTrack_Control(void)
{
	RunBalance();
	if (BlueSerial_RxFlag == 1)
	{
		char *Tag = strtok(BlueSerial_RxPacket, ",");
		if (strcmp(Tag, "slider") == 0)
		{
			char *Name = strtok(NULL, ",");
			char *Value = strtok(NULL, ",");
			if(strcmp(Name,"Kp")==0)
			{
				DXPID.Kp=atof(Value);
			}
			else if(strcmp(Name,"Ki")==0)
			{
				DXPID.Ki=atof(Value);
			}
			else if(strcmp(Name,"Kd")==0)
			{
				DXPID.Kd=atof(Value);
			}
			else if(strcmp(Name,"HKP")==0)
			{
				DHPID.Kp=atof(Value);
			}
			else if(strcmp(Name,"HKI")==0)
			{
				DHPID.Ki=atof(Value);
			}
			else if(strcmp(Name,"HKD")==0)
			{
				DHPID.Kd=atof(Value);
			}
			
		}
		BlueSerial_RxFlag = 0;
	}
	VisionTrack_Task();

	TurnPID.Target=VisionTrack_GetTurnCmd();
	SpeedPID.Target=VisionTrack_GetSpeedCmd();
}

void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count0,Count1,Count2;
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		
		Key_Tick();
		NRFKey_Tick();
		Count0++;
		if(Count0>=10)
		{
			Count0=0;
			MPU6050_GetData(&AX,&AY,&AZ,&GX,&GY,&GZ); 
			GY+=70;
			AngleAcc=-atan2(AX,AZ)/3.14159*180;
			AngleAcc+=7.5;
			AngleGyro=Angle+GY/32768.0*2000*0.01;
			float Alpha=0.01;
			Angle=Alpha*AngleAcc+(1-Alpha)*AngleGyro;
			if(Angle>50||Angle<-50)
			{
				RunFlag=0;
			}
			if(RunFlag)
			{
				AnglePID.Actual=Angle;
				PID_Update(&AnglePID);
				AvePWM=AnglePID.Out;
				
				LeftPWM=AvePWM+DifPWM/2;
				RightPWM=AvePWM-DifPWM/2;
				
				if(LeftPWM>100) {LeftPWM=100;}
				else if(LeftPWM<-100) {LeftPWM=-100;}
				if(RightPWM>100) {RightPWM=100;}
				else if(RightPWM<-100) {RightPWM=-100;}
				
				Motor_SetPWM(1,LeftPWM);
				Motor_SetPWM(2,RightPWM);
				
			}
			else
			{
				Motor_SetPWM(1,0);
				Motor_SetPWM(2,0);
			}
		}
		Count1++;
		if(Count1>=50)
		{
			Count1=0;
			/*电机PID控制*/
			LeftSpeed=Encoder_Get(1)/44.0/0.05/9.27666;
			RightSpeed=Encoder_Get(2)/44.0/0.05/9.27666;
			AveSpeed=(LeftSpeed+RightSpeed)/2.0;
			DifSpeed=LeftSpeed-RightSpeed;
			if(RunFlag)
			{
				SpeedPID.Actual=AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target=-SpeedPID.Out;
			}	
			/*转向环PID控制*/
			TurnPID.Actual=DifSpeed;
			PID_Update(&TurnPID);
			DifPWM=TurnPID.Out;

		}
		Count2++;
		if(Count2>=10)
		{
			Count2=0;
			if(NRF24L01_Receive()==1)
			{
				NRLH = NRF24L01_RxPacket[1];
				NRLV = NRF24L01_RxPacket[2];
				NRRH = NRF24L01_RxPacket[3];
				NRRV = NRF24L01_RxPacket[4];
			}
			
		}
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			TimerErrorFLAG=1;
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		}
		TimerCount=TIM_GetCounter(TIM1);
	}
}

/*互补滤波算法*/
//float AngleAcc;
//float AngleGyro;
//float Angle;

//int16_t AX,AY,AZ,GX,GY,GZ;
//uint16_t TimerErrorFLAG;
//uint16_t TimerCount;
//int main(void)
//{
//	OLED_Init();
//	MPU6050_Init();
//	BlueSerial_Init();
//	
//	Timer_Init();
//	
//	while(1)
//	{
//		MPU6050_GetData(&AX,&AY,&AZ,&GX,&GY,&GZ);
//		OLED_Printf(0,0,OLED_8X16,"%06d",AX);
//		OLED_Printf(0,16,OLED_8X16,"%06d",AY);
//		OLED_Printf(0,32,OLED_8X16,"%06d",AZ);
//		OLED_Printf(64,0,OLED_8X16,"%06d",GX);
//		OLED_Printf(64,16,OLED_8X16,"%06d",GY);
//		OLED_Printf(64,32,OLED_8X16,"%06d",GZ);
//		OLED_Printf(0,48,OLED_8X16,"FLAGP:%1d",TimerErrorFLAG);
//		OLED_Printf(64,48,OLED_8X16,"%05d",TimerCount);
//		OLED_Update();
//		BlueSerial_Printf("[plot,%f,%f,%f]",AngleAcc,AngleGyro,Angle);
//		
//	}
//	
//}

//void TIM1_UP_IRQHandler(void)
//{
//	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//	{
//		MPU6050_GetData(&AX,&AY,&AZ,&GX,&GY,&GZ); 
//		AngleAcc=-atan2(AX,AZ)/3.14159*180;
//		AngleGyro=Angle+GY/32768.0*2000*0.001;
//		float Alpha=0.001;
//		Angle=Alpha*AngleAcc+(1-Alpha)*AngleGyro;
//		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//		{
//			TimerErrorFLAG=1;
//			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//		}
//		TimerCount=TIM_GetCounter(TIM1);
//	}
//}

/*OLED测试*/
//int main(void)
//{
//	OLED_Init();
//	
//	OLED_ShowString(0, 0, "Hello,世界。", OLED_8X16);
//	OLED_ShowFloatNum(0, 16, 12.345, 2, 3, OLED_8X16);
//	OLED_Printf(0, 32, OLED_8X16, "Num=%d", 666);
//	
//	OLED_Update();
//	
//	while (1)
//	{
//		
//	}
//}


/*LED测试*/
//int main(void)
//{
//	LED_Init();
//	
//	while (1)
//	{
//		LED_ON();
//		Delay_ms(500);
//		LED_OFF();
//		Delay_ms(500);
//		LED_Turn();
//		Delay_ms(500);
//		LED_Turn();
//		Delay_ms(500);
//	}
//}
/*按键&定时器测试*/
//int main(void)
//{
//	OLED_Init();
//	Key_Init();
//	
//	Timer_Init();
//	
//	uint16_t KeyNum;
//	uint16_t Num=0;
//	
//	while (1)
//	{
//		KeyNum=Key_GetNum();
//		if(KeyNum==1)
//		{
//			Num++;
//		}
//		if(KeyNum==2)
//		{
//			Num--;
//		}
//		if(KeyNum==3)
//		{
//			Num+=10;
//		}
//		if(KeyNum==4)
//		{
//			Num-=10;
//		}
//		OLED_Printf(0,0,OLED_8X16,"Count:%05d",Count);
//		OLED_Printf(0,16,OLED_8X16,"Num:%04d",Num);
//		OLED_Update();
//	}
//}

//void TIM1_UP_IRQHandler(void)
//{
//	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//	{
//		Count++;
//		Key_Tick();
//		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//	}
//}
/*MPU6050测试*/
//int16_t AX,AY,AZ,GX,GY,GZ;
//uint16_t TimerErrorFLAG;
//uint16_t TimerCount;
//int main(void)
//{
//	OLED_Init();
//	MPU6050_Init();
//	
//	Timer_Init();
//	
//	while(1)
//	{
//		MPU6050_GetData(&AX,&AY,&AZ,&GX,&GY,&GZ);
//		OLED_Printf(0,0,OLED_8X16,"%06d",AX);
//		OLED_Printf(0,16,OLED_8X16,"%06d",AY);
//		OLED_Printf(0,32,OLED_8X16,"%06d",AZ);
//		OLED_Printf(64,0,OLED_8X16,"%06d",GX);
//		OLED_Printf(64,16,OLED_8X16,"%06d",GY);
//		OLED_Printf(64,32,OLED_8X16,"%06d",GZ);
//		OLED_Printf(0,48,OLED_8X16,"FLAGP:%1d",TimerErrorFLAG);
//		OLED_Printf(64,48,OLED_8X16,"%05d",TimerCount);
//		OLED_Update();
//	}
//	
//}

//void TIM1_UP_IRQHandler(void)
//{
//	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//	{
//		MPU6050_GetData(&AX,&AY,&AZ,&GX,&GY,&GZ); 
//		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//		{
//			TimerErrorFLAG=1;
//			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//		}
//		TimerCount=TIM_GetCounter(TIM1);
//	}
//}

/*PWM驱动直流电机&编码器测试*/
//float SpeedL,SpeedR;
//int main(void)
//{
//	OLED_Init();
//	Key_Init();
//	Motor_Init();
//	Encoder_Init();
//	
//	Timer_Init();
//	
//	uint16_t KeyNum;
//	int8_t PWML=0,PWMR=0;
//	
//	while (1)
//	{
//		KeyNum=Key_GetNum();
//		
//		if(KeyNum==1)
//		{
//			PWML+=10;
//		}
//		if(KeyNum==2)
//		{
//			PWML-=10;
//		}
//		if(KeyNum==3)
//		{
//			PWMR+=10;
//		}
//		if(KeyNum==4)
//		{
//			PWMR-=10;
//		}
//		Motor_SetPWM(1,PWML);
//		Motor_SetPWM(2,PWMR);
//		OLED_Printf(0,0,OLED_8X16,"PWML:%+04d",PWML);
//		OLED_Printf(0,16,OLED_8X16,"PWMR:%+04d",PWMR);
//		OLED_Printf(0,32,OLED_8X16,"SpeedL:%+06.2f",SpeedL);
//		OLED_Printf(0,48,OLED_8X16,"SpeedR:%+06.2f",SpeedR);
//		OLED_Update();
//	}
//}

//void TIM1_UP_IRQHandler(void)
//{
//	static uint16_t Count;
//	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//	{
//		Key_Tick();
//		Count++;
//		if(Count>=50)
//		{
//			Count=0;
//			SpeedL=Encoder_Get(1)/44.0/0.05/9.27666;
//			SpeedR=Encoder_Get(2)/44.0/0.05/9.27666;
//		}
//		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//	}
//}

/*串口&蓝牙通信测试*/
//int main(void)
//{
//	OLED_Init();
//	Serial_Init();
//	BlueSerial_Init();
//	
//	Serial_SendString("Hello");
//	Serial_Printf("Hello");
//	BlueSerial_Printf("hello");
//	
//	
//	while(1)
//	{
//		if(Serial_GetRxFlag()==1)
//		{
//			uint8_t Data=Serial_GetRxData();
//			OLED_Printf(0,0,OLED_8X16,"Data:%02x",Data);
//			OLED_Update();
//		
//		}
//		if(BlueSerial_RxFlag==1)
//		{
//			OLED_Printf(0,16,OLED_8X16,"%s",BlueSerial_RxPacket);
//			OLED_Update();
//			BlueSerial_RxFlag=0;
//		}
//	}
//}
/*NRF24L01无线通信模块测试*/
//uint8_t KeyNum;
//int main(void)
//{
//	OLED_Init();
//	Key_Init();
//	NRF24L01_Init();
//	
//	Timer_Init();
//	
//	while(1)
//	{
//		
//		KeyNum=Key_GetNum();
//		if(KeyNum==2)
//		{
//			OLED_Printf(64,0,OLED_8X16,"%02d",KeyNum);
//			OLED_Update();
//		}
//		if(KeyNum==3)
//		{
//			OLED_Printf(64,16,OLED_8X16,"%02d",KeyNum);
//			OLED_Update();
//		}
//		if(KeyNum==4)
//		{
//			OLED_Printf(64,32,OLED_8X16,"%02d",KeyNum);
//			OLED_Update();
//		}
//		if(KeyNum==1)
//		{
//			
//			NRF24L01_TxPacket[0]=0x55;
//			NRF24L01_TxPacket[1]=0x66;
//			NRF24L01_TxPacket[2]=0xAA;
//			NRF24L01_TxPacket[3]=0xBB;
//			
//			NRF24L01_Send();
//		}
//		
//			if(NRF24L01_Receive()==1)
//			{
//				OLED_ShowBinNum(0,0,NRF24L01_RxPacket[0],2,OLED_8X16);
//				OLED_ShowBinNum(0,16,NRF24L01_RxPacket[1],2,OLED_8X16);
//				OLED_ShowBinNum(0,32,NRF24L01_RxPacket[2],2,OLED_8X16);
//				OLED_ShowBinNum(0,48,NRF24L01_RxPacket[3],2,OLED_8X16);
//				
//				OLED_Update();
//			}
//			
//	}
//}

//void TIM1_UP_IRQHandler(void)
//{
//	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//	{
//		Count++;
//		Key_Tick();
//		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//	}
//}
