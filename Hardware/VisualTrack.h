#ifndef __VISUALTRACK_H
#define __VISUALTRACK_H


#include <stdint.h>
#include "PID.h"

/* ===== 参数配置 ===== */
#define DX_DEADZONE       100


/* ===== 接口 ===== */
void  VisionTrack_Init(void);
void  VisionTrack_Task(void);
float VisionTrack_GetTurnCmd(void);
float VisionTrack_GetSpeedCmd(void);
uint8_t Target_Judge(uint8_t ID);
float Smooth_dx(float raw);
float Smooth_dh(float raw);
extern PID_t DXPID;
extern PID_t DHPID;

#endif
