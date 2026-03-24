#ifndef __PID_H
#define __PID_H

typedef struct 
{
	float Target;
	float Actual;
	float Actual1;
	float Out;
	float Out1;
	
	float Kp;
	float Ki;
	float Kd;
	
	float Error0;
	float Error1;
	float ErrorInt;
	
	float ErrorIntMax;
	float ErrorIntMin;
	
	float OutMax;
	float OutMin;
	float OutOffset;
} PID_t;
#define EPS 1e-6

void PID_Init(PID_t *p);
void PID_Update(PID_t *p);

#endif
