#ifndef _PID_H_
#define _PID_H_

/* Includes -----------------------------------------------------------------*/
#include "main.h"

/* Paramters define ---------------------------------------------------------*/
typedef struct
{
	float Kp;
	float Ki;
	float Kd;
	float Bias;           // 偏差结果
	float Bias_now;       // 保存本次偏差结果
	float Bias_last;      // 保存上次偏差结果
	float Result;         // 计算结果
	float Result_max;     // 输出的最大值
	float Result_min;     // 输出的最小值
	
} PID_TypeDef;



/* Internal functions -------------------------------------------------------*/


/* Extern functions ---------------------------------------------------------*/
void PID_Init(void);
float Incremental_PID(PID_TypeDef *PID, float Measured, float Target);


#endif
