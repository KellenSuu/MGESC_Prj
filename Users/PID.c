#include "PID.h"



void PID_Init(void)
{

}


/**
 * @brief 增量PID控制器
 * PID名称，测量值，目标值
 * @note 根据增量式离散PID公式
        dac+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
        e(k)代表本次偏差
        e(k-1)代表上一次的偏差  以此类推
        Result代表增量输出
        Dac+=Kp[e（k）-e(k-1)]+Ki*e(k)
 */
float Incremental_PID(PID_TypeDef *PID, float Measured, float Target)
{
    // 计算偏差
	PID->Bias = Target - Measured;
    // 增量式PID控制器
	PID->Result +=  PID->Kp * (PID->Bias - PID->Bias_now) +
                    PID->Ki * PID->Bias +
                    PID->Kd * (PID->Bias - 2 * PID->Bias_now + PID->Bias_last);
	// 保存上次偏差
	PID->Bias_last = PID->Bias_now;
    // 保存本次偏差
	PID->Bias_now = PID->Bias;
    // 输出限幅
	if (PID->Result > PID->Result_max)
		PID->Result = PID->Result_max;
	else if (PID->Result < PID->Result_min)
		PID->Result = PID->Result_min;

	return PID->Result;
}
