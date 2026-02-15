#include "main.h"
#include "PMSM.h"
#include "FOC.h"
#include "adc.h"
#include "tim.h"
#include "ADC_ex.h"


void Motor_Init(void)
{
    FOC_Init();
    
    // ADC配置
    ADC_Init(&xADCF);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    // PWM配置
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    

}

void Motor_Run(void)
{
    xADCF.pBuf->IA = ADC1->JDR1;
    xADCF.pBuf->IB = ADC2->JDR1;

    xADC.Vref = ADC_GetVref();
    xADC.Vref_div2 = xADC.Vref / 2.0f;
    xADC.I_BUS = ADC_GetIBUS(xADCF.Offset_IBUS);
    xADC.I_U   = ADC_GetIA(xADCF.Offset_IA);
    xADC.I_V   = ADC_GetIB(xADCF.Offset_IB);
    xADC.I_W   = xADC.I_BUS - xADC.I_U - xADC.I_V;
    xADC.U_BUS = ADC_GetVBUS();
    xADC.U_U   = ADC_GetVA();
    xADC.U_V   = ADC_GetVB();
    xADC.U_W   = ADC_GetVC();


    // 强拖
    static float theta;
    theta += 0.01f;
    if (theta > 2 * PI)
        theta -= 2 * PI;
    else if (theta < 0)
        theta += 2 * PI;
    xExtX.Theta = theta;

    // 调用 FOC
    FOC_Run();

    // 驱动电机
    TIM1->CCR1 = xPWM.Tcmp1;
    TIM1->CCR2 = xPWM.Tcmp2;
    TIM1->CCR3 = xPWM.Tcmp3;
}

