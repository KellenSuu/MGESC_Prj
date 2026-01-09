#include "main.h"
#include "PMSM.h"
#include "FOC.h"
#include "adc.h"
#include "tim.h"
#include "ADC_ex.h"


void Motor_Init(void)
{
    ADC_Init(&xADCF);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

}


void Motor_Run(void)
{

    xADCF.pBuf->IA = ADC1->JDR1;
    xADCF.pBuf->IB = ADC2->JDR1;
    xADC.I_BUS = ADC_GetActual(&xADCF.IBUS, 3.3f);
    xADC.U_BUS = ADC_GetActual(&xADCF.VBUS, 3.3f);
    xADC.I_U   = ADC_GetActual(&xADCF.IA,   3.3f);
    xADC.I_V   = ADC_GetActual(&xADCF.IB,   3.3f);
    xADC.I_W   = xADC.I_BUS - xADC.I_U - xADC.I_V;
    xADC.U_U   = ADC_GetActual(&xADCF.VA,   3.3f);
    xADC.U_V   = ADC_GetActual(&xADCF.VB,   3.3f);
    xADC.U_W   = ADC_GetActual(&xADCF.VC,   3.3f);

    // // 强拖
    // static float theta;
    // theta += 0.005f;
    // if (theta >= 2 * PI)
    //     theta -= 2 * PI;
    // else if (theta <= 0)
    //     theta += 2 * PI;
    // // rtX.theta = theta;

    // // 调用FOC
    // FOC_Run();

    // // 驱动电机
    // TIM1->CCR1 = xPWM.Tcmp1;
    // TIM1->CCR2 = xPWM.Tcmp2;
    // TIM1->CCR3 = xPWM.Tcmp3;
}

