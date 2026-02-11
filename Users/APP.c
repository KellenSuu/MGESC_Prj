#include "main.h"
#include "PMSM.h"
#include "FOC.h"
#include "stdio.h"


void DEBUG(void);

void APP_Init(void)
{
    Motor_Init();


}

void APP_Work(void)
{
    DEBUG();

}


void DEBUG(void)
{
    printf("%.3f,%d,%d,%d\n", X.Theta,(int)xPWM.Tcmp1, (int)xPWM.Tcmp2, (int)xPWM.Tcmp3);
    
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    Motor_Run();

}
