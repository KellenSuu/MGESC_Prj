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
    
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    Motor_Run();

}
