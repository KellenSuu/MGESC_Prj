#include "main.h"
#include "IRQ.h"
#include "PMSM.h"

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    Motor_Run();

}
    