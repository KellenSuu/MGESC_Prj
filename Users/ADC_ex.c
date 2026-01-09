#include "ADC_ex.h"
// #include "math.h"

ADC_Filter_t xADCF;
ADC_Data_t xADC;

/**
 * @brief 
 */
void ADC_Init(ADC_Filter_t *ADC_F)
{
    // 校准 ADC1
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
        Error_Handler();
    // 校准 ADC2
    if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
        Error_Handler();
        
    if (HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK)    // 启动 ADC1注入组转换
        Error_Handler();
    if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)    // 启动 ADC2注入组转换
        Error_Handler();

    // 启动 ADC1常规组转换
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADC_F->Buf, ADC1_RGLBUF_SIZE) != HAL_OK)
        Error_Handler();
    // 启动 ADC2常规组转换
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)ADC_F->Buf + ADC1_RGLBUF_SIZE, ADC2_RGLBUF_SIZE) != HAL_OK)
        Error_Handler();

    ADC_FilterInit(ADC_F);
}

/**
 * @brief 
 */
void ADC_FilterInit(ADC_Filter_t *f)
{
    f->pBuf   = (ADC_CHxBUF_t *)f->Buf;
    f->pBuf_F = (ADC_CHxBUF_t *)f->Buf_F;

    f->IA.raw    = &f->pBuf->IC;
    f->IA.filt   = &f->pBuf_F->IA;
    f->IA.filter = LPF_1st;
    f->IA.alpha  = 0.3f;
    f->IA.gain   = 10.0f;
    f->IA.offset = -1.66f;

    f->IB.raw    = &f->pBuf->IB;
    f->IB.filt   = &f->pBuf_F->IB;
    f->IB.filter = LPF_1st;
    f->IB.alpha  = 0.3f;
    f->IB.gain   = 10.0f;
    f->IB.offset = -1.66f;

    f->IC.raw    = &f->pBuf->IC;
    f->IC.filt   = &f->pBuf_F->IC;
    f->IC.filter = LPF_1st;
    f->IC.alpha  = 0.3f;
    f->IC.gain   = 10.0f;
    f->IC.offset = -1.66f;

    f->IBUS.raw    = &f->pBuf->IBUS;
    f->IBUS.filt   = &f->pBuf_F->IBUS;
    f->IBUS.filter = LPF_1st;
    f->IBUS.alpha  = 0.2f;
    f->IBUS.gain   = 10.0f;
    f->IBUS.offset = -1.66f;

    f->VBUS.raw    = &f->pBuf->VBUS;
    f->VBUS.filt   = &f->pBuf_F->VBUS;
    f->VBUS.filter = LPF_1st;
    f->VBUS.alpha  = 0.2f;
    f->VBUS.gain   = 16.0f;
    f->VBUS.offset = 0.0f;

    f->VA.raw    = &f->pBuf->VA;
    f->VA.filt   = &f->pBuf_F->VA;
    f->VA.filter = LPF_1st;
    f->VA.alpha  = 0.3f;
    f->VA.gain   = 16.0f;
    f->VA.offset = 0.0f;

    f->VB.raw    = &f->pBuf->VB;
    f->VB.filt   = &f->pBuf_F->VB;
    f->VB.filter = LPF_1st;
    f->VB.alpha  = 0.3f;
    f->VB.gain   = 16.0f;
    f->VB.offset = 0.0f;

    f->VC.raw    = &f->pBuf->VC;
    f->VC.filt   = &f->pBuf_F->VC;
    f->VC.filter = LPF_1st;
    f->VC.alpha  = 0.3f;
    f->VC.gain   = 16.0f;
    f->VC.offset = 0.0f;
}

// /**
//  * @brief 获取 Vref
//  */
// float ADC_GetVref(void)
// {
//     u16 vrefint_cal = *VREFINT_CAL_ADDR;
//     xADC.pBuf_F->Vref = FirstOrderLagFilter((u16)xADC.pBuf->Vref, (u16)xADC.pBuf_FL->Vref,xADC.Alpha_Vref);
//     xADC.pBuf_FL->Vref = xADC.pBuf_F->Vref; // 更新滤波器的上一个值
//     float Vref = 3.0f * (float)vrefint_cal / (float)xADC.pBuf_F->Vref; // 3.0f 为出厂校准值
//     return Vref;
// }

/**
 * @brief 
 */
float ADC_GetActual(ADC_CH_t *ch, float Vref)
{
    if (ch->filter)
        *ch->filt = ch->filter(*ch->raw, *ch->filt, ch->alpha);
    else
        *ch->filt = *ch->raw;
    float Vadc = (*ch->filt) * Vref / 4095.0f + ch->offset;
    return Vadc * ch->gain;
}

/**
 * @brief 
 */
uint16_t Filter_Bypass(uint16_t in, uint16_t last, float alpha)
{
    (void)last;
    (void)alpha;
    return in;
}

/* 一阶滞后滤波 */
/**
 * @brief  一阶滞后滤波
 *
 * @param newVal  最新采样值
 * @param lastFilteredVal 上一次滤波值
 * @return uint16_t
 */
uint16_t LPF_1st(uint16_t newVal, uint16_t lastFilteredVal, float Alpha)
{
    return (uint16_t)(Alpha * newVal + (1 - Alpha) * lastFilteredVal);
}

