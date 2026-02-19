#include "bsp_adc.h"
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

    // 启动 ADC1注入组转换
    if (HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK)
        Error_Handler();
    // 启动 ADC2注入组转换
    if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
        Error_Handler();

    // 启动 ADC1常规组转换
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADC_F->Buf, ADC1_RGLBUF_SIZE) != HAL_OK)
        Error_Handler();
    // 启动 ADC2常规组转换
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)ADC_F->Buf + ADC1_RGLBUF_SIZE, ADC2_RGLBUF_SIZE) != HAL_OK)
        Error_Handler();

    ADC_FilterInit();
}

/**
 * @brief 
 */
void ADC_FilterInit(void)
{
    xADCF.Alpha_Vref = 0.3f;

    xADCF.Alpha_IBUS = 0.3f;
    xADCF.Alpha_IA   = 0.3f;
    xADCF.Alpha_IB   = 0.3f;
    xADCF.Alpha_IC   = 0.3f;
    xADCF.Alpha_VBUS = 0.3f;
    xADCF.Alpha_VA   = 0.3f;
    xADCF.Alpha_VB   = 0.3f;
    xADCF.Alpha_VC   = 0.3f;

    xADCF.K_IBUS = 10.0f;
    xADCF.K_IA   = 10.0f;
    xADCF.K_IB   = 10.0f;
    xADCF.K_IC   = 10.0f;
    xADCF.K_VBUS = 16.0f;
    xADCF.K_VA   = 16.0f;
    xADCF.K_VB   = 16.0f;
    xADCF.K_VC   = 16.0f;

    xADCF.Offset_IBUS = -1.708f;
    xADCF.Offset_IA = -1.6859f;
    xADCF.Offset_IB = -1.679f;
    xADCF.Offset_IC = -1.706f;

    xADCF.pBuf = (ADC_CHxBUF_t *)xADCF.Buf;
    xADCF.pBuf_F = (ADC_CHxBUF_t *)xADCF.Buf_F;
}

/**
 * @brief 获取 Vref
 */
float ADC_GetVref(void)
{
    uint16_t vrefint_cal = *VREFINT_CAL_ADDR;
    xADCF.pBuf_F->Vref = LPF_1st(xADCF.pBuf->Vref, xADCF.pBuf_F->Vref,xADCF.Alpha_Vref);
    return 3.0f * (float)vrefint_cal / (float)xADCF.pBuf_F->Vref; // 3.0f 为出厂校准值
}

/**
 * @brief 
 */
float ADC_GetIBUS(float Offset)
{
    xADCF.pBuf_F->IBUS = LPF_1st(xADCF.pBuf->IBUS, xADCF.pBuf_F->IBUS, xADCF.Alpha_IBUS);
    return ((float)xADCF.pBuf_F->IBUS * xADC.Vref / 4095.0f + Offset) * xADCF.K_IBUS;
}
float ADC_GetIA(float Offset)
{
    xADCF.pBuf_F->IA = LPF_1st(xADCF.pBuf->IA, xADCF.pBuf_F->IA, xADCF.Alpha_IA);
    return ((float)xADCF.pBuf_F->IA * xADC.Vref / 4095.0f + Offset) * xADCF.K_IA;
}
float ADC_GetIB(float Offset)
{
    xADCF.pBuf_F->IB = LPF_1st(xADCF.pBuf->IB, xADCF.pBuf_F->IB, xADCF.Alpha_IB);
    return ((float)xADCF.pBuf_F->IB * xADC.Vref / 4095.0f + Offset) * xADCF.K_IB;
}
float ADC_GetIC(float Offset)
{
    xADCF.pBuf_F->IC = LPF_1st(xADCF.pBuf->IC, xADCF.pBuf_F->IC, xADCF.Alpha_IC);
    return ((float)xADCF.pBuf_F->IC * xADC.Vref / 4095.0f + Offset) * xADCF.K_IC;
}

/**
 * @brief 
 */
float ADC_GetVBUS(void)
{
    xADCF.pBuf_F->VBUS = LPF_1st(xADCF.pBuf->VBUS, xADCF.pBuf_F->VBUS, xADCF.Alpha_VBUS);
    return ((float)xADCF.pBuf_F->VBUS * xADC.Vref / 4095.0f) * xADCF.K_VBUS;
}
float ADC_GetVA(void)
{
    xADCF.pBuf_F->VA = LPF_1st(xADCF.pBuf->VA, xADCF.pBuf_F->VA, xADCF.Alpha_VA);
    return ((float)xADCF.pBuf_F->VA * xADC.Vref / 4095.0f) * xADCF.K_VA;
}
float ADC_GetVB(void)
{
    xADCF.pBuf_F->VB = LPF_1st(xADCF.pBuf->VB, xADCF.pBuf_F->VB, xADCF.Alpha_VB);
    return ((float)xADCF.pBuf_F->VB * xADC.Vref / 4095.0f) * xADCF.K_VB;
}
float ADC_GetVC(void)
{
    xADCF.pBuf_F->VC = LPF_1st(xADCF.pBuf->VC, xADCF.pBuf_F->VC, xADCF.Alpha_VC);
    return ((float)xADCF.pBuf_F->VC * xADC.Vref / 4095.0f) * xADCF.K_VC;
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

