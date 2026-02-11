#ifndef __ADC_EX_H_
#define __ADC_EX_H_

/* Includes -----------------------------------------------------------------*/
#include "APP.h"
#include <stdio.h>
#include <string.h> 
#include "adc.h"

/* Paramters define ---------------------------------------------------------*/
#define ADC1_RGLBUF_SIZE 3
#define ADC2_RGLBUF_SIZE 4
#define ADC1_INJBUF_SIZE 1
#define ADC2_INJBUF_SIZE 1
#define ADC_TOTAL_RGLBUF_SIZE \
(ADC1_RGLBUF_SIZE + ADC2_RGLBUF_SIZE + ADC1_INJBUF_SIZE + ADC2_INJBUF_SIZE)


typedef struct
{
    // 需要按照 ADC通道扫描顺序声明
    // Regular
    // ADC1
    uint16_t Vref;
    uint16_t IC;
    uint16_t IBUS;
    // ADC2
    uint16_t VBUS;
    uint16_t VA;
    uint16_t VB;
    uint16_t VC;
    // Inject
    // ADC1
    uint16_t IA;
    // ADC2
    uint16_t IB;

} ADC_CHxBUF_t;


typedef struct
{
    uint16_t Buf[ADC_TOTAL_RGLBUF_SIZE];
    uint16_t Buf_F[ADC_TOTAL_RGLBUF_SIZE];

    ADC_CHxBUF_t *pBuf;
    ADC_CHxBUF_t *pBuf_F;

    float Alpha_Vref;

    float Alpha_IBUS;
    float Alpha_IA;
    float Alpha_IB;
    float Alpha_IC;
    float Alpha_VBUS;
    float Alpha_VA;
    float Alpha_VB;
    float Alpha_VC;

    float K_IBUS;
    float K_IA;
    float K_IB;
    float K_IC;
    float K_VBUS;
    float K_VA;
    float K_VB;
    float K_VC;
    
    float Offset_IBUS;
    float Offset_IA;
    float Offset_IB;
    float Offset_IC;

} ADC_Filter_t;

typedef struct
{
    float Vref;
    float Vref_div2;

    float I_BUS;
    float I_U;
    float I_V;
    float I_W;

    float U_BUS;
    float U_U;
    float U_V;
    float U_W;

} ADC_Data_t;

extern ADC_Filter_t xADCF;
extern ADC_Data_t xADC;

// 读取 VREFINT 校准值
// #define VREFINT_CAL_ADDR  ((u16*) ((uint32_t) 0x1FFF75AA)) 在stm32g4xx_adc.h
#define Vrefint 1.212f

// 一阶滞后滤波参数
// #define ALPHA_NUM 0.25f  // α = ALPHA_NUM / ALPHA_DEN

/* I nternal functions -------------------------------------------------------*/
void ADC_FilterInit(void);
uint16_t Filter_Bypass(uint16_t in, uint16_t last, float alpha);
uint16_t LPF_1st(uint16_t newVal, uint16_t lastFilteredVal, float Alpha);

/* Extern functions ---------------------------------------------------------*/
void ADC_Init(ADC_Filter_t *ADC_F);
float ADC_GetVref(void);
float ADC_GetIBUS(float Offset);
float ADC_GetIA(float Offset);
float ADC_GetIB(float Offset);
float ADC_GetIC(float Offset);
float ADC_GetVBUS(void);
float ADC_GetVA(void);
float ADC_GetVB(void);
float ADC_GetVC(void);


#endif
