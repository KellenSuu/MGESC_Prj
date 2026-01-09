#ifndef __FOC_H_
#define __FOC_H_

/* Includes -----------------------------------------------------------------*/

/* Paramters define ---------------------------------------------------------*/
typedef struct 
{
    float V_alpha;
    float V_beta;

} Vol_AlphaBeta_t;

extern Vol_AlphaBeta_t xVol_AlphaBeta;

typedef struct 
{
    uint16_t Tcmp1;
    uint16_t Tcmp2;
    uint16_t Tcmp3;

} TIM_PWM_Cmp_t;

extern TIM_PWM_Cmp_t xPWM;

/* Internal functions -------------------------------------------------------*/
void SVPWM_Calc(float V_alpha, float V_beta, float Udc, float Ts);

/* Extern functions ---------------------------------------------------------*/
void FOC_Run();


#endif
