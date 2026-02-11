#ifndef __FOC_H_
#define __FOC_H_

/* Includes -----------------------------------------------------------------*/

/* Paramters define ---------------------------------------------------------*/

typedef struct 
{
    float Ud;
    float Uq;
} Vol_DQ_t;

typedef struct 
{
    float Ualpha;
    float Ubeta;
} Vol_AlphaBeta_t;

typedef struct 
{
    float Cos;
    float Sin;
} Transf_Cos_Sin_t;

typedef struct 
{
    float Id_ref;   // D轴电流参考值
    float Iq_ref;   // Q轴电流参考值
    float Speed_ref;   // 电机转速参考值
    float Theta;    // 转子角度
    float Tpwm;     // 电机PWM周期

} ExtX_t;

typedef struct 
{
    uint16_t Tcmp1;
    uint16_t Tcmp2;
    uint16_t Tcmp3;
} TIM_PWM_Cmp_t;

extern Transf_Cos_Sin_t xTransf_Cos_Sin;
extern Vol_DQ_t xVol_DQ;
extern Vol_AlphaBeta_t xVol_AlphaBeta;
extern TIM_PWM_Cmp_t xPWM;
extern ExtX_t X;

/* Internal functions -------------------------------------------------------*/
void Angle_To_Con_Sin(float angle, Transf_Cos_Sin_t* cos_sin);
void Rev_Park_Transf(Vol_DQ_t U_dq, Transf_Cos_Sin_t cos_sin, Vol_AlphaBeta_t* U_alpha_beta);
void SVPWM_Calc(Vol_AlphaBeta_t U_ab, float Udc, float Ts);

/* Extern functions ---------------------------------------------------------*/
void FOC_Init(void);
void FOC_Run(void);

#endif
