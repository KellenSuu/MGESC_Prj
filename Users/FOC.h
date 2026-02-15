#ifndef __FOC_H_
#define __FOC_H_

/* Includes -----------------------------------------------------------------*/

/* Paramters define ---------------------------------------------------------*/
#define PI            3.14159265f
#define sqrt2         1.41421356f
#define sqrt2_div_2   0.70710678f
#define sqrt3         1.73205078f
#define sqrt3_div_2   0.86602540f
#define sqrt3_div_3   0.57735027f

typedef struct 
{
    float Ud;
    float Uq;
} V_DQ_t;

typedef struct 
{
    float Ualpha;
    float Ubeta;
} V_AlphaBeta_t;

typedef struct 
{
    float Id;
    float Iq;
} I_DQ_t;

typedef struct 
{
    float Ialpha;
    float Ibeta;
} I_AlphaBeta_t;

typedef struct 
{
    float Iu;
    float Iv;
    float Iw;
} I_UVW_t;

typedef struct 
{
    float Cos;
    float Sin;
} Transf_Cos_Sin_t;

typedef struct 
{
    float Id_ref;       // D轴电流参考值
    float Iq_ref;       // Q轴电流参考值
    float Speed_ref;    // 电机转速参考值
    float Theta;        // 转子角度
    float Tpwm;         // 电机PWM周期
    float Vbus;         

} ExtX_t;

typedef struct 
{
    uint16_t Tcmp1;
    uint16_t Tcmp2;
    uint16_t Tcmp3;
} TIM_PWM_Cmp_t;

extern ExtX_t xExtX;
extern Transf_Cos_Sin_t xTransf_Cos_Sin;
extern V_DQ_t xV_DQ;
extern V_AlphaBeta_t xV_AlphaBeta;
extern I_AlphaBeta_t xI_AlphaBeta;
extern I_UVW_t xI_uvm;
extern TIM_PWM_Cmp_t xPWM;

/* Internal functions -------------------------------------------------------*/

/* Extern functions ---------------------------------------------------------*/
void FOC_Init(void);
void FOC_Run(void);

#endif
