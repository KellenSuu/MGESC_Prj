#include "main.h"
#include "FOC.h"
#include "math.h"
#include "ADC_ex.h"

ExtX_t xExtX;
Transf_Cos_Sin_t xTransf_Cos_Sin;
V_DQ_t xV_DQ;
V_AlphaBeta_t xV_AlphaBeta;
I_AlphaBeta_t xI_AlphaBeta;
I_UVW_t xI_uvm;
TIM_PWM_Cmp_t xPWM;

void FOC_Init(void)
{
    xExtX.Tpwm = 8400 * 2;
    xExtX.Vbus = 24.0f;
    xV_DQ.Ud = 0.0f;
    xV_DQ.Uq = 1.0f;

}

/**
 * @brief 
 * 
 * @param angle 
 * @param cos_sin 
 */
void angle_to_con_sin(float angle, Transf_Cos_Sin_t* cos_sin)
{
    cos_sin->Cos = cosf(angle);
    cos_sin->Sin = sinf(angle);
}

/**
 * @brief PARK反变换 直流变交流
 * @param U_dq 
 * @param cos_sin 
 * @param U_ab 
 */
void rev_park_transf(V_DQ_t U_dq, Transf_Cos_Sin_t cos_sin, V_AlphaBeta_t* U_ab)
{
    U_ab->Ualpha = cos_sin.Cos * U_dq.Ud - cos_sin.Sin * U_dq.Uq;
    U_ab->Ubeta = cos_sin.Sin * U_dq.Ud + cos_sin.Cos * U_dq.Uq;
}

/**
 * @brief Clarke变换 由三相互差120度变换到两相互差90度
 * @param I_uvw 
 * @param I_alpha_beta 
 */
void clarke_transform(I_UVW_t I_uvw, I_AlphaBeta_t *I_alpha_beta)
{
    I_alpha_beta->Ialpha = I_uvw.Iu;
    I_alpha_beta->Ibeta  = (I_uvw.Iu + I_uvw.Iv * 2.0f) * sqrt3_div_3;
}

/**
 * @brief PARK变换 交流变直流
 * @param I_alpha_beta 
 * @param cos_sin 
 * @param I_dq 
 */
void park_transform(I_AlphaBeta_t I_alpha_beta, Transf_Cos_Sin_t cos_sin, I_DQ_t *I_dq)
{
    I_dq->Id = I_alpha_beta.Ialpha * cos_sin.Cos + I_alpha_beta.Ibeta * cos_sin.Sin;
    I_dq->Iq = I_alpha_beta.Ibeta * cos_sin.Cos - I_alpha_beta.Ialpha * cos_sin.Sin;
}

/**
 * @brief 
 * 
 * @param U_ab 
 * @param Udc 
 * @param Tpwm 
 */
void SVPWM_Calc(V_AlphaBeta_t U_ab, float Udc, float Tpwm)
{
    int sector;
    float Tx, Ty, T, Ta, Tb, Tc;

    // 矢量扇区选择 (N=4C+2B+A)
    sector = 0;
    if (U_ab.Ubeta > 0.0f)
        sector = 1;
    if ((sqrt3 * U_ab.Ualpha - U_ab.Ubeta) / 2.0f > 0.0f)
        sector += 2;
    if ((-sqrt3 * U_ab.Ualpha - U_ab.Ubeta) / 2.0f > 0.0f)
        sector += 4;
    
    // 计算失量作用时间
    switch (sector)
    {
    case 1:
        Tx = (-1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc);  // Z
        Ty = (1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc);   // Y
        break;
    case 2:
        Tx = (1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc);   // Y
        Ty = -(sqrt3 * U_ab.Ubeta) * (Tpwm / Udc);                             // -X
        break;
    case 3:
        Tx = -(-1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc); // -Z
        Ty = (sqrt3 * U_ab.Ubeta) * (Tpwm / Udc);                              // X
        break;
    case 4:
        Tx = -(sqrt3 * U_ab.Ubeta) * (Tpwm / Udc);                             // -X
        Ty = (-1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc);  // Z
        break;
    case 5:
        Tx = (sqrt3 * U_ab.Ubeta) * (Tpwm / Udc);                              // X
        Ty = -(1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc);  // -Y
        break;
    default:  // 6
        Tx = -(1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc);  // -Y
        Ty = -(-1.5f * U_ab.Ualpha + sqrt3_div_2 * U_ab.Ubeta) * (Tpwm / Udc); // -Z
        break;
    }
    
    // 过调制
    T = Tx + Ty;
    if (T > Tpwm)
    {
        Tx /= T;
        Ty /= T;
    }

    // 扇区切换时间点
    Ta = (Tpwm - Tx - Ty) / 4.0f;
    Tb = Tx / 2.0f + Ta;
    Tc = Ty / 2.0f + Tb;

    // 
    switch (sector)
    {
    case 1:
        xPWM.Tcmp1 = Tb;
        xPWM.Tcmp2 = Ta;
        xPWM.Tcmp3 = Tc;
        break;
    case 2:
        xPWM.Tcmp1 = Ta;
        xPWM.Tcmp2 = Tc;
        xPWM.Tcmp3 = Tb;
        break;
    case 3:
        xPWM.Tcmp1 = Ta;
        xPWM.Tcmp2 = Tb;
        xPWM.Tcmp3 = Tc;
        break;
    case 4:
        xPWM.Tcmp1 = Tc;
        xPWM.Tcmp2 = Tb;
        xPWM.Tcmp3 = Ta;
        break;
    case 5:
        xPWM.Tcmp1 = Tc;
        xPWM.Tcmp2 = Ta;
        xPWM.Tcmp3 = Tb;
        break;
    case 6:
        xPWM.Tcmp1 = Tb;
        xPWM.Tcmp2 = Tc;
        xPWM.Tcmp3 = Ta;
        break;
    }
}


/**
 * @brief 
 * 
 */
void FOC_Run(void)
{
    // 反馈
    xI_uvm.Iu = xADC.I_U;
    xI_uvm.Iv = xADC.I_V;
    xI_uvm.Iw = xADC.I_W;
    clarke_transform(xI_uvm, &xI_AlphaBeta);

    // 正向
    angle_to_con_sin(xExtX.Theta, &xTransf_Cos_Sin);        // 计算三角函数
    rev_park_transf(xV_DQ, xTransf_Cos_Sin, &xV_AlphaBeta); // 反Park变换
    SVPWM_Calc(xV_AlphaBeta, xExtX.Vbus, xExtX.Tpwm);            // SVPWM
}

