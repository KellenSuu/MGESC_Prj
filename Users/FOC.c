#include "main.h"
#include "FOC.h"
#include "math.h"
#include "ADC_ex.h"

Transf_Cos_Sin_t xTransf_Cos_Sin;
Vol_DQ_t xVol_DQ;
Vol_AlphaBeta_t xVol_AlphaBeta;
TIM_PWM_Cmp_t xPWM;
ExtX_t X;


void FOC_Init(void)
{
    X.Tpwm = 8400 * 2;
    xVol_DQ.Ud = 0.0f;
    xVol_DQ.Uq = 1.0f;

}

void FOC_Run()
{
    Angle_To_Con_Sin(X.Theta, &xTransf_Cos_Sin);        // 计算三角函数
    Rev_Park_Transf(xVol_DQ, xTransf_Cos_Sin, &xVol_AlphaBeta); // 反Park变换
    SVPWM_Calc(xVol_AlphaBeta, 15.0f, X.Tpwm);    // SVPWM
}

void Angle_To_Con_Sin(float angle, Transf_Cos_Sin_t* cos_sin)
{
    cos_sin->Cos = cosf(angle);
    cos_sin->Sin = sinf(angle);
}

void Rev_Park_Transf(Vol_DQ_t U_dq, Transf_Cos_Sin_t cos_sin, Vol_AlphaBeta_t* U_ab)
{
    U_ab->Ualpha = cos_sin.Cos * U_dq.Ud - cos_sin.Sin * U_dq.Uq;
    U_ab->Ubeta = cos_sin.Sin * U_dq.Ud + cos_sin.Cos * U_dq.Uq;
}

void SVPWM_Calc(Vol_AlphaBeta_t U_ab, float Udc, float Tpwm)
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
