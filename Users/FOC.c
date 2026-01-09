#include "main.h"
#include "FOC.h"

Vol_AlphaBeta_t xVol_AlphaBeta;
TIM_PWM_Cmp_t xPWM;

void FOC_Run()
{

}

void SVPWM_Calc(float V_alpha, float V_beta, float Udc, float Ts)
{
    int sector;
    float Tx, Ty, T, Ta, Tb, Tc;

    //
    sector = 0;
    if (V_beta > 0.0f)
        sector = 1;
    if ((sqrt3_div_2 * V_alpha - 0.5f * V_beta) > 0.0f)
        sector += 2;
    if ((-sqrt3_div_2 * V_alpha - V_beta) > 0.0f)
        sector += 4;
    
    // 
    switch (sector)
    {
    case 1:
        Tx = (sqrt3 * Ts / Udc) * (-sqrt3_div_2 * V_alpha + 0.5f * V_beta); // Z
        Ty = (sqrt3 * Ts / Udc) * (sqrt3_div_2 * V_alpha + 0.5f * V_beta);  // Y
        break;
    case 2:
        Tx = (sqrt3 * Ts / Udc) * (sqrt3_div_2 * V_alpha + 0.5f * V_beta);  // Y
        Ty = -(sqrt3 * Ts * V_beta / Udc);                                  // -X
        break;
    case 3:
        Tx = -(sqrt3 * Ts / Udc) * (-sqrt3_div_2 * V_alpha + 0.5f * V_beta); // -Z
        Ty = (sqrt3 * Ts * V_beta / Udc);                                    // X
        break;
    case 4:
        Tx = -(sqrt3 * Ts * V_beta / Udc);                                  // -X
        Ty = (sqrt3 * Ts / Udc) * (-sqrt3_div_2 * V_alpha + 0.5f * V_beta); // Z
        break;
    case 5:
        Tx = (sqrt3 * Ts * V_beta / Udc);                                    // X
        Ty = -(sqrt3 * Ts / Udc) * (sqrt3_div_2 * V_alpha + 0.5f * V_beta);  // -Y
        break;
    default:  // 6
        Tx = -(sqrt3 * Ts / Udc) * (sqrt3_div_2 * V_alpha + 0.5f * V_beta);  // -Y
        Ty = -(sqrt3 * Ts / Udc) * (-sqrt3_div_2 * V_alpha + 0.5f * V_beta); // -Z
        break;
    }
    
    // 过调制
    T = Tx + Ty;
    if (T > Ts)
    {
        Tx /= T;
        Ty /= T;
    }

    // 扇区切换时间点
    Ta = (Ts - Tx - Ty) / 4.0f;
    Tb = Ta + Tx / 2.0f;
    Tc = Tb + Ty / 2.0f;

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
