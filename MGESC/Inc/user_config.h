/**
 * @file user_config.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-17
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __USER_CONFIG_H
#define __USER_CONFIG_H

#include "main.h"
#include "mgesc_state.h"

// flash write config
#define USER_CONFIG_VERSION_MAIN            (0x01U)         /**< [15:8] main version */
#define USER_CONFIG_VERSION_SUB             (0x00U)         /**< [ 7:0] sub version */
#define USER_CONFIG_VERSION                 ((USER_CONFIG_VERSION_MAIN << 8) | (USER_CONFIG_VERSION_SUB))
#define USER_CONFIG_FLASH_ADDR              0x0801F800U     // main page
#define USER_CONFIG_FLASH_ADDR_BAK          0x0801F000U     // sub page
#define USER_CONFIG_SECRET_KEY              0x55AA55AAU

// loop control config
#define DEADTIME_COMP                       (DEAD_TIME)
#define MGESC_PWM_ARR                       (PWM_ARR)
#define MGESC_PWM_ARR_HALF                  (MGESC_PWM_ARR / 2)             // ARR init value
#define MGESC_PWM_FREQ                      20000                           // [Hz]
#define MGESC_PWM_PERIOD                    (1.0f / MGESC_PWM_FREQ)         // [s]
#define CURRENT_CONTROL_FREQ                (MGESC_PWM_FREQ)                // [1div]
#define CURRENT_CONTROL_PERIOD              (1.0f / CURRENT_CONTROL_FREQ)   // [s]
#define CONTROLLER_PERIOD                   (CURRENT_CONTROL_PERIOD)
#define CURRENT_BANDWIDTH                   400                             // [Hz] 通常取采样频率的1/10到1/20
#define DEFAULT_PLL_BANDWIDTH               1000                            // [Hz]

// mt6816 config
#define ENCODER_CPR                         16384                           // 
#define ENCODER_CPR_DIV_2                   (ENCODER_CPR >> 1)              // 
#define ENCODER_CPR_TO_RAD                  (6.28318530716f / ENCODER_CPR)  // 
#define ENCODER_SAMPLE_PERIOD               (CURRENT_CONTROL_PERIOD)        // 

// ADC sample config
#define ADC_REGULAR_BUFFER_SIZE             4                               // (ADC1 channel number + ADC2 channel number) / 2
#define V_REG                               3.3f                            // 
#define CURRENT_SHUNT_RES                   0.005f                          // 
#define CURRENT_AMP_GAIN                    20.0f                           // 
#define VIN_R1                              2000.0f                         // 
#define VIN_R2                              15000.0f + 15000.0f             // 
#define CURRENT_TO_ADC_FACTOR               ((V_REG / 4095.0f) / (CURRENT_SHUNT_RES * CURRENT_AMP_GAIN))
#define VOLTAGE_TO_ADC_FACTOR               (((VIN_R2 + VIN_R1) / VIN_R1) * (V_REG / 4095.0f))
#define DEFAULT_ADC_IA_OFFSET               2061            // 
#define DEFAULT_ADC_IB_OFFSET               2056            // 
#define DEFAULT_ADC_IC_OFFSET               2086            // 
#define DEFAULT_ADC_IBUS_OFFSET             2038            // 
#define ADC_RAW_IA_GET()                    (ADC1->JDR1)    // 
#define ADC_RAW_IB_GET()                    (ADC2->JDR1)    // 
#define ADC_RAW_IC_GET()                    (ADC2->JDR2)    // 
#define ADC_RAW_IBUS_GET()                  (ADC1->JDR2)    // 
#define ADC_RAW_VBUS_GET()                  (ADC2->JDR3)    // 

// 
#define MGESC_INJECT_VOLTAGE                3.0f            // [V]
#define DEFAULT_CALIBRATION_ERPM            2000.0f         // [rpm]
#define DEFAULT_CALIBRATION_FREQUENCY       1000.0f         // [kHz]
#define DEFAULT_CALIBRATION_CURRENT         8.0f            // [A]
#define DEFAULT_MAX_DUTY_CYCLE              0.95f
#define DIR_FORWARD                         0               // 正向
#define DIR_REVERSE                         1               // 反向
#define DEFAULT_CURRENT_SAMPLE_DIR          DIR_REVERSE     // 电流采样方向取反
#define DEFAULT_ENCODER_DIR                 DIR_FORWARD     // related to v&w phase


// Motor type config
#define MOTOR_TYPE_2312s 1
#define MOTOR_TYPE_A12 0
#define MOTOR_TYPE_HALL1 0
#define MOTOR_TYPE_PMSM60 0
#define MOTOR_TYPE_FAN 0

#if MOTOR_TYPE_2312s                        // 2312s
#define DEFAULT_MOTOR_PP                    7
#define DEFAULT_MOTOR_R                     0.11f
#define DEFAULT_MOTOR_Ld                    0.0000260f
#define DEFAULT_MOTOR_Lq                    0.0000265f
#define DEFAULT_FLUX_LINKAGE                0.00103f
#define DEFAULT_ENCODER_OFFSET              1966
#elif MOTOR_TYPE_A12                        // A12
#define DEFAULT_MOTOR_PP                    20
#define DEFAULT_MOTOR_R                     0.061f
#define DEFAULT_MOTOR_Ld                    0.0000200f
#define DEFAULT_MOTOR_Lq                    0.0000260f
#define DEFAULT_FLUX_LINKAGE                0.0028f
#define DEFAULT_ENCODER_OFFSET              460
#elif MOTOR_TYPE_HALL1                      // PMSM60
#define DEFAULT_MOTOR_PP                    4
#define DEFAULT_MOTOR_R                     0.74f
#define DEFAULT_MOTOR_Ld                    0.001400f
#define DEFAULT_MOTOR_Lq                    0.001410f
#define DEFAULT_FLUX_LINKAGE                0.01214f
#define DEFAULT_ENCODER_OFFSET              0
#elif MOTOR_TYPE_PMSM60                     // PMSM60
#define DEFAULT_MOTOR_PP                    4
#define DEFAULT_MOTOR_R                     0.17f
#define DEFAULT_MOTOR_Ld                    0.000162f
#define DEFAULT_MOTOR_Lq                    0.000175f
#define DEFAULT_FLUX_LINKAGE                0.0147f
#define DEFAULT_ENCODER_OFFSET              0
#elif MOTOR_TYPE_FAN                        // FAN
#define DEFAULT_MOTOR_PP                    1
#define DEFAULT_MOTOR_R                     0.56f
#define DEFAULT_MOTOR_Ld                    0.000101f
#define DEFAULT_MOTOR_Lq                    0.000129f
#define DEFAULT_FLUX_LINKAGE                0.00152f
#define DEFAULT_ENCODER_OFFSET              0
#endif

#define DEFAULT_MAX_CURRENR                 12.0f           // [A] 限制电流 
#define DEFAULT_MAX_VELOCITY                500.0f          // [RPM] 校准速度 
#define DEFAULT_INERTIA                     2.3e-6f         // [Nm*m^2] 转动惯量 
#define DEFAULT_TORQUE_CONSTANT             1.0f            // [Nm/A] 转矩常数 

// default pi & acc
#define DEFAULT_VEL_KP                      0.09f           // 
#define DEFAULT_VEL_KI                      88.0f           // 
#define DEFAULT_POS_KP                      0.5f            // 
#define DEFAULT_TORQUE_RAMP_RATE            5.0f            // [Nm/s]
#define DEFAULT_VELOCITY_RAMP_RATE          1000.0f         // [rad/s^2]
#define DEFAULT_POSITION_RAMP_RATE          30.0f           // [rad/s]
#define DEFAULT_CURRENT_RAMP_RATE           300.0f          // [A/s]

#define OFFSET_LUT_SIZE                     128             // 


void motor_config_init(motor_config_typedef *tconfig);

void set_motor_elec_param(motor_config_typedef *tconfig, float rs, float ld, float lq, float flux);
void set_motor_mech_param(motor_config_typedef *tconfig, float inertia);
void set_current_loop_bandwidth(motor_config_typedef *tconfig, float bandwidth);
void set_velocity_loop_param(motor_config_typedef *tconfig, float kp, float ki);

void flash_user_config_write(motor_config_typedef *tconfig);


#endif
