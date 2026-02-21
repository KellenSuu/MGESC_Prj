/**
 * @file mgesc_state.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-17
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __MGESC_STATE_H
#define __MGESC_STATE_H

#include "main.h"
#include "tim.h"

/****************** typedef enum ******************/
typedef enum
{
	MGESC_STATE_OFF = 0,				// 
	MGESC_STATE_INIT,					// 
	MGESC_STATE_DETECTING,				// 
	MGESC_STATE_START,					// 
	MGESC_STATE_RUNNING,				// 
	MGESC_STATE_STOP,					// 
	MGESC_STATE_FAULT_NOW,				// 
	MGESC_STATE_ERROR,					// 
} mgesc_state_e;

typedef enum
{
	CALIBRATE_STATE_OFF = 0,            //
	CALIBRATE_STATE_START,              // 
	CALIBRATE_STATE_ADC_OFFSET,         //
	CALIBRATE_STATE_RESISTANCE,			// 
	CALIBRATE_STATE_INDUCTANCE,			// 
	CALIBRATE_STATE_FLUX_LINKAGE,		// 
	CALIBRATE_STATE_INERTIA,			// 
    CALIBRATE_STATE_ENCODER,            // 
	CALIBRATE_STATE_HALL_SENSOR,        // 
	CALIBRATE_STATE_COGGING_EFFECT,		// 
	CALIBRATE_STATE_DONE,				// 
	CALIBRATE_STATE_ERROR,				// 
} motor_calibration_state_e;

typedef enum
{
	SENSORED_TYPE_HALL,					// 
	SENSORED_TYPE_INCREMENTAL_ENCODER,	// 
	SENSORED_TYPE_ABSOLUTE_ENCODER,		// 
	SENSORED_TYPE_MT6816,				// 
} motor_sensored_type_e;

typedef enum
{
	SENSORLESS_TYPE_SCVM,				// 
	SENSORLESS_TYPE_FLUX,				// 
} motor_sensorless_type_e;

typedef enum
{
	SENSOR_MODE_OPENLOOP,				// 
	SENSOR_MODE_SENSORED,				// 
	SENSOR_MODE_SENSORLESS,				// 
} motor_sensor_mode_e;

typedef enum
{
	CONTROL_MODE_IDLE = 0,				// 
	CONTROL_MODE_VOLTAGE_OPENLOOP,		// 
	CONTROL_MODE_CURRENT_OPENLOOP,		// 
	CONTROL_MODE_CURRENT,				// 
	CONTROL_MODE_TORQUE,				// 
	CONTROL_MODE_VELOCITY,				// 
	CONTROL_MODE_VELOCITY_RAMP,			// 
	CONTROL_MODE_POS,					// 
	CONTROL_MODE_POS_RAMP,				// 
} motor_control_mode_e;

/****************** typedef struct ******************/
typedef struct
{
	float adc_raw[5];

    float ia, ib, ic, ibus;      	// [A] Real-time phase currents and bus current
    float va, vb, vc, vbus;      	// [V] Real-time phase voltages and bus voltage
    float va_filter, vb_filter;  	// [V] Filtered phase voltages
    float vc_filter, vbus_filter;	// [V] Filtered phase/bus voltages

    float mech_pos, mech_vel;    	// [rad, rad/s] Mechanical position and velocity
    float elec_pos, elec_vel;    	// [rad, rad/s] Electrical position and velocity

    float phase, phase_vel;     	// [rad, rad/s] Current control angle and its velocity
    float phase_sin, phase_cos; 	// [-] Sine and cosine of the control angle

    float id_ref, iq_ref;       	// [A] D/Q axis target current references
    float i_alpha, i_beta;      	// [A] Currents in stationary alpha-beta frame
    float i_abs;                	// [A] Current vector magnitude
    float i_abs_filter;         	// [A] Filtered current vector magnitude
    float id, iq;               	// [A] Currents in rotating d-q frame
    float id_filter, iq_filter; 	// [A] Filtered d-q axis currents
	
    float delta_id, delta_iq;   	// [A] Current errors (Reference - Feedback)
	float vd_prop, vq_prop;			// 
    float vd_int, vq_int;        	// [V] Integral terms of D/Q axis current PIs
    float vd, vq;                	// [V] Control outputs in d-q frame
    float v_alpha, v_beta;       	// [V] Control outputs in alpha-beta frame
    uint32_t dtc_a, dtc_b, dtc_c;	// [counts] PWM duty cycle counts for 3 phases
    uint32_t svm_sector;         	// [-] Current sector in Space Vector Modulation
} motor_foc_calc_typedef;

typedef struct
{
    float flux_kp;              	// Flux observer proportional gain
    float flux_ki;              	// Flux observer integral gain
    float pll_kp;               	// PLL proportional gain for angle tracking
    float pll_ki;               	// PLL integral gain for angle tracking
    float pll_int;              	// [rad] PLL integral state (internal)
    float pll_theta;            	// [rad] Estimated angle from PLL
    float flux_max;                 // 
    float flux_min;                 // 

    float Ialpha_filter;        	// [A] Filtered alpha-axis current
    float Ibeta_filter;         	// [A] Filtered beta-axis current
    float Ualpha_integral;      	// Alpha-axis voltage integration (Stator Flux)
    float Ubeta_integral;       	// Beta-axis voltage integration (Stator Flux)
    float Err_alpha;            	// Alpha-axis estimation error
    float Err_beta;             	// Beta-axis estimation error
    float PhiVoltA, PhiVoltB;       // [Wb] α-β Volt φ
    float PhiVoltA_integral, PhiVoltB_integral;
    float PhiActiveA, PhiActiveB;   // [Wb] α-β Active φ
    float theta;                	// [rad] Final estimated rotor electrical position

    float estimate_elec_vel;    	// [rad/s] Estimated electrical velocity
    float estimate_mech_vel;    	// [rad/s] Estimated mechanical velocity

} motor_flux_observer_typedef;

typedef struct
{
    float Ialpha_filter;        	// [A] Filtered alpha-axis stator current
    float Ibeta_filter;         	// [A] Filtered beta-axis stator current

    float lambda;               	// Observer gain or convergence factor
    float alpha_a;              	// Discretized model coefficient A
    float alpha_b;              	// Discretized model coefficient B
    float alpha_lpf;            	// Low-pass filter coefficient for EMF

    float emf_d;                	// [V] Estimated back-EMF in D-axis (ideally zero)
    float emf_q;                	// [V] Estimated back-EMF in Q-axis

    float omega;                	// [rad/s] Raw estimated angular frequency
    float theta;                	// [rad] Estimated electrical angle
    float estimate_elec_vel;    	// [rad/s] Filtered electrical velocity
    float estimate_mech_vel;    	// [rad/s] Filtered mechanical velocity
} motor_scvm_observer_typedef;

typedef struct
{
	// input reference value
	float input_torque;
	float input_velocity;
	float input_position;
	float input_current;

	// actual set value
	float setpoint_velocity;
	float setpoint_position;
	float setpoint_torque;
	float setpoint_current;

	float open_loop_power_d;
	float open_loop_power_q;
	float open_loop_position;
	float open_loop_velocity;
	// PI variable
	float delta_vel;				// velocity difference value
	float vel_prop;					// velocity proportion value
	float vel_int;					// velocity intergral value

	float out_iq_ref;
} motor_controller_typedef;

typedef struct
{
	int raw;
	int turns;						// Accumulated full revolutions
	int cnt;
	int cnt_prev[5];
	float delta_cnt;				// last difference value
	float elec_rad;					// [rad]
	float elec_vel; 				// [rad/s]
	float mech_rad;					// [rad]
	float mech_vel; 				// [rad/s]
	float mech_rpm; 				// [r/min]
	float mech_pos;					// [rad]
} motor_encoder_typedef;	

typedef struct
{
    motor_sensored_type_e sensored_type;
    motor_sensorless_type_e sensorless_type;
	motor_sensor_mode_e sensor_mode;
	motor_control_mode_e control_mode;

	int current_sample_dir; 		// WARNING: errors can cause current takeoff
	int motor_spin_dir;				// motor_spin_dir or encoder_dir
	int encoder_dir;				// WARNING: errors can cause velocity takeoff
	int encoder_offset;				// 编码器偏移量
	int16_t adc_offsets[4]; 		// 相电流偏移量
	uint32_t encoder_cpr;			// 编码器分辨率
	float cpr_to_rad;				// 编码器分辨率转弧度

	int motor_pole_pairs;	   		// 极对数
    float motor_pole_pairs_inv;     // 1/极对数 (加快计算)
	float motor_rs;			   		// [Ohm] Stator resistance 相电阻
	float motor_ld;			   		// [H] D-axis inductance D轴电感
	float motor_lq;			   		// [H] Q-axis inductance Q轴电感
	float motor_lq_diff_ld;	   		// [H] Lq - Ld
	float motor_flux_linkage;  		// [Wb] 磁链 Motor permanent magnet flux linkage
    float motor_flux_linkage_inv;   // 1/磁链 (加快计算)

	float max_duty_cycle;	   		// 占空比限制
	float calibrate_frequency; 		// [Hz] 校准频率 
	float calibrate_current;   		// [A] 校准电流 
	float current_limit;	   		// [A] 最大电流 
	float velocity_limit;	   		// [rad/s] 最大速度 
	float inertia;			   		// [Nm^2] 转动惯量 
	float torque_constant;	   		// [Nm/A] 扭矩常数 

	// protection
	float vbus_limit;				// 
	float ibus_limit;				// 

	// accelerates
	float current_ramp_rate;		// 
	float velocity_ramp_rate;		// 
	float position_ramp_rate;		// 
	float torque_ramp_rate;			// 

	// PI loop control parameter
	float id_kp;
	float id_ki;
	float iq_kp;
	float iq_ki;
	float velocity_kp;
	float velocity_ki;
	float position_kp;

	uint16_t flash_write_cnt;
	uint32_t config_secret_key;		// 
	uint32_t crc_check;				// 必须放在最后
} motor_config_typedef;				// User config typedef

typedef struct
{
	mgesc_state_e 				mgesc_state;
	motor_calibration_state_e 	calib_state;

	motor_scvm_observer_typedef obs_scvm;
	motor_flux_observer_typedef obs_flux;
	motor_encoder_typedef 		encoder;
	motor_foc_calc_typedef 		foc;
	motor_controller_typedef 	controller;
	motor_config_typedef 		config;

	uint32_t state_init_cnt;

} mgesc_motor_typedef;

#endif
