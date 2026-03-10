/**
 * @file AppTask.c
 * @author your name (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2026-02-20
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "AppTask.h"
#include "AppStateMachine.h"
#include "AppInterface.h"

static void SoftTimer1_Callback(void *user_data);
static void SoftTimer2_Callback(void *user_data);
static void Key_Event_Callback(uint8_t id, KEY_EVENT event);

static struct BSP_TIMER soft_timer1;
static struct BSP_TIMER soft_timer2;

mgesc_state_e MgescState = MGESC_STATE_OFF;
mgesc_state_e MgescStatePrev = MGESC_STATE_OFF;

uint8_t PR_state = 0xFF;

uint16_t adc_regular_raw_temp[8];
uint8_t ret = 0;
int raw = 0;

extern mgesc_motor_typedef mgesc;
uint32_t adc_regular_buffer[ADC_REGULAR_BUFFER_SIZE] = {0.0f};

uint8_t can_TxData[8] = {0};

void AppStateMachine_ProcessBoot(void)
{
    AppStateMachine_Request(APP_STATE_CONFIG);
}

void AppStateMachine_ProcessConfiguration(void)
{
    mgesc_motor_init();

    AppStateMachine_Request(APP_STATE_HW_INITIALIZATION);
}

void AppStateMachine_ProcessHwInitialization(void)
{
    MgescState = mgesc_state_get();

    if (MgescState != MGESC_STATE_INIT)
    {
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
        HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
        HAL_Delay(1);
        HAL_ADCEx_InjectedStart_IT(&hadc2);
        HAL_ADCEx_InjectedStart_IT(&hadc1);
        HAL_Delay(1);
        HAL_ADCEx_MultiModeStart_DMA(&hadc1, (uint32_t *)adc_regular_buffer, ADC_REGULAR_BUFFER_SIZE);
        HAL_Delay(1);

        HAL_TIM_Base_Start_IT(&htim6); // ADC regular trigger conversion source  4kHz

        // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); // 开启编码器模式
        // HAL_TIM_Base_Start_IT(&htim3);                  // 开启编码器的中断

        __HAL_SPI_ENABLE(&hspi3); // LCD
        __HAL_SPI_ENABLE(&hspi1); // ENCODER

        HAL_TIM_Base_Start(&htim4); // LCD_BLK  1kHz
        TIM_CCxChannelCmd(TIM4, TIM_CHANNEL_2, TIM_CCx_ENABLE);

        LCD_Init();
        LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);
        LCD_BLK_Set(500);



        mgesc_state_set(&mgesc, MGESC_STATE_INIT);
    }

    if (MgescState >= MGESC_STATE_FAULT_NOW)
    {
        AppStateMachine_Request(APP_STATE_ERROR);
    }
    else if (MgescState > MGESC_STATE_INIT)
    {
        AppStateMachine_Request(APP_STATE_APP_INITIALIZATION);
    }
}

void AppStateMachine_ProcessApplicationInitialization(void)
{
    float show_values[5] = {0.0f};
    
    show_values[0] = mgesc.config.motor_rs;
    show_values[1] = mgesc.config.motor_ld;
    show_values[2] = mgesc.config.motor_lq;
    show_values[3] = mgesc.config.motor_flux_linkage;
    show_values[4] = mgesc.config.inertia * 1000.0f;
    
    display(); // UI display
    display_update(show_values);

    BSP_LED_Init(&led1, Led1_SetLevel);
    BSP_LED_Init(&led2, Led2_SetLevel);
    BSP_LED_Init(&led3, Led3_SetLevel);

    BSP_Key_Init(&key1, 1, Key1_GetLevel, KEY_PRESS_LOW);
    BSP_Key_Register(&key1, KEY_CLICK, Key_Event_Callback);
    BSP_Key_Start(&key1);

    BSP_Key_Init(&key2, 2, Key2_GetLevel, KEY_PRESS_LOW);
    BSP_Key_Register(&key2, KEY_CLICK, Key_Event_Callback);
    BSP_Key_Start(&key2);

    BSP_Key_Init(&key3, 3, Key3_GetLevel, KEY_PRESS_LOW);
    BSP_Key_Register(&key3, KEY_CLICK, Key_Event_Callback);
    BSP_Key_Start(&key3);

    BSP_Key_Init(&key4, 4, Key4_GetLevel, KEY_PRESS_LOW);
    BSP_Key_Register(&key4, KEY_CLICK, Key_Event_Callback);
    BSP_Key_Start(&key4);

    BSP_Timer_Init(&soft_timer1,
                   SoftTimer1_Callback,
                   1,
                   TIMER_RUN_FOREVER,
                   TIMER_TYPE_SOFTWARE);
    BSP_Timer_Start(&soft_timer1);

    BSP_Timer_Init(&soft_timer2,
                   SoftTimer2_Callback,
                   1,
                   TIMER_RUN_FOREVER,
                   TIMER_TYPE_SOFTWARE);
    BSP_Timer_Start(&soft_timer2);

    mgesc.controller.open_loop_power_q = 3.0f;   //debug

    AppStateMachine_Request(APP_STATE_RUNNING);
}

void AppStateMachine_ProcessRunning(void)
{
    BSP_Timer_SoftTimerTask(); // per 1ms enter callback function

    // vofa_send_data(0, ADC_RAW_IA_GET());
    // vofa_send_data(1, ADC_RAW_IB_GET());
    // vofa_send_data(2, ADC_RAW_IC_GET());
    // vofa_send_data(3, ADC_RAW_VBUS_GET());
    // vofa_sendframetail();
}

void AppStateMachine_ProcessLimitedConfiguration(void)
{
}

void AppStateMachine_ProcessError(void)
{
}

void AppStateMachine_ProcessShutdown(void)
{
}

float speed = 0.0f;
uint16_t CurrentPR = 0;
int ret1 = 0;
/**
 * @brief
 * @param user_data
 */
static void SoftTimer1_Callback(void *user_data)
{
    CurrentPR = adc_regular_raw_temp[0] = ADC2_RAW_RP_GET();
    adc_regular_raw_temp[1] = ADC2_RAW_VA_GET();
    adc_regular_raw_temp[2] = ADC2_RAW_VC_GET();
    adc_regular_raw_temp[3] = ADC2_RAW_NTC2_GET();

    adc_regular_raw_temp[4] = ADC1_RAW_VREF_GET();
    adc_regular_raw_temp[5] = ADC1_RAW_VB_GET();
    adc_regular_raw_temp[6] = ADC1_RAW_NTC3_GET();
    adc_regular_raw_temp[7] = ADC1_RAW_NTC1_GET();

    // ret1 = mt6816_read(&raw);
    // vofa_send_data(0, raw);
    // vofa_send_data(0, mgesc.encoder.mech_pos);
    // vofa_send_data(1, mgesc.encoder.mech_rad);
    // vofa_send_data(2, mgesc.encoder.mech_rpm);
    // vofa_send_data(3, mgesc.encoder.mech_vel);
    // vofa_sendframetail();

    // RGB_LoopColor(6000);

    MgescState = mgesc_state_get();

    if (MgescState == MGESC_STATE_RUNNING)
    {
        if (CurrentPR <= 300)
        {
            PR_state = 0;
            mgesc_control_mode_set(&mgesc, CONTROL_MODE_IDLE, 0.0f);
        }
        else if (CurrentPR >= 500)
        {
            if (PR_state > 0)
            {
                return;
            }
            speed = (CurrentPR - 500) / (4095.0f - 500.0f) * 3000.0f;
            mgesc_control_mode_set(&mgesc, CONTROL_MODE_CURRENT_OPENLOOP, speed);

            // mgesc_control_mode_set(&mgesc, CONTROL_MODE_VELOCITY_RAMP, can_fbmsg.target_current);

            // can_fbmsg.angle = mgesc.controller.open_loop_position;
            // can_fbmsg.rpm = mgesc.controller.open_loop_velocity;
            // can_fbmsg.current = mgesc.controller.open_loop_power_q;
            // can_fbmsg.fault_code = mgesc.mgesc_state;
        }
        else
        {
            // NULL
        }
    }
}

/**
 * @brief
 * @param user_data
 */
static void SoftTimer2_Callback(void *user_data)
{
    BSP_Key_Handler(1);
    BSP_LED_Process(1);

    MgescState = mgesc_state_get();

    if (MgescState != MgescStatePrev)
    {
        MgescStatePrev = MgescState;

        switch (MgescState)
        {
        case MGESC_STATE_OFF:
            break;

        case MGESC_STATE_INIT:
            // RGB_WHITE(1);
            BSP_LED_Ctrl(&led1, 500, 500, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led2, 0, 500, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led3, 500, 500, LED_HOLD_STATE);
            break;

        case MGESC_STATE_DETECTING:
            // RGB_BLUE(1);
            BSP_LED_Ctrl(&led1, 0, 500, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led2, 500, 500, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led3, 500, 500, LED_HOLD_STATE);
            break;

        case MGESC_STATE_START:
            break;

        case MGESC_STATE_RUNNING:
            // RGB_GREEN(1);
            BSP_LED_Ctrl(&led1, 500, 0, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led2, 0, 500, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led3, 500, 500, LED_HOLD_STATE);
            break;

        case MGESC_STATE_STOP:
            // RGB_Init(1);
            BSP_LED_Ctrl(&led1, 0, 500, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led2, 0, 500, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led3, 500, 500, LED_HOLD_STATE);
            break;

        case MGESC_STATE_FAULT_NOW:
            break;

        case MGESC_STATE_ERROR:
            // RGB_RED(1);
            BSP_LED_Ctrl(&led1, 500, 0, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led2, 500, 0, LED_HOLD_STATE);
            BSP_LED_Ctrl(&led3, 500, 0, LED_HOLD_STATE);
            break;

        default:
            break;
        }
    }
}

/**
 * @brief
 * @param id
 * @param event
 */
static void Key_Event_Callback(uint8_t id, KEY_EVENT event)
{
    int res = 0;

    switch (id)
    {
    case 1:
        if (event == KEY_CLICK)
        {
            if (MgescState == MGESC_STATE_STOP)
            {
                res = mgesc_state_set(&mgesc, MGESC_STATE_START);
            }
            else if (MgescState == MGESC_STATE_RUNNING)
            {
                res = mgesc_state_set(&mgesc, MGESC_STATE_STOP);
            }
            else if (MgescState == MGESC_STATE_OFF)
            {
                res = mgesc_state_set(&mgesc, MGESC_STATE_START);
            }
        }
        break;

    case 2:
        if (event == KEY_CLICK)
        {
            res = mgesc_state_set(&mgesc, MGESC_STATE_DETECTING);
        }
        break;

    case 3:
        if (event == KEY_CLICK)
        {
        }
        break;

    case 4:
        if (event == KEY_CLICK)
        {
        }
        break;

    default:
        break;
    }

    if (res != 0)
    {
    }
}
