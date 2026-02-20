/**
 * @file AppStateMachine.c
 * @author your name (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2026-02-20
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "AppStateMachine.h"
#include "AppTask.h"

typedef struct
{
    // bool hwEmergency;
    bool hwInitReady;
    uint32_t ReadyCnt;              /** \brief Counter for mode change */
    volatile AppMode_e Mode;        /** \brief Current mode */
    // volatile AppMode_e ModeRequest; /** \brief Requested mode */
} AppStateMachine;

AppStateMachine AppState;

void AppStateMachine_Init(void)
{
    AppState.ReadyCnt = 0;
    AppState.hwInitReady = false;
    AppState.Mode = APP_STATE_OFF;
    AppStateMachine_Request(APP_STATE_BOOT);
}

void AppStateMachine_Process(void)
{
    /* State action table */
    switch (AppState.Mode)
    {
    case APP_STATE_OFF:
        break;

    case APP_STATE_BOOT:
        AppStateMachine_ProcessBoot();
        break;

    case APP_STATE_CONFIG:
        AppStateMachine_ProcessConfiguration();
        break;

    case APP_STATE_HW_INITIALIZATION:
        AppStateMachine_ProcessHwInitialization();
        break;

    case APP_STATE_APP_INITIALIZATION:
        AppStateMachine_ProcessApplicationInitialization();
        break;

    case APP_STATE_RUNNING:
        AppStateMachine_ProcessRunning();
        break;

    case APP_STATE_LIMITED_CONFIG:
        AppStateMachine_ProcessLimitedConfiguration();
        break;

    case APP_STATE_ERROR:
        AppStateMachine_ProcessError();
        break;

    case APP_STATE_SHUTDOWN:
        AppStateMachine_ProcessShutdown();
        break;

    default:
        break;
    }
}

void AppStateMachine_Request(AppMode_e request)
{
    if (request == AppState.Mode)
        return;

    /* State transition table */
    switch (request)
    {
    case APP_STATE_OFF:
        break;

    case APP_STATE_BOOT:
        if (AppState.Mode == APP_STATE_OFF)
        {
            AppState.Mode = APP_STATE_BOOT;
        }
        break;

    case APP_STATE_CONFIG:
        if (AppState.Mode == APP_STATE_BOOT)
        {
            AppState.Mode = APP_STATE_CONFIG;
        }
        break;

    case APP_STATE_HW_INITIALIZATION:
        if (AppState.Mode == APP_STATE_CONFIG)
        {
            AppState.Mode = APP_STATE_HW_INITIALIZATION;
        }
        break;

    case APP_STATE_APP_INITIALIZATION:
        if ((AppState.Mode == APP_STATE_HW_INITIALIZATION) ||
            (AppState.Mode == APP_STATE_LIMITED_CONFIG))
        {
            AppState.Mode = APP_STATE_APP_INITIALIZATION;
        }
        break;

    case APP_STATE_RUNNING:
        if (AppState.Mode == APP_STATE_APP_INITIALIZATION)
        {
            AppState.Mode = APP_STATE_RUNNING;
        }
        break;

    case APP_STATE_LIMITED_CONFIG:
        if ((AppState.Mode == APP_STATE_RUNNING) ||
            (AppState.Mode == APP_STATE_ERROR))
        {
            AppState.Mode = APP_STATE_LIMITED_CONFIG;
        }
        break;

    case APP_STATE_ERROR:
        if ((AppState.Mode == APP_STATE_HW_INITIALIZATION) ||
            (AppState.Mode == APP_STATE_APP_INITIALIZATION) ||
            (AppState.Mode == APP_STATE_RUNNING))
        {
            AppState.Mode = APP_STATE_ERROR;
        }
        break;

    case APP_STATE_SHUTDOWN:
        if ((AppState.Mode == APP_STATE_CONFIG) ||
            (AppState.Mode == APP_STATE_ERROR) ||
            (AppState.Mode == APP_STATE_RUNNING) ||
            (AppState.Mode == APP_STATE_LIMITED_CONFIG))
        {
            AppState.Mode = APP_STATE_SHUTDOWN;
        }
        break;

    default:
        break;
    }
}
