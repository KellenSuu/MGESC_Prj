/**
 * @file AppStateMachine.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __APP_STATE_MACHINE_H
#define __APP_STATE_MACHINE_H

#include "main.h"

/** Application modes
 * \note Item order matters
 */
typedef enum
{
    APP_STATE_OFF = 0,               /** \brief Off state  */
    APP_STATE_BOOT,                  /** \brief Boot state  */
    APP_STATE_CONFIG,                /** \brief Configuration state */
    APP_STATE_HW_INITIALIZATION,     /** \brief Hardware initialization */
    APP_STATE_APP_INITIALIZATION,    /** \brief Application initialization */
    APP_STATE_RUNNING,               /** \brief Running state */
    APP_STATE_LIMITED_CONFIG,        /** \brief Configuration state (limited) */
    APP_STATE_ERROR,                 /** \brief Error state  */
    APP_STATE_SHUTDOWN,              /** \brief Shutdown state  */
} AppMode_e;

void AppStateMachine_Init(void);                                /** \brief Initialize the APP state machine */
void AppStateMachine_Process(void);                             /** \brief Process the mode change */
void AppStateMachine_Request(AppMode_e request);                /** \brief Request a new mode */

void AppStateMachine_ProcessBoot(void);                         /** \brief Process Boot state task  */
void AppStateMachine_ProcessConfiguration(void);                /** \brief Process Configuration state task  */
void AppStateMachine_ProcessHwInitialization(void);             /** \brief Process HwInitialization state task  */
void AppStateMachine_ProcessApplicationInitialization(void);    /** \brief Process ApplicationInitialization state task  */
void AppStateMachine_ProcessRunning(void);                      /** \brief Process Running state task  */
void AppStateMachine_ProcessLimitedConfiguration(void);         /** \brief Process LimitedConfiguration state task  */
void AppStateMachine_ProcessError(void);                        /** \brief Process Error state task  */
void AppStateMachine_ProcessShutdown(void);                     /** \brief Process Shutdown state task  */

#endif /* __APP_STATE_MACHINE_H */
