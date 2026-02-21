/**
 * @file observer.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __OBSERVER_H
#define __OBSERVER_H

#include "main.h"
#include "mgesc_state.h"

void scvm_observer_init(mgesc_motor_typedef *tmgesc);
void scvm_observer_updata(mgesc_motor_typedef *tmgesc);

void flux_observer_init(mgesc_motor_typedef *tmgesc);
void flux_observer_updata(mgesc_motor_typedef *tmgesc);

#endif /* __OBSERVER_H */
