/*
 * Copyright (c) 2026 OwnTech.
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file sensors_objects.h
 * @brief The calibration over ThingSet and the open-loop duty (sensors_objects.cpp).
 */

#pragma once

#include <arm_math.h>

/* Duty cycle of mode 2 (open loop), written as Converter/wDuty */
extern float32_t open_loop_duty;

/* The largest duty mode 2 applies: a wrong write cannot drive the legs to full on */
#define OPEN_LOOP_DUTY_MAX 0.9f

/* Reads what each sensor's conversion uses since boot: call after the sensors are enabled */
void sensors_objects_init();
