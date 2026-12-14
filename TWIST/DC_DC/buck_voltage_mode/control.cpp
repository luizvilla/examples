/*
 * Copyright (c) 2026 OWNTECH TECHNOLOGIES
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file control.cpp
 * @brief PI voltage control of the Twist buck, hardware-free (see control.h).
 */
#include "control.h"
#include "pid.h"

/* PI coefficients for an 8.6 ms step response (from the original example). */
static const float kp = 0.000215F;
static const float Ti = 7.5175e-5F;
static const float Td = 0.0F;
static const float N = 0.0F;
static const float lower_bound = 0.0F;
static const float upper_bound = 0.9F;   /* as the open loop: a high side cannot stay on at 100 % */

static Pid pid;

void control_init(float period_s)
{
    PidParams params(period_s, kp, Ti, Td, N, lower_bound, upper_bound);
    pid.init(params);
}

void control_reset()
{
    pid.reset();
}

Duties control_step(const References &r, const Measurements &m)
{
    /* Regulate the low-side voltage of leg 1; both legs get the same duty. */
    const float duty = pid.calculateWithReturn(r.leg1, m.v1_low);
    return {duty, duty};
}
