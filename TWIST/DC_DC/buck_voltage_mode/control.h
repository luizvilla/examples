/*
 * Copyright (c) 2026 OWNTECH TECHNOLOGIES
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file control.h
 * @brief The control law of the buck voltage-mode mission.
 *
 * Everything in control.h and control.cpp is plain C++: no OwnTech API,
 * no Zephyr, no hardware. That is what lets OwnStudio run the same code
 * inside the Pulsim simulator (test level L1) and on the Spin board (L2).
 * Keep it that way: read sensors and drive PWM in main.cpp, compute here.
 */
#pragma once

/** Latest sensor values, in volts and amperes, as main.cpp read them. */
struct Measurements {
    float v1_low;
    float i1_low;
    float v2_low;
    float i2_low;
    float v_high;
    float i_high;
};

/** The reference of each leg: the output voltage it regulates, in volts. */
struct References {
    float leg1;
    float leg2;
};

/** The duty cycle of each leg, between 0 and 1. */
struct Duties {
    float leg1;
    float leg2;
};

/** Prepare the control law. period_s is the control task period in seconds. */
void control_init(float period_s);

/** Forget the controller's memory (integral and previous error). */
void control_reset();

/**
 * One control step: called once per control task period while the
 * converter is in power mode.
 *
 * @param r  each leg's reference, in volts
 * @param m  latest measurements
 * @return each leg's duty cycle, between 0 and 1. One PI gives both legs
 *         the same duty; two controllers would give each its own.
 */
Duties control_step(const References &r, const Measurements &m);
