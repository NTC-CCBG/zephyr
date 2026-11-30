/*
 * Copyright (c) 2025 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_PWM_NCT_PWM_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_PWM_NCT_PWM_H_

#include <zephyr/dt-bindings/dt-util.h>

/*
 * Provides a type to hold PWM configuration flags.
 *
 * The upper 8 bits of pwm_flags_t are reserved for SoC specific flags.
 *    Output open-drain flag    [ 8 ]
 */
#define PWM_NCT_OPEN_DRAIN	BIT(8)

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_PWM_NCT_PWM_H_ */
