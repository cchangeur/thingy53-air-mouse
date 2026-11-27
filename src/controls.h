/* SPDX-License-Identifier: GPL-3.0-only */

#ifndef THINGY53_CONTROLS_H
#define THINGY53_CONTROLS_H

#include <stdbool.h>
#include <stdint.h>

#include "gyro.h"

enum sw3_action {
	SW3_NONE,
	SW3_LEFT_CLICK,
	SW3_RIGHT_CLICK,
	SW3_PAIR,
};

struct sw3_state {
	uint32_t pressed_since;
	unsigned int motion;
	float pairing_rotation;
	bool pressed;
	bool dragging;
	bool can_click;
	bool pairing_sent;
	bool pairing_blocked;
	bool navigated;
};

enum sw3_action sw3_update(struct sw3_state *state, uint32_t now, bool pressed,
			  bool ready, const struct gyro_motion *motion);

#endif
