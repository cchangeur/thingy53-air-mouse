/* SPDX-License-Identifier: GPL-3.0-only */

#include <stdlib.h>

#include "controls.h"

#define RIGHT_CLICK_MS 1000
#define PAIRING_MS 10000
#define PAIRING_ROTATION_LIMIT 0.14f /* About 8 degrees of cumulative rotation. */
#define DRAG_START_COUNTS 8

enum sw3_action sw3_update(struct sw3_state *state, uint32_t now, bool pressed,
			  bool ready, const struct gyro_motion *motion)
{
	if (pressed && !state->pressed) {
		*state = (struct sw3_state) {
			.pressed_since = now,
			.pressed = true,
			.can_click = ready,
		};
	}
	if (!state->pressed) {
		return SW3_NONE;
	}

	uint32_t held_ms = now - state->pressed_since;
	state->can_click &= ready;
	state->navigated |= motion->navigation != GYRO_NAV_NONE;
	state->pairing_rotation += motion->rotation_radians;
	state->pairing_blocked |= !motion->rotation_valid ||
				  state->pairing_rotation >= PAIRING_ROTATION_LIMIT;
	bool waiting = !state->dragging && !state->pairing_sent && !state->navigated;

	if (!pressed) {
		enum sw3_action action = SW3_NONE;

		if (waiting) {
			if (held_ms >= PAIRING_MS) {
				action = state->pairing_blocked ? SW3_NONE : SW3_PAIR;
			} else if (state->can_click) {
				action = held_ms >= RIGHT_CLICK_MS ? SW3_RIGHT_CLICK : SW3_LEFT_CLICK;
			}
		}
		*state = (struct sw3_state) {0};
		return action;
	}
	if (!waiting) {
		return SW3_NONE;
	}
	if (state->can_click) {
		unsigned int cursor_motion = abs(motion->dx) + abs(motion->dy);

		if (cursor_motion) {
			state->motion += cursor_motion;
		} else if (state->motion) {
			state->motion--;
		}
		state->dragging = state->motion >= DRAG_START_COUNTS;
	}
	if (held_ms >= PAIRING_MS && !state->pairing_blocked && !state->dragging) {
		state->pairing_sent = true;
		return SW3_PAIR;
	}
	return SW3_NONE;
}
