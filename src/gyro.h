/* SPDX-License-Identifier: GPL-3.0-only */

#ifndef THINGY53_GYRO_H
#define THINGY53_GYRO_H

#include <stdbool.h>
#include <stdint.h>

enum gyro_navigation {
	GYRO_NAV_NONE,
	GYRO_NAV_BACK,
	GYRO_NAV_FORWARD,
};

struct gyro_motion {
	int8_t dx;
	int8_t dy;
	enum gyro_navigation navigation;
	float rotation_radians;
	bool rotation_valid;
};

int gyro_init(void);
void gyro_clear_motion(void);
int gyro_read_motion(float seconds, bool navigation_enabled, struct gyro_motion *motion);

#endif
