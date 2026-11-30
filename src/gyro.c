/* SPDX-License-Identifier: GPL-3.0-only */

#include <errno.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "gyro.h"

LOG_MODULE_REGISTER(air_mouse_gyro);

#define CALIBRATION_SAMPLES 40
#define STATIONARY_RATE 0.12f
#define DEAD_ZONE (CONFIG_AIR_MOUSE_DEAD_ZONE_MRAD_S / 1000.0f)
#define PRECISION_FILTER_WEIGHT 0.30f
#define FAST_FILTER_WEIGHT 0.75f
#define PRECISION_RATE 0.20f
#define FAST_RATE 1.80f
#define PRECISION_COUNTS_PER_RADIAN 450.0f
#define FAST_COUNTS_PER_RADIAN 1400.0f
#define RAD_PER_DEGREE 0.017453293f
#define ROTATION_NOISE_RATE (1.0f * RAD_PER_DEGREE)
#define TILT_TRIGGER (15.0f * RAD_PER_DEGREE)
#define TILT_REARM (7.0f * RAD_PER_DEGREE)
#define TILT_MOVEMENT (6.0f * RAD_PER_DEGREE)
#define TILT_CONFIRM_SEC 0.075f
#define TILT_FILTER_WEIGHT 0.30f

static const struct device *const imu = DEVICE_DT_GET(DT_NODELABEL(bmi270));
static unsigned int calibration_samples;

struct gyro_axis {
	float sum;
	float bias;
	float filtered;
	float fraction;
};

static struct gyro_axis axes[2];
static float side_tilt_sum;
static float side_tilt_bias;

struct tilt_state {
	float origin;
	float filtered;
	float time_over_threshold;
	int candidate;
	bool active;
	bool latched;
};

static struct tilt_state tilt;

int gyro_init(void)
{
	const struct sensor_value odr = { .val1 = 100 };
	/* This BMI270 driver expects full scales in whole g and degrees per second. */
	const struct sensor_value accel_range = { .val1 = 2 };
	const struct sensor_value gyro_range = { .val1 = 500 };
	int err;

	if (!device_is_ready(imu)) {
		return -ENODEV;
	}

	err = sensor_attr_set(imu, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_FULL_SCALE, &accel_range);
	if (err == 0) {
		/* Setting the output data rate powers on the accelerometer. */
		err = sensor_attr_set(imu, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY,
				      &odr);
	}
	if (err == 0) {
		err = sensor_attr_set(imu, SENSOR_CHAN_GYRO_XYZ, SENSOR_ATTR_FULL_SCALE,
				      &gyro_range);
	}
	if (err == 0) {
		err = sensor_attr_set(imu, SENSOR_CHAN_GYRO_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY,
				      &odr);
	}

	return err;
}

void gyro_clear_motion(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(axes); i++) {
		axes[i].filtered = 0.0f;
		axes[i].fraction = 0.0f;
	}
}

static void calibrate(const float rates[2], float side_tilt_rate)
{
	if (fabsf(rates[0]) > STATIONARY_RATE || fabsf(rates[1]) > STATIONARY_RATE ||
	    fabsf(side_tilt_rate) > STATIONARY_RATE) {
		calibration_samples = 0;
		side_tilt_sum = 0.0f;
		axes[0].sum = 0.0f;
		axes[1].sum = 0.0f;
		return;
	}

	for (size_t i = 0; i < ARRAY_SIZE(axes); i++) {
		axes[i].sum += rates[i];
	}
	side_tilt_sum += side_tilt_rate;
	calibration_samples++;

	if (calibration_samples == CALIBRATION_SAMPLES) {
		for (size_t i = 0; i < ARRAY_SIZE(axes); i++) {
			axes[i].bias = axes[i].sum / CALIBRATION_SAMPLES;
		}
		side_tilt_bias = side_tilt_sum / CALIBRATION_SAMPLES;
		LOG_INF("Gyroscope calibrated");
	}
}

static int8_t axis_counts(struct gyro_axis *axis, float scale)
{
	axis->fraction = CLAMP(axis->fraction + axis->filtered * scale, -127.0f, 127.0f);
	int whole = (int)axis->fraction;

	axis->fraction -= whole;
	return (int8_t)whole;
}

static float cursor_speed_ramp(float speed)
{
	float ramp = CLAMP((speed - PRECISION_RATE) / (FAST_RATE - PRECISION_RATE), 0.0f, 1.0f);

	return ramp * ramp * (3.0f - 2.0f * ramp);
}

static bool read_roll(float *roll)
{
	struct sensor_value accel[3];

	if (sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel) < 0) {
		return false;
	}
	float x = sensor_value_to_float(&accel[0]);
	float y = sensor_value_to_float(&accel[1]);
	float z = sensor_value_to_float(&accel[2]);
	float gravity_squared = x * x + y * y + z * z;

	if (z > -3.0f || gravity_squared < 7.8f * 7.8f || gravity_squared > 11.8f * 11.8f) {
		return false;
	}
	/* With SW3 up and USB-C forward, lowering the left edge gives negative Y. */
	*roll = atan2f(-y, -z);
	return true;
}

static bool update_navigation(float seconds, enum gyro_navigation *navigation)
{
	float roll;

	if (!read_roll(&roll)) {
		tilt.time_over_threshold = 0.0f;
		return tilt.latched || fabsf(tilt.filtered - tilt.origin) >= TILT_MOVEMENT;
	}
	if (!tilt.active) {
		tilt.origin = roll;
		tilt.filtered = roll;
		tilt.active = true;
		return false;
	}

	tilt.filtered += TILT_FILTER_WEIGHT * (roll - tilt.filtered);
	float change = tilt.filtered - tilt.origin;
	float angle = fabsf(change);

	if (tilt.latched && angle <= TILT_REARM) {
		tilt.latched = false;
	}
	if (tilt.latched || angle < TILT_TRIGGER) {
		tilt.time_over_threshold = 0.0f;
		return tilt.latched || angle >= TILT_MOVEMENT;
	}

	int direction = change > 0.0f ? 1 : -1;

	if (direction != tilt.candidate) {
		tilt.candidate = direction;
		tilt.time_over_threshold = 0.0f;
	}
	tilt.time_over_threshold += seconds;
	if (tilt.time_over_threshold >= TILT_CONFIRM_SEC) {
		tilt.latched = true;
		*navigation = direction > 0 ? GYRO_NAV_BACK : GYRO_NAV_FORWARD;
	}
	return true;
}

int gyro_read_motion(float seconds, bool navigation_enabled, struct gyro_motion *motion)
{
	struct sensor_value xyz[3];
	int err = sensor_sample_fetch(imu);

	*motion = (struct gyro_motion) {0};
	if (!navigation_enabled) {
		tilt = (struct tilt_state) {0};
	}
	if (err == 0) {
		err = sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, xyz);
	}
	if (err < 0) {
		tilt.time_over_threshold = 0.0f;
		return err;
	}

	/*
	 * SW3 up, USB-C toward the screen: +Z turns the USB-C edge to the right.
	 * Lifting that edge produces negative Y, which moves the cursor up.
	 */
	const float rates[2] = {
		sensor_value_to_float(&xyz[2]),
		sensor_value_to_float(&xyz[1]),
	};

	float side_tilt_rate = sensor_value_to_float(&xyz[0]);
	if (calibration_samples < CALIBRATION_SAMPLES) {
		calibrate(rates, side_tilt_rate);
		return 0;
	}

	float lateral_rate = side_tilt_rate - side_tilt_bias;
	float horizontal_rate = rates[0] - axes[0].bias;
	float vertical_rate = rates[1] - axes[1].bias;
	float cursor_rate_squared = horizontal_rate * horizontal_rate + vertical_rate * vertical_rate;
	float rotation_rate = sqrtf(lateral_rate * lateral_rate + cursor_rate_squared);

	motion->rotation_radians = MAX(0.0f, rotation_rate - ROTATION_NOISE_RATE) * seconds;
	motion->rotation_valid = true;

	if (navigation_enabled) {
		bool tilting = update_navigation(seconds, &motion->navigation);
		float other_rate = MAX(fabsf(horizontal_rate), fabsf(vertical_rate));

		/* Suppress pointer motion early enough to keep a tilt from starting a drag. */
		if (tilting ||
		    (fabsf(lateral_rate) > 0.04f && fabsf(lateral_rate) >= 1.2f * other_rate)) {
			gyro_clear_motion();
			return 0;
		}
	}

	float previous_x = axes[0].filtered;
	float previous_y = axes[1].filtered;
	float previous_rate_squared = previous_x * previous_x + previous_y * previous_y;

	/* Keep the filter responsive when a fast gesture comes to a stop. */
	float filter_speed = sqrtf(MAX(cursor_rate_squared, previous_rate_squared));
	float weight = PRECISION_FILTER_WEIGHT + (FAST_FILTER_WEIGHT - PRECISION_FILTER_WEIGHT) *
						 cursor_speed_ramp(filter_speed);
	axes[0].filtered += weight * (horizontal_rate - previous_x);
	axes[1].filtered += weight * (vertical_rate - previous_y);

	float x = axes[0].filtered;
	float y = axes[1].filtered;
	float speed = sqrtf(x * x + y * y);
	if (speed <= DEAD_ZONE) {
		axes[0].fraction = 0.0f;
		axes[1].fraction = 0.0f;
		return 0;
	}

	/* Apply the same dead zone and gain to both axes to preserve diagonals. */
	float gain = PRECISION_COUNTS_PER_RADIAN + (FAST_COUNTS_PER_RADIAN -
						   PRECISION_COUNTS_PER_RADIAN) *
						  cursor_speed_ramp(speed);
	float scale = (1.0f - DEAD_ZONE / speed) * gain * seconds;

	motion->dx = axis_counts(&axes[0], scale);
	motion->dy = axis_counts(&axes[1], scale);
	return 0;
}
