/* SPDX-License-Identifier: GPL-3.0-only */

#include <errno.h>

#include <bluetooth/services/hids.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/services/bas.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/drivers/fuel_gauge.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/atomic.h>

#include "controls.h"
#include "gyro.h"

LOG_MODULE_REGISTER(air_mouse);

#define REPORT_ID 1
#define REPORT_SIZE 3
#define POLL_MS 15
#define DEBOUNCE_MS 25
#define SW2_PAIRING_MS 3000
#define RECONNECT_GRACE_MS 10000
#define MOUSE_LEFT BIT(0)
#define MOUSE_RIGHT BIT(1)
#define MOUSE_BACK BIT(3)
#define MOUSE_FORWARD BIT(4)
#define BATTERY_SAMPLE_MS 30000
#define BATTERY_LOW_PERCENT 20
#define BATTERY_RECOVERED_PERCENT 25
#define BATTERY_LED_PERIOD_MS 4000
#define BATTERY_LED_PULSE_MS 180
#define LED_PWM_PERIOD_NS PWM_KHZ(1)
#define LED_MIN_DUTY_PERMILLE 10
#define LED_DEFAULT_DUTY_PERMILLE 20
#define LED_MAX_DUTY_PERMILLE 60
#define LIGHT_SAMPLE_MS 1000
#define LIGHT_SETTLE_MS 350
#define LIGHT_DARK_COUNTS 8
#define LIGHT_BRIGHT_COUNTS 300
#define LIGHT_SAMPLE_IDLE (-1)

BT_HIDS_DEF(mouse_hid, REPORT_SIZE);
K_TIMER_DEFINE(poll_timer, NULL, NULL);
K_THREAD_STACK_DEFINE(light_work_stack, 1024);

static const struct gpio_dt_spec click_button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct gpio_dt_spec pairing_button = GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios);
static const struct device *const fuel_gauge = DEVICE_DT_GET(DT_NODELABEL(fuel_gauge));
static const struct device *const light_sensor = DEVICE_DT_GET(DT_NODELABEL(bh1749));
static const struct pwm_dt_spec leds[] = {
	PWM_DT_SPEC_GET(DT_ALIAS(pwm_led0)),
	PWM_DT_SPEC_GET(DT_ALIAS(pwm_led1)),
	PWM_DT_SPEC_GET(DT_ALIAS(pwm_led2)),
};

enum led_color {
	LED_OFF = 0,
	LED_RED = BIT(0),
	LED_GREEN = BIT(1),
	LED_BLUE = BIT(2),
	LED_AMBER = LED_RED | LED_GREEN,
	LED_PURPLE = LED_RED | LED_BLUE,
};

static bool led_ready;
static enum led_color led_color;
static uint32_t led_color_since;
static atomic_t led_duty = ATOMIC_INIT(LED_DEFAULT_DUTY_PERMILLE);
static atomic_t light_sample_color = ATOMIC_INIT(LIGHT_SAMPLE_IDLE);
static struct k_work_q light_work_queue;

static atomic_t connected;
static atomic_t bonded;
static atomic_t hid_ready;
static atomic_t boot_protocol;
static atomic_t suspended;
static atomic_t advertise_requested = ATOMIC_INIT(1);
static atomic_t pairing_open;
static atomic_t pairing_manual;
static atomic_t disconnected_at;

static const uint8_t report_map[] = {
	0x05, 0x01, /* Generic Desktop */
	0x09, 0x02, /* Mouse */
	0xa1, 0x01, /* Application collection */
	0x85, REPORT_ID,
	0x09, 0x01, /* Pointer */
	0xa1, 0x00, /* Physical collection */
	0x05, 0x09, /* Buttons */
	0x19, 0x01, 0x29, 0x05, /* Buttons 1 through 5 */
	0x15, 0x00, 0x25, 0x01,
	0x75, 0x01, 0x95, 0x05,
	0x81, 0x02, /* Button bits, absolute */
	0x75, 0x03, 0x95, 0x01,
	0x81, 0x03, /* Three padding bits */
	0x05, 0x01,
	0x09, 0x30, 0x09, 0x31, /* X, Y */
	0x15, 0x81, 0x25, 0x7f, /* -127 to 127 */
	0x75, 0x08, 0x95, 0x02,
	0x81, 0x06, /* Two signed relative axes */
	0xc0, 0xc0,
};

static const struct bt_data advertising_data[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
	BT_DATA_BYTES(BT_DATA_GAP_APPEARANCE, BT_UUID_16_ENCODE(CONFIG_BT_DEVICE_APPEARANCE)),
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, BT_UUID_16_ENCODE(BT_UUID_HIDS_VAL)),
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static void init_led(void)
{
	/* All three channels share PWM0. Keep it resumed while the app owns the LED. */
	int err = pwm_is_ready_dt(&leds[0]) ? pm_device_runtime_get(leds[0].dev) : -ENODEV;

	if (err < 0) {
		LOG_WRN("Status LED unavailable: %d", err);
		return;
	}
	/* A stalled I2C read must not delay the mouse or Bluetooth work. */
	k_work_queue_start(&light_work_queue, light_work_stack,
			   K_THREAD_STACK_SIZEOF(light_work_stack), K_LOWEST_APPLICATION_THREAD_PRIO,
			   NULL);
	led_ready = true;
}

static void set_led(enum led_color color, uint32_t now)
{
	static uint32_t previous_pulse;
	uint32_t duty = atomic_get(&led_duty);
	uint32_t pulse = color == LED_OFF ? 0 : LED_PWM_PERIOD_NS * duty / 1000;

	if (!led_ready || (color == led_color && pulse == previous_pulse)) {
		return;
	}
	for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
		int err = pwm_set_dt(&leds[i], LED_PWM_PERIOD_NS, color & BIT(i) ? pulse : 0);

		if (err < 0) {
			if (previous_pulse != UINT32_MAX) {
				LOG_WRN("Status LED update failed: %d", err);
			}
			previous_pulse = UINT32_MAX;
			led_color_since = now;
			return;
		}
	}
	if (color != led_color) {
		led_color_since = now;
		led_color = color;
	}
	previous_pulse = pulse;
}

static uint32_t measure_led_duty(enum led_color sample_color)
{
	static const enum sensor_channel channels[] = {
		SENSOR_CHAN_RED, SENSOR_CHAN_GREEN, SENSOR_CHAN_BLUE,
	};

	if (!device_is_ready(light_sensor) || sensor_sample_fetch(light_sensor) < 0) {
		return LED_DEFAULT_DUTY_PERMILLE;
	}

	/* Use the lowest channel outside the emitted color to limit LED bleed. */
	int32_t light = LIGHT_BRIGHT_COUNTS;
	for (size_t i = 0; i < ARRAY_SIZE(channels); i++) {
		struct sensor_value value;

		if (sample_color & BIT(i)) {
			continue;
		}
		if (sensor_channel_get(light_sensor, channels[i], &value) < 0) {
			return LED_DEFAULT_DUTY_PERMILLE;
		}
		light = MIN(light, value.val1);
	}
	uint32_t above_dark = MAX(light - LIGHT_DARK_COUNTS, 0);
	uint32_t target = LED_MIN_DUTY_PERMILLE +
			  above_dark * (LED_MAX_DUTY_PERMILLE - LED_MIN_DUTY_PERMILLE) /
				  (LIGHT_BRIGHT_COUNTS - LIGHT_DARK_COUNTS);
	uint32_t duty = atomic_get(&led_duty);

	if (duty > target) {
		duty -= DIV_ROUND_UP(duty - target, 4);
	} else {
		duty += DIV_ROUND_UP(target - duty, 4);
	}
	LOG_DBG("Ambient light: %d counts, LED duty: %u permille", light, duty);
	return duty;
}

static void sample_ambient_light(struct k_work *work)
{
	ARG_UNUSED(work);

	atomic_set(&led_duty, measure_led_duty(atomic_get(&light_sample_color)));
	atomic_set(&light_sample_color, LIGHT_SAMPLE_IDLE);
}

K_WORK_DEFINE(light_work, sample_ambient_light);

static void update_led_brightness(uint32_t now)
{
	static uint32_t last_sample;

	/* Allow a full conversion after the last color change. The sensor shares
	 * the LED's light guide, so measure with the LED off or a single color on.
	 */
	if (!led_ready || now - last_sample < LIGHT_SAMPLE_MS ||
	    now - led_color_since < LIGHT_SETTLE_MS ||
	    led_color == LED_AMBER || led_color == LED_PURPLE ||
	    !atomic_cas(&light_sample_color, LIGHT_SAMPLE_IDLE, led_color)) {
		return;
	}
	last_sample = now;
	if (k_work_submit_to_queue(&light_work_queue, &light_work) < 0) {
		atomic_set(&light_sample_color, LIGHT_SAMPLE_IDLE);
	}
}

static bool update_battery(bool was_low)
{
	static int previous_level = -1;
	union fuel_gauge_prop_val charge;
	int err = device_is_ready(fuel_gauge) ?
		  fuel_gauge_get_prop(fuel_gauge, FUEL_GAUGE_RELATIVE_STATE_OF_CHARGE, &charge) :
		  -ENODEV;

	if (err < 0) {
		LOG_WRN("Battery sample failed: %d", err);
		return was_low;
	}

	uint8_t level = charge.relative_state_of_charge;
	if (level != previous_level) {
		err = bt_bas_set_battery_level(level);
		if (err < 0) {
			LOG_WRN("Battery level notification failed: %d", err);
		} else {
			previous_level = level;
			LOG_INF("Battery level: %u%%", level);
		}
	}

	return level <= BATTERY_LOW_PERCENT || (was_low && level < BATTERY_RECOVERED_PERCENT);
}

static void update_led(uint32_t now, bool failed, bool low_battery)
{
	update_led_brightness(now);
	if (failed || (low_battery && now % BATTERY_LED_PERIOD_MS < BATTERY_LED_PULSE_MS)) {
		set_led(LED_RED, now);
	} else if (atomic_get(&hid_ready)) {
		set_led(LED_GREEN, now);
	} else if (atomic_get(&suspended)) {
		set_led(now % 2000 < 120 ? LED_GREEN : LED_OFF, now);
	} else if (atomic_get(&connected)) {
		set_led(now % 240 < 120 ? LED_AMBER : LED_OFF, now);
	} else if (atomic_get(&bonded) && !atomic_get(&pairing_open)) {
		set_led(now % 1400 < 150 ? LED_PURPLE : LED_OFF, now);
	} else {
		set_led(now % 1000 < 300 ? LED_BLUE : LED_OFF, now);
	}
}

static int configure_gpio(void)
{
	int err = gpio_pin_configure_dt(&click_button, GPIO_INPUT);

	return err < 0 ? err : gpio_pin_configure_dt(&pairing_button, GPIO_INPUT);
}

static void on_connected(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		LOG_WRN("Bluetooth connection failed: 0x%02x", err);
		atomic_set(&advertise_requested, 1);
		return;
	}

	if (atomic_get(&pairing_manual) && bt_le_bond_exists(BT_ID_DEFAULT, bt_conn_get_dst(conn))) {
		bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		return;
	}

	if (bt_hids_connected(&mouse_hid, conn) != 0) {
		bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		return;
	}

	atomic_set(&boot_protocol, 0);
	if (!atomic_get(&pairing_manual)) {
		atomic_set(&pairing_open, 0);
	}
	atomic_set(&connected, 1);
	LOG_INF("Bluetooth connected, waiting for HID setup");
}

static void on_disconnected(struct bt_conn *conn, uint8_t reason)
{
	atomic_set(&disconnected_at, k_uptime_get_32());
	atomic_set(&hid_ready, 0);
	atomic_set(&suspended, 0);
	if (atomic_set(&connected, 0)) {
		bt_hids_disconnected(&mouse_hid, conn);
	}
	atomic_set(&advertise_requested, 1);
	LOG_INF("Bluetooth disconnected: 0x%02x", reason);
}

BT_CONN_CB_DEFINE(connection_callbacks) = {
	.connected = on_connected,
	.disconnected = on_disconnected,
};

static void pairing_complete(struct bt_conn *conn, bool saved)
{
	if (saved) {
		atomic_set(&bonded, 1);
		atomic_set(&pairing_manual, 0);
		atomic_set(&pairing_open, 0);
	}
	LOG_INF("Bluetooth pairing complete, bonded: %d", saved);
}

static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
	LOG_WRN("Bluetooth pairing failed: %u", reason);
	bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static struct bt_conn_auth_info_cb pairing_callbacks = {
	.pairing_complete = pairing_complete,
	.pairing_failed = pairing_failed,
};

static void protocol_changed(enum bt_hids_pm_evt event, struct bt_conn *conn)
{
	atomic_set(&boot_protocol, event == BT_HIDS_PM_EVT_BOOT_MODE_ENTERED);
	atomic_set(&hid_ready, 0);
}

static void suspend_changed(enum bt_hids_cp_evt event)
{
	atomic_set(&suspended, event == BT_HIDS_CP_EVT_HOST_SUSP);
	atomic_set(&hid_ready, 0);
}

static void notification_changed(enum bt_hids_notify_evt event)
{
	if (event == BT_HIDS_CCCD_EVT_NOTIFY_DISABLED) {
		atomic_set(&hid_ready, 0);
	}
}

static int bluetooth_init(void)
{
	struct bt_hids_init_param params = {
		.info = { .bcd_hid = 0x0111, .flags = BT_HIDS_NORMALLY_CONNECTABLE },
		.rep_map = { .data = report_map, .size = sizeof(report_map) },
		.inp_rep_group_init = {
			.cnt = 1,
			.reports = {{ .id = REPORT_ID, .size = REPORT_SIZE,
				      .handler = notification_changed }},
		},
		.is_mouse = true,
		.pm_evt_handler = protocol_changed,
		.cp_evt_handler = suspend_changed,
		.boot_mouse_notif_handler = notification_changed,
	};
	int err = bt_hids_init(&mouse_hid, &params);

	if (err == 0) {
		err = bt_conn_auth_info_cb_register(&pairing_callbacks);
	}
	if (err == 0) {
		err = bt_enable(NULL);
	}
	return err < 0 ? err : settings_load();
}

static void add_bond_to_filter(const struct bt_bond_info *info, void *status)
{
	int *err = status;

	atomic_set(&bonded, 1);
	if (*err == 0 && !atomic_get(&pairing_open)) {
		*err = bt_le_filter_accept_list_add(&info->addr);
	}
}

static int start_advertising(void)
{
	struct bt_le_adv_param params = *BT_LE_ADV_CONN_FAST_2;
	int err = bt_le_filter_accept_list_clear();

	if (err < 0) {
		return err;
	}
	atomic_set(&bonded, 0);
	bt_foreach_bond(BT_ID_DEFAULT, add_bond_to_filter, &err);
	if (err < 0) {
		return err;
	}
	if (atomic_get(&bonded) && !atomic_get(&pairing_open)) {
		params.options |= BT_LE_ADV_OPT_FILTER_CONN;
	}

	return bt_le_adv_start(&params, advertising_data, ARRAY_SIZE(advertising_data), NULL, 0);
}

static void disconnect_host(struct bt_conn *conn, void *data)
{
	ARG_UNUSED(data);
	bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static void start_new_pairing(void)
{
	atomic_set(&pairing_open, 1);
	atomic_set(&pairing_manual, 1);
	atomic_set(&hid_ready, 0);
	bt_le_adv_stop();
	bt_conn_foreach(BT_CONN_TYPE_LE, disconnect_host, NULL);
	atomic_set(&advertise_requested, 1);
	LOG_INF("Bluetooth pairing requested by button");
}

static void open_pairing_when_disconnected(uint32_t now)
{
	if (atomic_get(&connected) || !atomic_get(&bonded) || atomic_get(&pairing_open) ||
	    now - (uint32_t)atomic_get(&disconnected_at) < RECONNECT_GRACE_MS) {
		return;
	}

	if (bt_le_adv_stop() == 0) {
		atomic_set(&pairing_open, 1);
		atomic_set(&advertise_requested, 1);
		LOG_INF("Bluetooth pairing available, no host connected");
	}
}

static void check_pairing_button(uint32_t now)
{
	static uint32_t pressed_since;
	static bool was_pressed;
	static bool handled;

	if (gpio_pin_get_dt(&pairing_button) != 1) {
		was_pressed = false;
		handled = false;
		return;
	}
	if (!was_pressed) {
		pressed_since = now;
		was_pressed = true;
	}
	if (!handled && now - pressed_since >= SW2_PAIRING_MS) {
		handled = true;
		start_new_pairing();
	}
}

static bool click_pressed(uint32_t now)
{
	static bool candidate;
	static bool stable;
	static uint32_t changed_at;
	bool pressed = gpio_pin_get_dt(&click_button) == 1;

	if (candidate != pressed) {
		candidate = pressed;
		changed_at = now;
	}
	if (now - changed_at >= DEBOUNCE_MS) {
		stable = candidate;
	}
	return stable;
}

struct mouse_report {
	uint8_t buttons;
	int8_t dx;
	int8_t dy;
	int status;
};

static void send_to_peer(struct bt_conn *conn, void *data)
{
	struct mouse_report *report = data;

	if (bt_conn_get_security(conn) < BT_SECURITY_L2) {
		return;
	}
	if (atomic_get(&boot_protocol)) {
		report->status = bt_hids_boot_mouse_inp_rep_send(&mouse_hid, conn, &report->buttons,
							      report->dx, report->dy, NULL);
	} else {
		const uint8_t payload[] = { report->buttons, (uint8_t)report->dx, (uint8_t)report->dy };

		report->status = bt_hids_inp_rep_send(&mouse_hid, conn, 0, payload, sizeof(payload),
						     NULL);
	}
}

int main(void)
{
	uint32_t previous = k_uptime_get_32();
	uint32_t last_advertising = previous - 500;
	uint32_t last_probe = previous - 200;
	struct sw3_state sw3 = {0};
	uint8_t sent_buttons = 0;
	uint8_t pending_buttons = 0;
	bool sensor_failed = false;
	bool advertising_failed = false;

	init_led();
	int err = configure_gpio();
	if (err == 0) {
		err = gyro_init();
	}
	if (err == 0) {
		err = bluetooth_init();
	}
	if (err < 0) {
		LOG_ERR("Air Mouse startup failed: %d", err);
		set_led(LED_RED, k_uptime_get_32());
		return 0;
	}

	bool low_battery = update_battery(false);
	uint32_t last_battery_sample = k_uptime_get_32();
	atomic_set(&disconnected_at, last_battery_sample);

	k_timer_start(&poll_timer, K_NO_WAIT, K_MSEC(POLL_MS));
	for (;;) {
		k_timer_status_sync(&poll_timer);
		uint32_t now = k_uptime_get_32();
		bool pressed = click_pressed(now);
		struct mouse_report report = { .status = -ENOTCONN };
		struct gyro_motion motion;

		check_pairing_button(now);
		open_pairing_when_disconnected(now);
		if (!atomic_get(&connected) && now - last_advertising >= 500 &&
		    atomic_cas(&advertise_requested, 1, 0)) {
			last_advertising = now;
			err = start_advertising();
			advertising_failed = err < 0 && err != -EALREADY;
			if (!advertising_failed) {
				LOG_INF("Advertising as %s", CONFIG_BT_DEVICE_NAME);
			} else {
				atomic_set(&advertise_requested, 1);
				LOG_WRN("Advertising failed: %d", err);
			}
		}

		bool connected_and_awake = atomic_get(&connected) && !atomic_get(&suspended);
		bool ready = connected_and_awake && atomic_get(&hid_ready);
		bool navigation_enabled = ready && pressed && !sw3.dragging && !sw3.pairing_sent &&
					  (!sw3.pressed || sw3.can_click) &&
					  !atomic_get(&boot_protocol);

		err = gyro_read_motion(MIN(now - previous, 2 * POLL_MS) / 1000.0f,
				       navigation_enabled, &motion);
		if (err < 0 && !sensor_failed) {
			LOG_ERR("Gyroscope sample failed: %d", err);
		}
		sensor_failed = err < 0;
		previous = now;

		enum sw3_action action = sw3_update(&sw3, now, pressed, ready, &motion);
		switch (action) {
		case SW3_PAIR:
			start_new_pairing();
			ready = false;
			connected_and_awake = false;
			break;
		case SW3_LEFT_CLICK:
			pending_buttons |= MOUSE_LEFT;
			break;
		case SW3_RIGHT_CLICK:
			pending_buttons |= MOUSE_RIGHT;
			break;
		case SW3_NONE:
			break;
		}
		if (!pressed || sw3.dragging) {
			report.dx = motion.dx;
			report.dy = motion.dy;
		}
		if (motion.navigation == GYRO_NAV_BACK) {
			pending_buttons |= MOUSE_BACK;
		} else if (motion.navigation == GYRO_NAV_FORWARD) {
			pending_buttons |= MOUSE_FORWARD;
		}

		if (!ready) {
			gyro_clear_motion();
			sent_buttons = 0;
			pending_buttons = 0;
		}
		if (connected_and_awake) {
			/* Give each queued click a down and an up report, even on retries. */
			uint8_t pulses = pending_buttons & ~sent_buttons;

			report.buttons = (sw3.dragging && sw3.can_click ? MOUSE_LEFT : 0) | pulses;
			if (!ready && now - last_probe >= 200) {
				last_probe = now;
				struct mouse_report neutral = { .status = -ENOTCONN };

				bt_conn_foreach(BT_CONN_TYPE_LE, send_to_peer, &neutral);
				if (neutral.status == 0 && atomic_get(&connected)) {
					atomic_set(&hid_ready, 1);
					LOG_INF("HID mouse ready");
				}
			} else if (ready && (report.dx || report.dy || report.buttons != sent_buttons)) {
				bt_conn_foreach(BT_CONN_TYPE_LE, send_to_peer, &report);
				if (report.status == 0) {
					pending_buttons &= ~pulses;
					if ((sent_buttons ^ report.buttons) & MOUSE_LEFT) {
						LOG_INF("Left button %s", report.buttons & MOUSE_LEFT ? "down" : "up");
					}
					if (pulses & MOUSE_RIGHT) {
						LOG_INF("Right click");
					}
					if (pulses & (MOUSE_BACK | MOUSE_FORWARD)) {
						LOG_INF("Navigation %s", pulses & MOUSE_BACK ? "back" : "forward");
					}
					sent_buttons = report.buttons;
				} else if (report.status == -EACCES || report.status == -ENOTCONN) {
					atomic_set(&hid_ready, 0);
				}
			}
		}
		if (now - last_battery_sample >= BATTERY_SAMPLE_MS) {
			last_battery_sample = now;
			low_battery = update_battery(low_battery);
		}
		update_led(now, sensor_failed || advertising_failed, low_battery);
	}
}
