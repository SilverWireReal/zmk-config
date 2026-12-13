/*
 * Nova Pad - status LED patterns
 *
 *   on battery, battery low  -> quick blink every 2 s
 *   plugged in, charging     -> slow "breathe" (fades brighter, then softer)
 *   plugged in, full         -> steady (your normal brightness)
 *   otherwise                -> your normal brightness (keys 4+5+6 on/off, 4+5 dimmer, 5+6 brighter)
 *
 *   hold the knob 10 s       -> LED flashes rapidly, then the pad restarts
 *   firmware update combo    -> LED flashes rapidly, then the pad enters update mode
 *
 *   new pairing              -> after ~8 s, runs the keymap's &open_app check: if the Nova Pad app
 *                               isn't running on that PC, its download page opens
 *
 * Real nice!nano: the LED is driven by ZMK's backlight feature (PWM on the VCC switch pin).
 * Clone boards (NOVA_LED_SWITCH): the LED can only be on/off; charging = slow blink instead of a fade.
 * This file only
 * takes over the LED while a pattern is running, then hands it back. It never changes the
 * saved brightness, so nothing is written to flash while it animates.
 *
 * "Charging" means "USB power is connected and the battery is below NOVA_LED_FULL %" -
 * the nano can't read its charger chip directly.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/led.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/pm/device.h>
#include <hal/nrf_gpio.h>

#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/activity.h>
#include <zmk/battery.h>
#include <zmk/usb.h>
#if !IS_ENABLED(CONFIG_NOVA_LED_SWITCH)
#include <zmk/backlight.h>
#endif
#include <zmk/behavior.h>
#include <zmk/behavior_queue.h>
#include <zephyr/bluetooth/conn.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if IS_ENABLED(CONFIG_NOVA_LED_SWITCH)
/* CLONE boards: the LED's power (VCC) can only be switched fully on or off. Patterns flip the
   VCC control pin directly; "normal" means whatever the user picked with &ext_power. */
#include <zephyr/drivers/gpio.h>
#include <drivers/ext_power.h>
#define EXT_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zmk_ext_power_generic)
static const struct gpio_dt_spec vcc_pin = GPIO_DT_SPEC_GET(EXT_NODE, control_gpios);
static const struct device *const ext_dev = DEVICE_DT_GET(EXT_NODE);
#else
static const struct device *const led_dev = DEVICE_DT_GET(DT_CHOSEN(zmk_backlight));
#endif

enum pattern { PAT_NONE, PAT_LOW, PAT_CHARGING, PAT_ALERT };

#define TICK_MS 20
#define BREATHE_MS 3000 /* one full soft -> bright -> soft cycle */
#define BREATHE_MIN 5   /* percent */
#define BREATHE_MAX 100
#define BLINK_PERIOD_MS 2000
#define BLINK_ON_MS 150
#define BLINK_BRT 100
#define ALERT_FLASH_MS 60  /* rapid flash: 60 ms on, 60 ms off */
#define ALERT_TIME_MS 1200 /* how long it flashes before restarting */

static enum pattern current = PAT_NONE;
static uint32_t phase_ms;
static struct k_work_delayable tick_work;
static struct k_work_delayable eval_work;
static struct k_work_delayable hold_work;
static int alert_reboot_type = -1; /* >= 0 while an alert is running: reboot with this type when done */

static void led_write(uint8_t brt) {
#if IS_ENABLED(CONFIG_NOVA_LED_SWITCH)
    if (gpio_is_ready_dt(&vcc_pin)) {
        gpio_pin_set_dt(&vcc_pin, brt > 0);   /* no dimming: any brightness = on */
    }
#else
    if (device_is_ready(led_dev)) {
        led_set_brightness(led_dev, 0, brt);
    }
#endif
}

/* the LED as the user set it (used when a pattern ends) */
static uint8_t led_normal_level(void) {
#if IS_ENABLED(CONFIG_NOVA_LED_SWITCH)
    return (device_is_ready(ext_dev) && ext_power_get(ext_dev) > 0) ? 100 : 0;
#else
    return zmk_backlight_is_on() ? zmk_backlight_get_brt() : 0;
#endif
}

#if !IS_ENABLED(CONFIG_NOVA_LED_SWITCH)
/* smooth 0..100..0 curve without floating point: triangle wave, then squared so the
   dim end lingers a little (looks more natural to the eye) */
static uint8_t breathe_level(uint32_t t) {
    uint32_t half = BREATHE_MS / 2;
    uint32_t x = t % BREATHE_MS;
    uint32_t tri = (x < half) ? (x * 1000 / half) : ((BREATHE_MS - x) * 1000 / half); /* 0..1000 */
    uint32_t curve = tri * tri / 1000;                                                 /* 0..1000 */
    return BREATHE_MIN + (BREATHE_MAX - BREATHE_MIN) * curve / 1000;
}
#endif

static void tick_handler(struct k_work *work) {
    switch (current) {
    case PAT_CHARGING:
#if IS_ENABLED(CONFIG_NOVA_LED_SWITCH)
        led_write((phase_ms % 2000) < 1000 ? 100 : 0);     /* can't fade on a clone: slow blink */
#else
        led_write(breathe_level(phase_ms));
#endif
        break;
    case PAT_LOW:
        led_write((phase_ms % BLINK_PERIOD_MS) < BLINK_ON_MS ? BLINK_BRT : 0);
        break;
    case PAT_ALERT:
        if (phase_ms >= ALERT_TIME_MS) {
            led_write(0);
            LOG_INF("restarting (type %d)", alert_reboot_type);
            sys_reboot(alert_reboot_type);
            return;
        }
        led_write(((phase_ms / ALERT_FLASH_MS) % 2) == 0 ? 100 : 0);
        break;
    default:
        return;
    }
    phase_ms += TICK_MS;
    k_work_reschedule(&tick_work, K_MSEC(TICK_MS));
}

static enum pattern pick_pattern(void) {
    uint8_t soc = zmk_battery_state_of_charge();
    bool usb = zmk_usb_is_powered();

    if (usb) {
        return (soc < CONFIG_NOVA_LED_FULL) ? PAT_CHARGING : PAT_NONE;
    }
    /* soc == 0 usually means "not measured yet" right after boot, so don't blink for that */
    if (soc > 0 && soc <= CONFIG_NOVA_LED_LOW_BATTERY) {
        return PAT_LOW;
    }
    return PAT_NONE;
}

static void eval_handler(struct k_work *work) {
    if (current == PAT_ALERT) {
        return; /* about to restart - nothing overrides the alert */
    }
    enum pattern next = pick_pattern();
    if (next == current) {
        return;
    }
    LOG_INF("status LED pattern %d -> %d", current, next);
    current = next;
    phase_ms = 0;

    if (next == PAT_NONE) {
        k_work_cancel_delayable(&tick_work);
        /* hand the LED back to the normal brightness setting */
        led_write(led_normal_level());
    } else {
        k_work_reschedule(&tick_work, K_NO_WAIT);
    }
}

/* rapid flash, then reboot. type 0 = normal restart, RST_UF2 = firmware update mode */
void nova_led_alert_then_reboot(int type) {
    if (current == PAT_ALERT) {
        return;
    }
    alert_reboot_type = type;
    current = PAT_ALERT;
    phase_ms = 0;
    k_work_reschedule(&tick_work, K_NO_WAIT);
}

static void hold_handler(struct k_work *work) {
    LOG_INF("knob held %d ms - restarting", CONFIG_NOVA_KNOB_HOLD_RESET_MS);
    nova_led_alert_then_reboot(0);
}

/* Deep sleep keeps every pin exactly as it was left. Take the VCC switch pin (P0.13) away from
   the PWM / ext-power driver, drive it LOW ourselves, and stop the power manager from touching that
   driver again before sleep - otherwise the pin can end up floating, which the nice!nano's VCC
   switch reads as ON (LED stays lit, at full brightness, while the pad sleeps). */
#define VCC_PIN NRF_GPIO_PIN_MAP(0, 13)
static void hold_vcc_off_for_sleep(void) {
#if IS_ENABLED(CONFIG_NOVA_LED_SWITCH)
    const struct device *drv = ext_dev;
#else
    const struct device *drv = DEVICE_DT_GET(DT_NODELABEL(pwm0));
    NRF_PWM0->TASKS_STOP = 1;
    NRF_PWM0->ENABLE = 0;
#pragma push_macro("OUT")
#undef OUT                                   /* ZMK's keys.h defines OUT as a keycode */
    NRF_PWM0->PSEL.OUT[0] = 0xFFFFFFFFUL;    /* disconnect the PWM from the pin */
#pragma pop_macro("OUT")
#endif
    nrf_gpio_cfg_output(VCC_PIN);
    nrf_gpio_pin_clear(VCC_PIN);             /* LOW = VCC off = LED off */
#if IS_ENABLED(CONFIG_PM_DEVICE)
    pm_device_state_lock(drv);               /* sleep code: leave this one alone */
#endif
    LOG_INF("VCC held off for sleep");
}

static int led_status_listener(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *act = as_zmk_activity_state_changed(eh);
    if (act) {
        if (act->state == ZMK_ACTIVITY_SLEEP) {
            /* going to deep sleep: stop any pattern and switch the LED off */
            k_work_cancel_delayable(&tick_work);
            k_work_cancel_delayable(&eval_work);
            current = PAT_NONE;
            led_write(0);
            hold_vcc_off_for_sleep();
        }
        return ZMK_EV_EVENT_BUBBLE;
    }
    const struct zmk_position_state_changed *pos = as_zmk_position_state_changed(eh);
    if (pos) {
        if (pos->position == CONFIG_NOVA_KNOB_POSITION) {
            if (pos->state) {
                k_work_reschedule(&hold_work, K_MSEC(CONFIG_NOVA_KNOB_HOLD_RESET_MS));
            } else {
                k_work_cancel_delayable(&hold_work);
            }
        }
        return ZMK_EV_EVENT_BUBBLE;
    }
    /* run outside the event handler; also gives the battery reading a moment to settle */
    k_work_reschedule(&eval_work, K_MSEC(200));
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(nova_led_status, led_status_listener);
ZMK_SUBSCRIPTION(nova_led_status, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(nova_led_status, zmk_usb_conn_state_changed);
ZMK_SUBSCRIPTION(nova_led_status, zmk_position_state_changed);
ZMK_SUBSCRIPTION(nova_led_status, zmk_activity_state_changed);

/* ---------------------------------------------------------------- app check after a new pairing */
#if IS_ENABLED(CONFIG_NOVA_APP_CHECK_ON_PAIR) && DT_NODE_EXISTS(DT_NODELABEL(open_app))
static struct k_work_delayable app_check_work;

static void app_check_handler(struct k_work *work) {
    struct zmk_behavior_binding binding = {
        .behavior_dev = DEVICE_DT_NAME(DT_NODELABEL(open_app)),
    };
    struct zmk_behavior_binding_event event = {
        .layer = 0,
        .position = INT32_MAX,
        .timestamp = k_uptime_get(),
    };
    LOG_INF("new pairing - checking for the Nova Pad app");
    zmk_behavior_queue_add(&event, binding, true, 0);
    zmk_behavior_queue_add(&event, binding, false, 0);
}

static void on_pairing_complete(struct bt_conn *conn, bool bonded) {
    if (bonded) {
        /* give Windows time to finish setting the pad up as a keyboard */
        k_work_reschedule(&app_check_work, K_SECONDS(CONFIG_NOVA_APP_CHECK_DELAY_S));
    }
}

static struct bt_conn_auth_info_cb app_check_auth_cb = {
    .pairing_complete = on_pairing_complete,
};
#define HAVE_APP_CHECK 1
#endif

static int led_status_init(void) {
    k_work_init_delayable(&tick_work, tick_handler);
    k_work_init_delayable(&eval_work, eval_handler);
    k_work_init_delayable(&hold_work, hold_handler);
#ifdef HAVE_APP_CHECK
    k_work_init_delayable(&app_check_work, app_check_handler);
    bt_conn_auth_info_cb_register(&app_check_auth_cb);
#endif
    /* check once after boot, in case no event arrives for a while */
    k_work_reschedule(&eval_work, K_SECONDS(3));
    return 0;
}

SYS_INIT(led_status_init, APPLICATION, 99);
