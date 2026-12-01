/*
 * &flash_boot / &flash_reset - like ZMK's &bootloader / &sys_reset, but the status LED
 * flashes rapidly for about a second first so you can see it worked.
 */
#define DT_DRV_COMPAT zmk_behavior_nova_flash_reset

#include <zephyr/device.h>
#include <drivers/behavior.h>
#include <zmk/behavior.h>

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

void nova_led_alert_then_reboot(int type);

struct flash_reset_config {
    int type;
};

static int on_pressed(struct zmk_behavior_binding *binding, struct zmk_behavior_binding_event event) {
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    const struct flash_reset_config *cfg = dev->config;
    nova_led_alert_then_reboot(cfg->type);
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_released(struct zmk_behavior_binding *binding, struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api flash_reset_api = {
    .binding_pressed = on_pressed,
    .binding_released = on_released,
    .locality = BEHAVIOR_LOCALITY_EVENT_SOURCE,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .get_parameter_metadata = zmk_behavior_get_empty_param_metadata,
#endif
};

#define FR_INST(n)                                                                                 \
    static const struct flash_reset_config flash_reset_config_##n = {.type = DT_INST_PROP(n, type)}; \
    BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, &flash_reset_config_##n, POST_KERNEL,            \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &flash_reset_api);

DT_INST_FOREACH_STATUS_OKAY(FR_INST)

#endif
