#include "pico_motor.h"
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

static const uint motor_pins[2][2]={{4,5},{6,7}};
void r2_pico_motor_low(void) {
    /* Compare values are double buffered; GPIO override is the immediate
     * restrictive path and remains LOW while stopped, including at 0% PWM. */
    for (uint pin=4;pin<8;++pin) gpio_set_outover(pin,GPIO_OVERRIDE_LOW);
}
bool r2_pico_motor_init(r2_motor_output *o, const r2_drive_settings *s, uint64_t now) {
    r2_pico_motor_low();
    bool initialized=o->initialized
        ? r2_motor_reconfigure(o,s,clock_get_hz(clk_sys),now)
        : r2_motor_init(o,s,clock_get_hz(clk_sys),now);
    if (!initialized) return false;
    uint mask=0;
    for (size_t i=0;i<2;++i) {
        uint slice=pwm_gpio_to_slice_num(motor_pins[i][0]);
        if (pwm_gpio_to_slice_num(motor_pins[i][1])!=slice
                || pwm_gpio_to_channel(motor_pins[i][0])!=PWM_CHAN_A
                || pwm_gpio_to_channel(motor_pins[i][1])!=PWM_CHAN_B) return false;
        mask|=1u<<slice;
        pwm_config config=pwm_get_default_config();
        pwm_config_set_clkdiv_int_frac4(&config,o->divider16/16,0);
        pwm_config_set_wrap(&config,(uint16_t)(o->period-1));
        pwm_init(slice,&config,false);
        pwm_set_both_levels(slice,0,0);
        pwm_set_counter(slice,0);
        gpio_set_function(motor_pins[i][0],GPIO_FUNC_PWM);
        gpio_set_function(motor_pins[i][1],GPIO_FUNC_PWM);
    }
    /* SDK mask enable starts the two reset counters in the same write. */
    pwm_set_mask_enabled(mask);
    return true;
}
bool r2_pico_motor_apply(r2_motor_output *o, r2_control_protocol *e, uint64_t now) {
    if (!r2_motor_plan(o,&e->drive,now)) { r2_pico_motor_low(); return false; }
    uint32_t interrupts=save_and_disable_interrupts();
    for (size_t i=0;i<2;++i) {
        if (o->zero[i]) {
            gpio_set_outover(motor_pins[i][0],GPIO_OVERRIDE_LOW);
            gpio_set_outover(motor_pins[i][1],GPIO_OVERRIDE_LOW);
        }
        pwm_set_both_levels(pwm_gpio_to_slice_num(motor_pins[i][0]),o->level[i][0],o->level[i][1]);
    }
    for (size_t i=0;i<2;++i) if (!o->zero[i]) {
        gpio_set_outover(motor_pins[i][0],GPIO_OVERRIDE_NORMAL);
        gpio_set_outover(motor_pins[i][1],GPIO_OVERRIDE_NORMAL);
    }
    restore_interrupts(interrupts);
    r2_motor_record_commit(o,e,time_us_64());
    return r2_motor_watchdog_ready(o,&e->drive,now);
}
