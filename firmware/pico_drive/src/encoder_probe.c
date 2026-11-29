/* Motor-disabled hardware evidence image, not the production drive provider.
 * Pins follow the preliminary Pico pinout in PICO2W_HAJTAS_INTEGRACIOS_TERV.md.
 * No ARM/GOAL parser, PWM setup or positive motor-write exists in this image. */
#include <inttypes.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/rand.h"
#include "pico/stdio_usb.h"
#include "hardware/pio.h"
#include "hardware/watchdog.h"
#include "drive_core.h"
#include "pico_encoder_config.h"
#include "quadrature_encoder_substep.pio.h"

static void motor_low(void) {
    for (uint pin=4; pin<8; ++pin) gpio_put(pin, false);
}

static bool snapshot(PIO pio, uint sm, uint32_t *raw, uint64_t *edge_us) {
    if (pio_interrupt_get(pio, sm)) return false;
    /* Discard only COMPLETE old pairs. Never clear a half-pushed FIFO pair. */
    for (uint i=0; i<2 && pio_sm_get_rx_fifo_level(pio, sm)>=2; ++i) {
        (void)pio_sm_get(pio, sm);
        (void)pio_sm_get(pio, sm);
    }
    uint64_t start = time_us_64();
    while (pio_sm_get_rx_fifo_level(pio, sm)<2) {
        if (pio_interrupt_get(pio, sm) || time_us_64()-start >= 50) return false;
        tight_loop_contents();
    }
    uint32_t cycles = pio_sm_get(pio, sm);
    *raw = pio_sm_get(pio, sm);
    uint64_t now = time_us_64();
    uint32_t loops = (cycles & UINT32_C(0x80000000))
        ? (uint32_t)(0u-cycles) : UINT32_C(0x80000000)-cycles;
    uint64_t age = (uint64_t)loops * 13 * UINT64_C(1000000) / clock_get_hz(clk_sys);
    *edge_us = age <= now ? now-age : 0;
    return !pio_interrupt_get(pio, sm);
}

int main(void) {
    /* Program the inactive value before enabling the output driver. Reset and
     * boot-ROM behaviour still require independent physical pin measurement. */
    for (uint pin=4; pin<8; ++pin) {
        gpio_init(pin);
        gpio_put(pin, false);
        gpio_set_dir(pin, GPIO_OUT);
    }
    motor_low();
    stdio_init_all();
    PIO pio = pio0;
    pio_add_program_at_offset(pio, &quadrature_encoder_substep_program, 0);
    for (uint sm=0; sm<2; ++sm) {
        pio_sm_claim(pio, sm);
        quadrature_encoder_substep_program_init(pio, sm, 2*sm, r2b4_encoder_pull_up[sm]);
    }
    uint64_t boot = get_rand_64() | 1;
    uint64_t sequence=0, deadline=time_us_64(), next_publication=deadline;
    r2_encoder encoders[2] = {0};
    bool fault=false;
    watchdog_enable(50, false);
    while (true) {
        motor_low();
        uint64_t now=time_us_64();
        if (now < deadline) { tight_loop_contents(); continue; }
        if (now-deadline > 1000) fault=true;
        uint32_t raw[2] = {0};
        uint64_t edge[2] = {0};
        bool healthy = snapshot(pio, 0, &raw[0], &edge[0]);
        healthy = snapshot(pio, 1, &raw[1], &edge[1]) && healthy;
        uint64_t captured=time_us_64();
        r2_encoder paired[2] = {encoders[0], encoders[1]};
        for (uint i=0; i<2 && healthy; ++i)
            healthy = r2_encoder_update(&paired[i], raw[i], captured, edge[i],
                r2b4_metres_per_count[i], r2b4_encoder_polarity[i]);
        if (healthy) { encoders[0]=paired[0]; encoders[1]=paired[1]; }
        else fault=true;
        if (captured >= next_publication && stdio_usb_connected()) {
            printf("{\"schema\":\"R2B4_PICO_X4_PROBE_V1\",\"boot\":\"%016llx\","
                "\"seq\":%llu,\"mcu_us\":%llu,\"left_count\":%lld,"
                "\"right_count\":%lld,\"healthy\":%s,\"motor_enabled\":false,"
                "\"transition_integrity\":\"partial_3_of_4\","
                "\"config\":\"%s\"}\n", (unsigned long long)boot,
                (unsigned long long)sequence, (unsigned long long)captured,
                (long long)encoders[0].count, (long long)encoders[1].count,
                fault ? "false":"true", R2B4_CONFIG_SHA256);
            next_publication=captured+20000;
        }
        motor_low();
        /* A completed LOW safety cycle may feed even in a latched fault.
         * Communication cannot feed an independently stalled acquisition. */
        watchdog_update();
        ++sequence;
        deadline += 1000;
        if (deadline <= captured) deadline=captured+1000;
    }
}
