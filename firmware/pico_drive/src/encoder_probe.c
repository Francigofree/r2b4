/* Motor-disabled hardware evidence image, not the production drive provider.
 * Pins follow the preliminary Pico pinout in PICO2W_HAJTAS_INTEGRACIOS_TERV.md.
 * ARM/GOAL exercise the model only; no PWM setup or positive motor-write exists. */
#include <string.h>
#include "pico/stdlib.h"
#include "pico/rand.h"
#include "pico/unique_id.h"
#include "tusb.h"
#include "hardware/pio.h"
#include "hardware/watchdog.h"
#include "drive_control_link.h"
#include "pico_encoder_config.h"
#include "pico_drive_bootstrap.h"
#include "quadrature_encoder_substep.pio.h"
#include "encoder_gray_monitor.pio.h"

#if PICO_PIO_VERSION == 0
#error "The companion monitor requires RP2350 cross-PIO synchronous start"
#endif

static void motor_low(void) {
    for (uint pin=4; pin<8; ++pin) gpio_put(pin, false);
}

static r2_control_protocol endpoint;
static r2_control_link link;
unsigned r2_usb_event_budget;

static void usb_service(uint64_t sequence, uint64_t now) {
    /* <=4 SDK events and <=64 RX/TX bytes per completed LOW safety cycle.
     * See usb_task_budget.h. No drain loop, printf or blocking FIFO call. */
    r2_usb_event_budget=4;
    tud_task_ext(0,false);
    r2_control_link_connect(&link,tud_cdc_connected());
    if (!link.connected) return;
    uint8_t rx[64];
    uint32_t received=tud_cdc_read(rx,sizeof(rx));
    uint64_t received_us=time_us_64();
    (void)r2_control_link_receive(&link,rx,received,received_us,time_us_64());
    r2_control_link_publish(&link,sequence,now);
    const uint8_t *data;
    size_t count=r2_control_link_tx(&link,&data);
    uint32_t available=tud_cdc_write_available();
    if (count>available) count=available;
    if (count) {
        (void)r2_control_link_consume(&link,tud_cdc_write(data,(uint32_t)count));
        (void)tud_cdc_write_flush();
    }
}

static bool snapshot(PIO pio, uint sm, uint32_t *raw, uint64_t *edge_us) {
    if (pio_interrupt_get(pio, sm) || pio_interrupt_get(pio1,sm)) return false;
    /* Discard only COMPLETE old pairs. Never clear a half-pushed FIFO pair. */
    for (uint i=0; i<2 && pio_sm_get_rx_fifo_level(pio, sm)>=2; ++i) {
        (void)pio_sm_get(pio, sm);
        (void)pio_sm_get(pio, sm);
    }
    uint64_t start = time_us_64();
    while (pio_sm_get_rx_fifo_level(pio, sm)<2) {
        if (pio_interrupt_get(pio, sm) || pio_interrupt_get(pio1,sm)
                || time_us_64()-start >= 50) return false;
        tight_loop_contents();
    }
    uint32_t cycles = pio_sm_get(pio, sm);
    *raw = pio_sm_get(pio, sm);
    uint64_t now = time_us_64();
    uint32_t loops = (cycles & UINT32_C(0x80000000))
        ? (uint32_t)(0u-cycles) : UINT32_C(0x80000000)-cycles;
    uint64_t age = (uint64_t)loops * 13 * UINT64_C(1000000) / clock_get_hz(clk_sys);
    *edge_us = age <= now ? now-age : 0;
    return !pio_interrupt_get(pio, sm) && !pio_interrupt_get(pio1,sm);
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
    tusb_init();
    PIO pio = pio0;
    pio_add_program_at_offset(pio, &quadrature_encoder_substep_program, 0);
    pio_add_program_at_offset(pio1,&encoder_gray_monitor_program,0);
    for (uint pin=0; pin<4; ++pin) {
        gpio_init(pin); gpio_set_dir(pin,GPIO_IN);
        gpio_set_pulls(pin,r2b4_encoder_pull_up[pin/2],false);
    }
    uint32_t interrupts=save_and_disable_interrupts();
    uint32_t initial_pins=gpio_get_all();
    for (uint sm=0; sm<2; ++sm) {
        pio_sm_claim(pio, sm);
        pio_sm_claim(pio1,sm);
        uint phase=(initial_pins>>(2*sm))&3u;
        quadrature_encoder_substep_program_init(pio, sm, 2*sm, r2b4_encoder_pull_up[sm],phase);
        encoder_gray_monitor_init(pio1,sm,2*sm,phase);
        pio_interrupt_clear(pio,sm); pio_interrupt_clear(pio1,sm);
    }
    pio_enable_sm_multi_mask_in_sync(pio,0,3,3);
    restore_interrupts(interrupts);
    uint64_t boot = get_rand_64() | 1;
    uint64_t sequence=1, deadline=time_us_64();
    pico_unique_board_id_t board;
    pico_get_unique_board_id(&board);
    static const uint8_t config_hash[32]=R2B4_CONFIG_SHA256_BYTES;
    static r2_drive_settings bootstrap;
    bool initialized=r2_settings_decode(r2b4_drive_bootstrap,sizeof(r2b4_drive_bootstrap),&bootstrap);
    for (uint i=0; i<2 && initialized; ++i) {
        initialized=bootstrap.drive.metres_per_count[i]==r2b4_metres_per_count[i]
            && bootstrap.drive.polarity[i]==r2b4_encoder_polarity[i]
            && bootstrap.pull_up[i]==r2b4_encoder_pull_up[i];
    }
    initialized=initialized && r2_control_init(&endpoint,boot,board.id,config_hash,&bootstrap);
    for (uint i=0; i<2 && initialized; ++i)
        initialized=endpoint.probe.metres_per_count_pm[i]==r2b4_step_pm[i];
    if (!initialized) {
        /* Invalid build artifact cannot start USB/control or release LOW. */
        while (true) { motor_low(); tight_loop_contents(); }
    }
    r2_control_link_init(&link,&endpoint);
    watchdog_enable(50, false);
    deadline=time_us_64();
    while (true) {
        motor_low();
        uint64_t now=time_us_64();
        if (now < deadline) { tight_loop_contents(); continue; }
        if (now-deadline > 1000) {
            r2_control_fault(&endpoint,R2_TIMING_FAULT);
        }
        uint32_t raw[2] = {0};
        uint64_t edge[2] = {0};
        bool healthy = snapshot(pio, 0, &raw[0], &edge[0]);
        healthy = snapshot(pio, 1, &raw[1], &edge[1]) && healthy;
        healthy = healthy && !pio_interrupt_get(pio,0) && !pio_interrupt_get(pio,1)
            && !pio_interrupt_get(pio1,0) && !pio_interrupt_get(pio1,1);
        uint64_t captured=time_us_64();
        r2_control_step(&endpoint,raw,edge,captured,healthy);
        usb_service(sequence,captured);
        motor_low();
        /* A completed LOW safety cycle may feed even in a latched fault.
         * Communication cannot feed an independently stalled acquisition. */
        watchdog_update();
        if (sequence<UINT64_MAX) ++sequence;
        else { r2_control_fault(&endpoint,R2_TIMING_FAULT); }
        deadline += 1000;
        if (deadline <= captured) deadline=captured+1000;
    }
}
