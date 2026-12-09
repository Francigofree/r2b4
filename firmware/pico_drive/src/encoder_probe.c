/* Shared bounded acquisition/USB loop. Default image is motor disabled.
 * The separately named explicit R2B4_MOTOR_OUTPUT image attaches the physical
 * PWM adapter; no runtime command can enable that capability in the probe. */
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
#include "encoder_input_filter.pio.h"
#include "hardware/clocks.h"
#ifdef R2B4_MOTOR_OUTPUT
#include "pico_motor.h"
static r2_motor_output motor;
#endif

#if PICO_PIO_VERSION == 0
#error "The companion monitor requires RP2350 cross-PIO synchronous start"
#endif

static void motor_low(void) {
#ifdef R2B4_MOTOR_OUTPUT
    r2_pico_motor_low();
#else
    for (uint pin=4; pin<8; ++pin) gpio_put(pin, false);
#endif
}

static r2_control_protocol endpoint;
static r2_control_link link;
unsigned r2_usb_event_budget;

/* Called only by the gated SDK reset interface. No STOP/CLEAR/ARM is implicit;
 * an armed drive must first be stopped through its existing command path. */
bool r2_usb_reset_allowed(void) {
#ifdef R2B4_MOTOR_OUTPUT
    if (!r2_motor_maintenance_ready(&motor,&endpoint,time_us_64())) return false;
#else
    if ((endpoint.drive.state!=R2_DISARMED && endpoint.drive.state!=R2_STOP_LATCHED)
            || endpoint.drive.have_goal || endpoint.drive.output[0]!=0
            || endpoint.drive.output[1]!=0) return false;
#endif
    motor_low();
    return true;
}

static void usb_service(uint64_t sequence, uint64_t now) {
    /* <=4 SDK events and <=64 RX/TX bytes per completed safety cycle.
     * See usb_task_budget.h. No drain loop, printf or blocking FIFO call. */
    r2_usb_event_budget=4;
    tud_task_ext(0,false);
    r2_control_link_connect(&link,tud_cdc_connected());
    if (!link.connected) {
#ifdef R2B4_MOTOR_OUTPUT
        (void)r2_pico_motor_apply(&motor,&endpoint,time_us_64());
#endif
        return;
    }
    uint8_t rx[64];
    uint32_t received=tud_cdc_read(rx,sizeof(rx));
    uint64_t received_us=time_us_64();
    (void)r2_control_link_receive(&link,rx,received,received_us,time_us_64());
#ifdef R2B4_MOTOR_OUTPUT
    /* STOP cannot wait for telemetry TX or the next servo tick. Positive
     * commands wait for a new paired acquisition/safety step. */
    uint64_t evaluated=time_us_64();
    if ((endpoint.drive.state==R2_ACTIVE || endpoint.drive.state==R2_ARMED_ZERO)
            && evaluated>=endpoint.drive.deadline_us)
        r2_control_fault(&endpoint,R2_LEASE_EXPIRED);
    if (endpoint.drive.state!=R2_ACTIVE)
        (void)r2_pico_motor_apply(&motor,&endpoint,evaluated);
#endif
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

static uint32_t encoder_irq_detail(PIO pio, uint sm) {
    uint32_t detail=0;
    if (pio_interrupt_get(pio,sm))
        detail|=sm ? R2_ACQ_COUNTER_IRQ_RIGHT : R2_ACQ_COUNTER_IRQ_LEFT;
    if (pio_interrupt_get(pio1,sm))
        detail|=sm ? R2_ACQ_GRAY_IRQ_RIGHT : R2_ACQ_GRAY_IRQ_LEFT;
    return detail;
}

static bool snapshot(PIO pio, uint sm, uint32_t *raw, uint64_t *edge_us,
                     uint32_t *failure_detail) {
    uint32_t interrupts=encoder_irq_detail(pio,sm);
    if (interrupts) { *failure_detail|=interrupts; return false; }
    /* Discard only COMPLETE old pairs. Never clear a half-pushed FIFO pair. */
    for (uint i=0; i<2 && pio_sm_get_rx_fifo_level(pio, sm)>=2; ++i) {
        (void)pio_sm_get(pio, sm);
        (void)pio_sm_get(pio, sm);
    }
    uint64_t start = time_us_64();
    while (pio_sm_get_rx_fifo_level(pio, sm)<2) {
        interrupts=encoder_irq_detail(pio,sm);
        if (interrupts) { *failure_detail|=interrupts; return false; }
        if (time_us_64()-start >= 50) {
            *failure_detail|=sm ? R2_ACQ_FIFO_TIMEOUT_RIGHT : R2_ACQ_FIFO_TIMEOUT_LEFT;
            return false;
        }
        tight_loop_contents();
    }
    uint32_t cycles = pio_sm_get(pio, sm);
    *raw = pio_sm_get(pio, sm);
    uint64_t now = time_us_64();
    uint32_t loops = (cycles & UINT32_C(0x80000000))
        ? (uint32_t)(0u-cycles) : UINT32_C(0x80000000)-cycles;
    uint64_t age = (uint64_t)loops * 13 * UINT64_C(1000000) / clock_get_hz(clk_sys);
    *edge_us = age <= now ? now-age : 0;
    interrupts=encoder_irq_detail(pio,sm);
    *failure_detail|=interrupts;
    return interrupts==0;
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
    /* NXP-style 3-sample input qualifier; raw inputs remain GP0..3.
     * GP8..11 are reserved output/readback pads, no external connection.
     * Both existing consumers read the very same qualified signals.
     * No change to their 13-cycle timing, FIFO format or IRQ policy. */
    pio_add_program_at_offset(pio2, &encoder_input_filter_program, 0);
    uint32_t interrupts=save_and_disable_interrupts();
    uint32_t initial_pins=gpio_get_all();
    for (uint sm=0; sm<2; ++sm) {
        pio_sm_claim(pio, sm);
        pio_sm_claim(pio1,sm);
        uint phase=(initial_pins>>(2*sm))&3u;
        /* The vendor initializer temporarily selects PIO0 on the readback
         * pins. PIO2 takes output ownership below, BEFORE any SM starts. */
        quadrature_encoder_substep_program_init(pio, sm, 8+2*sm, false,phase);
        encoder_gray_monitor_init(pio1,sm,8+2*sm,phase);
        pio_interrupt_clear(pio,sm); pio_interrupt_clear(pio1,sm);
    }
    for (uint sm=0; sm<4; ++sm) {
        const uint out_pin=8+sm;
        const bool high=((initial_pins>>sm)&1u)!=0;
        pio_sm_claim(pio2,sm);
        pio_sm_config c=encoder_input_filter_program_get_default_config(0);
        sm_config_set_jmp_pin(&c,sm);
        sm_config_set_set_pins(&c,out_pin,1);
        sm_config_set_clkdiv(&c,(float)clock_get_hz(clk_sys)/3000000.0f);
        pio_sm_init(pio2,sm,high ? encoder_input_filter_offset_high
                                 : encoder_input_filter_offset_low,&c);
        pio_sm_set_pins_with_mask(pio2,sm,high ? (1u<<out_pin):0u,1u<<out_pin);
        pio_sm_set_consecutive_pindirs(pio2,sm,out_pin,1,true);
        pio_gpio_init(pio2,out_pin);
        gpio_disable_pulls(out_pin);
        gpio_set_input_enabled(out_pin,true);
    }
    /* Allow the four seeded output pads and input synchronizers to settle.
     * Motors remain LOW; no USB or positive motor authority exists yet. */
    busy_wait_us_32(2);
    /* Do not arm a build with incorrect pad routing or a driven/shorted pad. */
    if (((gpio_get_all()>>8)&15u)!=(initial_pins&15u)) {
        restore_interrupts(interrupts);
        while (true) { motor_low(); tight_loop_contents(); }
    }
    pio_enable_sm_multi_mask_in_sync(pio,0,3,3);
    pio_enable_sm_mask_in_sync(pio2,15);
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
#ifdef R2B4_MOTOR_OUTPUT
    initialized=initialized && r2_pico_motor_init(&motor,&bootstrap,time_us_64());
    endpoint.motor_capable=initialized;
#endif
    if (!initialized) {
        /* Invalid build artifact cannot start USB/control or release LOW. */
        while (true) { motor_low(); tight_loop_contents(); }
    }
    r2_control_link_init(&link,&endpoint);
    watchdog_enable(50, false);
    deadline=time_us_64();
    while (true) {
#ifndef R2B4_MOTOR_OUTPUT
        motor_low();
#endif
        uint64_t now=time_us_64();
        if (now < deadline) { tight_loop_contents(); continue; }
        if (now-deadline > 1000) {
            if (endpoint.drive.state==R2_ACTIVE || endpoint.drive.state==R2_ARMED_ZERO)
                r2_control_fault(&endpoint,R2_TIMING_FAULT);
            motor_low();
        }
        uint32_t raw[2] = {0};
        uint64_t edge[2] = {0};
        uint32_t acquisition_detail=0;
        bool healthy = snapshot(pio, 0, &raw[0], &edge[0], &acquisition_detail);
        healthy = snapshot(pio, 1, &raw[1], &edge[1], &acquisition_detail) && healthy;
        acquisition_detail|=encoder_irq_detail(pio,0)|encoder_irq_detail(pio,1);
        healthy=healthy && !acquisition_detail;
        uint64_t captured=time_us_64();
        r2_drive_record_acquisition_fault(&endpoint.drive,acquisition_detail);
        r2_control_step(&endpoint,raw,edge,captured,healthy);
#ifdef R2B4_MOTOR_OUTPUT
        /* CONFIG is legal only while disarmed. Reconfigure behind paired
         * LOW before ARM can produce a positive safety-cycle output. */
        bool completed=true;
        if (!r2_motor_settings_match(&motor,&endpoint.settings)) {
            completed=endpoint.drive.state==R2_DISARMED
                && r2_pico_motor_init(&motor,&endpoint.settings,captured);
            if (!completed) r2_control_fault(&endpoint,R2_INVALID_GOAL);
        }
        completed=r2_pico_motor_apply(&motor,&endpoint,captured) && completed;
        if (!completed) { motor_low(); r2_control_fault(&endpoint,R2_TIMING_FAULT); }
#endif
        usb_service(sequence,captured);
#ifndef R2B4_MOTOR_OUTPUT
        motor_low();
        /* A completed LOW safety cycle may feed even in a latched fault.
         * Communication cannot feed an independently stalled acquisition. */
        watchdog_update();
#else
        /* USB never feeds the watchdog. A completed healthy active cycle or
         * proven LOW latched-fault cycle may feed; a failed writer may not. */
        if (completed) watchdog_update();
#endif
        if (sequence<UINT64_MAX) ++sequence;
        else { r2_control_fault(&endpoint,R2_TIMING_FAULT); motor_low(); }
        deadline += 1000;
        if (deadline <= captured) deadline=captured+1000;
    }
}
