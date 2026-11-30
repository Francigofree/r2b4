/* Motor-disabled hardware evidence image, not the production drive provider.
 * Pins follow the preliminary Pico pinout in PICO2W_HAJTAS_INTEGRACIOS_TERV.md.
 * ARM/GOAL are rejected; no PWM setup or positive motor-write exists. */
#include <string.h>
#include "pico/stdlib.h"
#include "pico/rand.h"
#include "pico/unique_id.h"
#include "tusb.h"
#include "hardware/pio.h"
#include "hardware/watchdog.h"
#include "drive_protocol.h"
#include "pico_encoder_config.h"
#include "quadrature_encoder_substep.pio.h"
#include "encoder_gray_monitor.pio.h"

#if PICO_PIO_VERSION == 0
#error "The companion monitor requires RP2350 cross-PIO synchronous start"
#endif

static void motor_low(void) {
    for (uint pin=4; pin<8; ++pin) gpio_put(pin, false);
}

static r2_wire_parser parser;
static uint8_t tx[R2_WIRE_MAX];
static size_t tx_length, tx_offset;
static bool was_connected;
static uint64_t next_publication;
unsigned r2_usb_event_budget;

static void usb_service(r2_probe_protocol *probe, const r2_encoder encoders[2],
    uint64_t sequence, uint64_t captured, bool healthy) {
    /* Zero timeout AND <=4 SDK events. A finite queue alone would not bound
     * a drain loop that IRQs can keep refilling. See usb_task_budget.h.
     * RX/TX each <=64 bytes per completed safety cycle. */
    r2_usb_event_budget=4;
    tud_task_ext(0,false);
    bool connected=tud_cdc_connected();
    if (connected!=was_connected) {
        r2_probe_disconnect(probe);
        parser=(r2_wire_parser){0};
        tx_length=tx_offset=0; next_publication=0;
        was_connected=connected;
    }
    if (!connected) return;
    uint8_t rx[64];
    uint32_t received=tud_cdc_read(rx,sizeof(rx));
    for (uint32_t i=0; i<received; ++i) {
        r2_frame request, reply;
        if (!r2_wire_feed(&parser,rx[i],&request)) continue;
        uint64_t received_us=time_us_64();
        /* A STOP always latches, even if its ACK cannot be queued. Other
         * requests wait for a reply slot and cannot fill an unbounded queue. */
        if (tx_length && request.type!=R2_STOP) continue;
        if (r2_probe_handle(probe,&request,received_us,time_us_64(),&reply) && !tx_length) {
            tx_length=r2_wire_encode(&reply,tx); tx_offset=0;
        }
    }
    if (!tx_length && probe->session_id && captured>=next_publication) {
        r2_frame reply;
        r2_probe_feedback(probe,encoders,sequence,healthy,&reply);
        tx_length=r2_wire_encode(&reply,tx); tx_offset=0;
        next_publication=captured+20000;
    }
    if (tx_length) {
        uint32_t count=(uint32_t)(tx_length-tx_offset);
        uint32_t available=tud_cdc_write_available();
        if (count>available) count=available;
        if (count>64) count=64;
        if (count) {
            tx_offset+=tud_cdc_write(tx+tx_offset,count);
            (void)tud_cdc_write_flush();
        }
        if (tx_offset==tx_length) tx_length=tx_offset=0;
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
    r2_probe_protocol probe;
    r2_probe_init(&probe,boot,board.id,config_hash,r2b4_step_pm);
    r2_encoder encoders[2] = {0};
    bool fault=false;
    watchdog_enable(50, false);
    deadline=time_us_64();
    while (true) {
        motor_low();
        uint64_t now=time_us_64();
        if (now < deadline) { tight_loop_contents(); continue; }
        if (now-deadline > 1000) {
            fault=true; r2_probe_fault(&probe,R2_TIMING_FAULT);
        }
        uint32_t raw[2] = {0};
        uint64_t edge[2] = {0};
        bool healthy = snapshot(pio, 0, &raw[0], &edge[0]);
        healthy = snapshot(pio, 1, &raw[1], &edge[1]) && healthy;
        healthy = healthy && !pio_interrupt_get(pio,0) && !pio_interrupt_get(pio,1)
            && !pio_interrupt_get(pio1,0) && !pio_interrupt_get(pio1,1);
        uint64_t captured=time_us_64();
        r2_encoder paired[2] = {encoders[0], encoders[1]};
        for (uint i=0; i<2 && healthy; ++i)
            healthy = r2_encoder_update(&paired[i], raw[i], captured, edge[i],
                r2b4_metres_per_count[i], r2b4_encoder_polarity[i]);
        if (healthy) { encoders[0]=paired[0]; encoders[1]=paired[1]; }
        else { fault=true; r2_probe_fault(&probe,R2_ACQUISITION_FAULT); }
        usb_service(&probe,encoders,sequence,captured,!fault);
        motor_low();
        /* A completed LOW safety cycle may feed even in a latched fault.
         * Communication cannot feed an independently stalled acquisition. */
        watchdog_update();
        if (sequence<UINT64_MAX) ++sequence;
        else { fault=true; r2_probe_fault(&probe,R2_TIMING_FAULT); }
        deadline += 1000;
        if (deadline <= captured) deadline=captured+1000;
    }
}
