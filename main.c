#ifndef F_CPU
#define F_CPU 20000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>

#define DQ_PIN_bm PIN6_bm

static inline void dq_release(void) {
    /* Hi-Z（入力）に戻してバス側プルアップに委ねる */
    PORTA.DIRCLR = DQ_PIN_bm;
    PORTA.OUTCLR = DQ_PIN_bm;
}

static inline void dq_drive_low(void) {
    /* オープンドレイン相当の Low 駆動 */
    PORTA.OUTCLR = DQ_PIN_bm;
    PORTA.DIRSET = DQ_PIN_bm;
}

static uint8_t crc8_maxim(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        uint8_t in = data[i];
        for (uint8_t b = 0; b < 8; b++) {
            uint8_t mix = (crc ^ in) & 0x01u;
            crc >>= 1;
            if (mix) {
                crc ^= 0x8Cu;
            }
            in >>= 1;
        }
    }
    return crc;
}

static void clock_init_max(void) {
    CCP = CCP_IOREG_gc;
    CLKCTRL.MCLKCTRLB = 0;
}

static uint8_t wait_reset_pulse(void) {
    /* Low 開始待ち */
    while (PORTA.IN & DQ_PIN_bm) {
    }

    uint16_t low_us = 0;
    while (!(PORTA.IN & DQ_PIN_bm)) {
        _delay_us(10);
        low_us += 10;
        if (low_us > 1000) {
            return 0;
        }
    }
    return (low_us >= 400) ? 1u : 0u;
}

int main(void) {
    clock_init_max();
    dq_release();

    uint8_t scratchpad[9] = {
        0x90, 0x01, 0x4B, 0x46, 0x7F, 0xFF, 0x00, 0x10, 0x00
    };
    scratchpad[8] = crc8_maxim(scratchpad, 8);
    volatile uint8_t crc_out = scratchpad[8];
    (void)crc_out;

    for (;;) {
        if (wait_reset_pulse()) {
            _delay_us(30);
            dq_drive_low();
            _delay_us(140);
            dq_release();
        }
    }
}
