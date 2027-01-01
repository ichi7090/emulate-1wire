#include <avr/io.h>
#include <stdint.h>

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
    /* CLKCTRL.MCLKCTRLB の PEN を落として分周なし（fuse 設定依存） */
    CCP = CCP_IOREG_gc;
    CLKCTRL.MCLKCTRLB = 0;
}

int main(void) {
    clock_init_max();

    /* 仮スクラッチパッド: 25.0000°C (0x0190) 相当 + CRC-8 */
    uint8_t scratchpad[9] = {
        0x90, 0x01, 0x4B, 0x46, 0x7F, 0xFF, 0x00, 0x10, 0x00
    };
    scratchpad[8] = crc8_maxim(scratchpad, 8);

    volatile uint8_t crc_out = scratchpad[8];
    for (;;) {
        (void)crc_out;
    }
}
