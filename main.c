#ifndef F_CPU
#define F_CPU 20000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>

#define DQ_PIN_bm       PIN6_bm
#define TMP117_ADDR     0x48u
#define TMP117_REG_TEMP 0x00u

/* 仮の64bit ROM ID (Family 0x28 = DS18B20) + CRCは起動時に算出 */
static uint8_t rom_id[8] = {
    0x28u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x00u
};

static uint8_t scratchpad[9] = {
    0x90u, 0x01u, 0x4Bu, 0x46u, 0x7Fu, 0xFFu, 0x00u, 0x10u, 0x00u
};

static volatile uint16_t tmp117_raw_cache = 0x0C80u; /* 25.00°C * 128 */
static volatile uint8_t  convert_pending  = 0;

static inline void dq_release(void) {
    PORTA.DIRCLR = DQ_PIN_bm;
    PORTA.OUTCLR = DQ_PIN_bm;
}

static inline void dq_drive_low(void) {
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

static void twi0_init_100k(void) {
    /* 20MHz基準の目安分周（実機でSCL波形・プルアップ確認） */
    TWI0.MBAUD = 95;
    TWI0.MCTRLA = TWI_ENABLE_bm;
    TWI0.MSTATUS = TWI_BUSSTATE_IDLE_gc;
}

static uint8_t twi0_read_tmp117_raw(uint16_t *out_raw) {
    /* レジスタポインタ指定 (0x00) */
    TWI0.MADDR = (uint8_t)(TMP117_ADDR << 1);
    uint16_t guard = 0;
    while (!(TWI0.MSTATUS & (TWI_WIF_bm | TWI_BUSERR_bm))) {
        if (++guard > 2000) return 0;
    }
    if (TWI0.MSTATUS & (TWI_BUSERR_bm | TWI_RXACK_bm)) {
        TWI0.MCTRLB = TWI_MCMD_STOP_gc;
        return 0;
    }
    TWI0.MDATA = TMP117_REG_TEMP;
    guard = 0;
    while (!(TWI0.MSTATUS & (TWI_WIF_bm | TWI_BUSERR_bm))) {
        if (++guard > 2000) return 0;
    }

    /* Repeated START で2バイト読み出し */
    TWI0.MADDR = (uint8_t)((TMP117_ADDR << 1) | 0x01u);
    guard = 0;
    while (!(TWI0.MSTATUS & (TWI_RIF_bm | TWI_BUSERR_bm))) {
        if (++guard > 2000) return 0;
    }
    if (TWI0.MSTATUS & (TWI_BUSERR_bm | TWI_RXACK_bm)) {
        TWI0.MCTRLB = TWI_MCMD_STOP_gc;
        return 0;
    }
    uint8_t msb = TWI0.MDATA;
    TWI0.MCTRLB = TWI_ACKACT_ACK_gc | TWI_MCMD_RECVTRANS_gc;

    guard = 0;
    while (!(TWI0.MSTATUS & (TWI_RIF_bm | TWI_BUSERR_bm))) {
        if (++guard > 2000) return 0;
    }
    uint8_t lsb = TWI0.MDATA;
    TWI0.MCTRLB = TWI_ACKACT_NACK_gc | TWI_MCMD_STOP_gc;

    *out_raw = (uint16_t)(((uint16_t)msb << 8) | lsb);
    return 1;
}

static void update_scratchpad_from_tmp117(void) {
    /* TMP117: 0.0078125°C/LSB (1/128) -> DS18B20: 0.0625°C/LSB (1/16) => >> 3 */
    int16_t raw_s = (int16_t)tmp117_raw_cache;
    int16_t ds_raw = raw_s / 8;
    scratchpad[0] = (uint8_t)(ds_raw & 0xFF);
    scratchpad[1] = (uint8_t)((ds_raw >> 8) & 0xFF);
    scratchpad[8] = crc8_maxim(scratchpad, 8);
}

static uint8_t wait_reset_pulse(void) {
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

static uint8_t read_bit_slot(void) {
    while (PORTA.IN & DQ_PIN_bm) {
    }
    _delay_us(30);
    uint8_t bit = (PORTA.IN & DQ_PIN_bm) ? 1u : 0u;
    while (!(PORTA.IN & DQ_PIN_bm)) {
    }
    return bit;
}

static uint8_t read_byte(void) {
    uint8_t v = 0;
    for (uint8_t i = 0; i < 8; i++) {
        if (read_bit_slot()) {
            v |= (uint8_t)(1u << i);
        }
    }
    return v;
}

static void write_bit_slot(uint8_t bit) {
    while (PORTA.IN & DQ_PIN_bm) {
    }
    if (!bit) {
        _delay_us(5);
        dq_drive_low();
        _delay_us(35);
        dq_release();
    }
    while (!(PORTA.IN & DQ_PIN_bm)) {
    }
}

static void write_byte(uint8_t v) {
    for (uint8_t i = 0; i < 8; i++) {
        write_bit_slot((v >> i) & 0x01u);
    }
}

static uint8_t match_rom(void) {
    for (uint8_t byte_idx = 0; byte_idx < 8; byte_idx++) {
        uint8_t expected = rom_id[byte_idx];
        for (uint8_t bit_idx = 0; bit_idx < 8; bit_idx++) {
            uint8_t master_bit = read_bit_slot();
            uint8_t my_bit = (expected >> bit_idx) & 0x01u;
            if (master_bit != my_bit) {
                return 0;
            }
        }
    }
    return 1;
}

static void search_rom(void) {
    for (uint8_t byte_idx = 0; byte_idx < 8; byte_idx++) {
        uint8_t b = rom_id[byte_idx];
        for (uint8_t bit_idx = 0; bit_idx < 8; bit_idx++) {
            uint8_t bit = (b >> bit_idx) & 0x01u;
            write_bit_slot(bit);       /* true bit */
            write_bit_slot(!bit);      /* complement bit */
            (void)read_bit_slot();     /* master direction */
        }
    }
}

int main(void) {
    clock_init_max();
    dq_release();
    twi0_init_100k();

    rom_id[7] = crc8_maxim(rom_id, 7);
    update_scratchpad_from_tmp117();

    for (;;) {
        if (convert_pending) {
            uint16_t raw = 0;
            if (twi0_read_tmp117_raw(&raw)) {
                tmp117_raw_cache = raw;
                update_scratchpad_from_tmp117();
            }
            convert_pending = 0;
        }

        if (!wait_reset_pulse()) {
            continue;
        }
        _delay_us(30);
        dq_drive_low();
        _delay_us(140);
        dq_release();

        uint8_t rom_cmd = read_byte();
        uint8_t selected = 0;

        if (rom_cmd == 0xCCu) {          /* SKIP ROM */
            selected = 1;
        } else if (rom_cmd == 0x33u) {   /* READ ROM */
            for (uint8_t i = 0; i < 8; i++) {
                write_byte(rom_id[i]);
            }
            continue;
        } else if (rom_cmd == 0x55u) {   /* MATCH ROM */
            selected = match_rom();
        } else if (rom_cmd == 0xF0u) {   /* SEARCH ROM */
            search_rom();
            continue;
        } else {
            continue;
        }

        if (!selected) {
            continue;
        }

        uint8_t fn_cmd = read_byte();
        if (fn_cmd == 0x44u) {          /* CONVERT T */
            convert_pending = 1;
        } else if (fn_cmd == 0xBEu) {   /* READ SCRATCHPAD */
            for (uint8_t i = 0; i < 9; i++) {
                write_byte(scratchpad[i]);
            }
        }
    }
}
