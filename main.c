#ifndef F_CPU
#define F_CPU 20000000UL
#endif

#include <avr/io.h>
#include <stdint.h>

/* ---------------- ピン・定数定義 ---------------- */
#define DQ_PIN_bm        PIN6_bm
#define TMP117_ADDR      0x48u
#define TMP117_REG_TEMP  0x00u
#define TMP117_REG_CFG   0x01u

/* TMP117 Configuration: MOD=11 (One-Shot) */
#define TMP117_CFG_1AVG  0x0C00u /* 約15.5ms (9bit DS18B20用) */
#define TMP117_CFG_8AVG  0x0C20u /* 約125ms  (10-12bit用) */

/* EEPROM 保存レイアウト */
#define EE_MAGIC         0xA5u
#define EE_DEFAULT_TH    0x4Bu   /* +75°C */
#define EE_DEFAULT_TL    0xC9u   /* -55°C (0〜-10°C運用で初期誤アラーム防止) */
#define EE_DEFAULT_CFG   0x7Fu   /* 12-bit */

/* TCB0: F_CPU/2 = 10MHz (10 ticks = 1us, 最大6553us) */
#define US_TO_TCB(us)    ((uint16_t)((us) * 10u))

/* TCA0: F_CPU/1024 = 19531.25Hz (約51.2us/tick, 最大約3.35s) */
#define MS_TO_TCA(ms)    ((uint16_t)(((uint32_t)(ms) * 19531UL) / 1000UL))

/* ---------------- 1-Wire 状態 ---------------- */
typedef enum {
    OW_OK = 0,
    OW_RESET,
    OW_TIMEOUT
} ow_status_t;

static uint8_t rom_id[8];
static uint8_t scratchpad[9] = {
    0x50u, 0x05u,              /* +85.0°C (DS18B20 POR値) */
    EE_DEFAULT_TH,
    EE_DEFAULT_TL,
    EE_DEFAULT_CFG,
    0xFFu, 0x0Cu, 0x10u,       /* Reserved (Maxim DS18B20相当) */
    0x00u
};

static uint8_t  alarm_flag   = 0;
static ow_status_t ow_status = OW_OK;

/* 変換・CRC 分割更新状態 */
static uint8_t  conv_busy        = 0;
static uint16_t conv_start_tca   = 0;
static uint16_t conv_timeout_tca = 0;
static uint8_t  tmp117_req_start = 0;

static uint8_t  pend_t[2];
static uint8_t  crc_pending = 0;
static uint8_t  crc_idx     = 0;
static uint8_t  crc_acc     = 0;

/* ---------------- TWI0 (TMP117) 非ブロッキング状態 ---------------- */
typedef enum {
    TWI_ST_IDLE = 0,
    TWI_ST_TX,
    TWI_ST_RX_ADDR,
    TWI_ST_RX_LSB
} twi_state_t;

typedef enum {
    TWI_OP_NONE = 0,
    TWI_OP_WR_CFG,
    TWI_OP_RD_CFG,
    TWI_OP_RD_TEMP
} twi_op_t;

typedef enum {
    TMP_PH_IDLE = 0,
    TMP_PH_WAIT_READY,
    TMP_PH_REQ_TEMP,
    TMP_PH_RETRY_WR
} tmp_phase_t;

static twi_state_t twi_state   = TWI_ST_IDLE;
static twi_op_t    twi_op      = TWI_OP_NONE;
static tmp_phase_t tmp_phase   = TMP_PH_IDLE;

static uint8_t  twi_tx_buf[3];
static uint8_t  twi_tx_len     = 0;
static uint8_t  twi_tx_idx     = 0;
static uint8_t  twi_rx_buf[2];
static uint8_t  twi_rx_len     = 0;

static uint16_t twi_step_tca   = 0;
static uint16_t twi_busy_tca   = 0;
static uint8_t  twi_busy_armed = 0;
static uint16_t tmp_poll_tca   = 0;
static uint8_t  tmp_retry      = 0;

/* ---------------- 基本ヘルパ ---------------- */
static inline void dq_release(void) {
    PORTA.DIRCLR = DQ_PIN_bm;
    PORTA.OUTCLR = DQ_PIN_bm;
}

static inline void dq_drive_low(void) {
    PORTA.OUTCLR = DQ_PIN_bm;
    PORTA.DIRSET = DQ_PIN_bm;
}

static void delay_tcb_us(uint16_t us) {
    uint16_t start = TCB0.CNT;
    uint16_t ticks = US_TO_TCB(us);
    while ((uint16_t)(TCB0.CNT - start) < ticks) {
    }
}

static uint8_t crc8_update(uint8_t crc, uint8_t in) {
    for (uint8_t b = 0; b < 8; b++) {
        uint8_t mix = (crc ^ in) & 0x01u;
        crc >>= 1;
        if (mix) {
            crc ^= 0x8Cu;
        }
        in >>= 1;
    }
    return crc;
}

static uint8_t crc8_maxim(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc = crc8_update(crc, data[i]);
    }
    return crc;
}

static uint8_t normalize_cfg(uint8_t cfg) {
    /* DS18B20 Config: bit7=0, bit6:5=R1:R0, bit4:0=1 */
    return (uint8_t)((cfg & 0x60u) | 0x1Fu);
}

static void update_alarm_from_sp(void) {
    int16_t ds_raw = (int16_t)(((uint16_t)scratchpad[1] << 8) | scratchpad[0]);
    int8_t  t_int  = (int8_t)((uint16_t)ds_raw >> 4);
    int8_t  th     = (int8_t)scratchpad[2];
    int8_t  tl     = (int8_t)scratchpad[3];
    alarm_flag = (t_int >= th || t_int <= tl) ? 1u : 0u;
}

static uint16_t conv_timeout_for_cfg(uint8_t cfg) {
    switch (cfg & 0x60u) {
        case 0x00u: return MS_TO_TCA(94);   /*  9-bit */
        case 0x20u: return MS_TO_TCA(188);  /* 10-bit */
        case 0x40u: return MS_TO_TCA(375);  /* 11-bit */
        default:    return MS_TO_TCA(750);  /* 12-bit */
    }
}

static int16_t tmp117_to_ds18b20(int16_t raw, uint8_t cfg) {
    /* DS18B20 仕様範囲 [-55°C, +125°C] にクランプ */
    if (raw > (int16_t)(125 * 128)) {
        raw = (int16_t)(125 * 128);
    } else if (raw < (int16_t)(-55 * 128)) {
        raw = (int16_t)(-55 * 128);
    }

    /* 1/128°C -> 1/16°C (四捨五入) */
    int16_t ds = (raw >= 0) ? (int16_t)((raw + 4) / 8)
                            : (int16_t)((raw - 4) / 8);

    /* 分解能に応じて不要な下位ビットを 0 マスク */
    switch (cfg & 0x60u) {
        case 0x00u: ds = (int16_t)(ds & (int16_t)~0x0007); break;
        case 0x20u: ds = (int16_t)(ds & (int16_t)~0x0003); break;
        case 0x40u: ds = (int16_t)(ds & (int16_t)~0x0001); break;
        default:    break;
    }
    return ds;
}

/* ---------------- 初期化 ---------------- */
static void clock_init_max(void) {
    CCP = CCP_IOREG_gc;
    CLKCTRL.MCLKCTRLB = 0; /* プリスケーラ解除 (OSCCFG 20MHz fuse 前提) */
}

static void timers_init(void) {
    /* TCB0: フリーラン 10MHz (CCMP=0xFFFF が必須) */
    TCB0.CTRLB = 0;
    TCB0.CCMP  = 0xFFFFu;
    TCB0.CNT   = 0;
    TCB0.CTRLA = TCB_CLKSEL_CLKDIV2_gc | TCB_ENABLE_bm;

    /* TCA0: フリーラン 19.531kHz */
    TCA0.SINGLE.PER   = 0xFFFFu;
    TCA0.SINGLE.CNT   = 0;
    TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV1024_gc | TCA_SINGLE_ENABLE_bm;
}

static void twi0_reset_bus(void) {
    TWI0.MCTRLA  = 0;
    TWI0.MSTATUS = TWI_BUSERR_bm | TWI_ARBLOST_bm |
                   TWI_WIF_bm | TWI_RIF_bm | TWI_BUSSTATE_IDLE_gc;
    TWI0.MBAUD   = 92; /* 20MHz / 100kHz 目安 (trise≈300ns) */
    TWI0.MCTRLA  = TWI_ENABLE_bm;
    twi_state      = TWI_ST_IDLE;
    twi_op         = TWI_OP_NONE;
    twi_busy_armed = 0;
}

static void init_rom_id(void) {
    rom_id[0] = 0x28u; /* DS18B20 Family Code */
    rom_id[1] = SIGROW.SERNUM0;
    rom_id[2] = SIGROW.SERNUM1;
    rom_id[3] = SIGROW.SERNUM2;
    rom_id[4] = SIGROW.SERNUM3;
    rom_id[5] = SIGROW.SERNUM4;
    rom_id[6] = SIGROW.SERNUM5;
    rom_id[7] = crc8_maxim(rom_id, 7);
}

/* ---------------- 内蔵 EEPROM (TH / TL / Config) ---------------- */
static inline uint8_t eep_is_busy(void) {
    return (NVMCTRL.STATUS & NVMCTRL_EEBUSY_bm) ? 1u : 0u;
}

static void eeprom_load_config(void) {
    while (eep_is_busy()) {
    }
    const volatile uint8_t *ee = (const volatile uint8_t *)EEPROM_START;
    uint8_t magic = ee[0];
    uint8_t th    = ee[1];
    uint8_t tl    = ee[2];
    uint8_t cfg   = ee[3];
    uint8_t sum   = ee[4];

    if (magic == EE_MAGIC && (uint8_t)(magic ^ th ^ tl ^ cfg) == sum) {
        scratchpad[2] = th;
        scratchpad[3] = tl;
        scratchpad[4] = normalize_cfg(cfg);
    } else {
        scratchpad[2] = EE_DEFAULT_TH;
        scratchpad[3] = EE_DEFAULT_TL;
        scratchpad[4] = EE_DEFAULT_CFG;
    }
    update_alarm_from_sp();
    scratchpad[8] = crc8_maxim(scratchpad, 8);
    if (crc_pending) {
        crc_idx = 0;
        crc_acc = 0;
    }
}

static void eeprom_save_config(uint8_t th, uint8_t tl, uint8_t cfg) {
    if (eep_is_busy()) {
        return;
    }
    cfg = normalize_cfg(cfg);
    CCP = CCP_SPM_gc;
    NVMCTRL.CTRLA = NVMCTRL_CMD_PAGEBUFCLR_gc;

    volatile uint8_t *ee = (volatile uint8_t *)EEPROM_START;
    ee[0] = EE_MAGIC;
    ee[1] = th;
    ee[2] = tl;
    ee[3] = cfg;
    ee[4] = (uint8_t)(EE_MAGIC ^ th ^ tl ^ cfg);

    CCP = CCP_SPM_gc;
    NVMCTRL.CTRLA = NVMCTRL_CMD_PAGEERASEWRITE_gc;
}

/* ---------------- TWI0 (TMP117) 非ブロッキング制御 ---------------- */
static uint8_t twi_bus_ready(void) {
    if ((TWI0.MSTATUS & TWI_BUSSTATE_gm) != TWI_BUSSTATE_BUSY_gc) {
        twi_busy_armed = 0;
        return 1u;
    }
    if (!twi_busy_armed) {
        twi_busy_armed = 1u;
        twi_busy_tca   = TCA0.SINGLE.CNT;
    } else if ((uint16_t)(TCA0.SINGLE.CNT - twi_busy_tca) >= MS_TO_TCA(20)) {
        twi0_reset_bus();
        return 1u;
    }
    return 0u;
}

static void twi_start_op(twi_op_t op, uint16_t cfg_val) {
    twi_op     = op;
    twi_tx_idx = 0;

    if (op == TWI_OP_WR_CFG) {
        twi_tx_buf[0] = TMP117_REG_CFG;
        twi_tx_buf[1] = (uint8_t)(cfg_val >> 8);
        twi_tx_buf[2] = (uint8_t)(cfg_val & 0xFFu);
        twi_tx_len    = 3;
        twi_rx_len    = 0;
    } else if (op == TWI_OP_RD_CFG) {
        twi_tx_buf[0] = TMP117_REG_CFG;
        twi_tx_len    = 1;
        twi_rx_len    = 2;
    } else {
        twi_tx_buf[0] = TMP117_REG_TEMP;
        twi_tx_len    = 1;
        twi_rx_len    = 2;
    }

    twi_step_tca = TCA0.SINGLE.CNT;
    twi_state    = TWI_ST_TX;
    TWI0.MADDR   = (uint8_t)(TMP117_ADDR << 1);
}

static void twi_fail(void) {
    twi_op_t failed_op = twi_op;
    twi0_reset_bus();

    if (failed_op == TWI_OP_WR_CFG) {
        if (tmp_retry < 2u) {
            tmp_retry++;
            tmp_poll_tca = TCA0.SINGLE.CNT;
            tmp_phase    = TMP_PH_RETRY_WR;
        } else {
            tmp_phase = TMP_PH_IDLE;
        }
    } else if (failed_op == TWI_OP_RD_CFG) {
        if (tmp_retry < 2u) {
            tmp_retry++;
            tmp_poll_tca = TCA0.SINGLE.CNT;
            tmp_phase    = TMP_PH_WAIT_READY;
        } else {
            tmp_phase = TMP_PH_IDLE;
        }
    } else if (failed_op == TWI_OP_RD_TEMP) {
        if (tmp_retry < 2u) {
            tmp_retry++;
            tmp_phase = TMP_PH_REQ_TEMP;
        } else {
            tmp_phase = TMP_PH_IDLE;
        }
    }
}

static void twi_done_ok(void) {
    twi_op_t done_op = twi_op;
    twi_op    = TWI_OP_NONE;
    twi_state = TWI_ST_IDLE;

    if (done_op == TWI_OP_WR_CFG) {
        tmp_retry    = 0;
        tmp_poll_tca = TCA0.SINGLE.CNT;
        tmp_phase    = TMP_PH_WAIT_READY;
    } else if (done_op == TWI_OP_RD_CFG) {
        if (twi_rx_buf[0] & 0x20u) { /* Data_Ready (bit13) */
            tmp_retry = 0;
            tmp_phase = TMP_PH_REQ_TEMP;
        } else {
            tmp_poll_tca = TCA0.SINGLE.CNT;
            tmp_phase    = TMP_PH_WAIT_READY;
        }
    } else if (done_op == TWI_OP_RD_TEMP) {
        int16_t raw = (int16_t)(((uint16_t)twi_rx_buf[0] << 8) | twi_rx_buf[1]);
        tmp_phase = TMP_PH_IDLE;
        if (raw != (int16_t)0x8000) { /* TMP117 POR 無効値を除外 */
            int16_t ds_raw = tmp117_to_ds18b20(raw, scratchpad[4]);
            pend_t[0]   = (uint8_t)(ds_raw & 0xFF);
            pend_t[1]   = (uint8_t)((uint16_t)ds_raw >> 8);
            crc_acc     = 0;
            crc_idx     = 0;
            crc_pending = 1u;
        } else {
            conv_busy = 0;
        }
    }
}

static void twi_service(void) {
    if (twi_state == TWI_ST_IDLE) {
        return;
    }
    if ((uint16_t)(TCA0.SINGLE.CNT - twi_step_tca) >= MS_TO_TCA(20)) {
        twi_fail();
        return;
    }

    uint8_t st = TWI0.MSTATUS;
    switch (twi_state) {
        case TWI_ST_TX:
            if (!(st & (TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm))) {
                break;
            }
            if (st & (TWI_BUSERR_bm | TWI_ARBLOST_bm | TWI_RXACK_bm)) {
                twi_fail();
                break;
            }
            twi_step_tca = TCA0.SINGLE.CNT;
            if (twi_tx_idx < twi_tx_len) {
                TWI0.MDATA = twi_tx_buf[twi_tx_idx++];
            } else if (twi_rx_len > 0) {
                twi_state  = TWI_ST_RX_ADDR;
                TWI0.MADDR = (uint8_t)((TMP117_ADDR << 1) | 0x01u); /* Repeated START */
            } else {
                TWI0.MCTRLB = TWI_MCMD_STOP_gc;
                twi_done_ok();
            }
            break;

        case TWI_ST_RX_ADDR:
            if (!(st & (TWI_RIF_bm | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm))) {
                break;
            }
            if ((st & (TWI_BUSERR_bm | TWI_ARBLOST_bm | TWI_WIF_bm)) || !(st & TWI_RIF_bm)) {
                twi_fail();
                break;
            }
            twi_rx_buf[0] = TWI0.MDATA;
            TWI0.MCTRLB   = TWI_ACKACT_ACK_gc | TWI_MCMD_RECVTRANS_gc;
            twi_step_tca  = TCA0.SINGLE.CNT;
            twi_state     = TWI_ST_RX_LSB;
            break;

        case TWI_ST_RX_LSB:
            if (!(st & (TWI_RIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm))) {
                break;
            }
            if (st & (TWI_BUSERR_bm | TWI_ARBLOST_bm)) {
                twi_fail();
                break;
            }
            twi_rx_buf[1] = TWI0.MDATA;
            TWI0.MCTRLB   = TWI_ACKACT_NACK_gc | TWI_MCMD_STOP_gc;
            twi_done_ok();
            break;

        default:
            twi_state = TWI_ST_IDLE;
            break;
    }
}

static void bg_service(void) {
    /* 1) CRC-8 は 1バイト/回 で分割計算（Read Slot 15us 応答を確保） */
    if (crc_pending) {
        uint8_t b = (crc_idx < 2u) ? pend_t[crc_idx] : scratchpad[crc_idx];
        crc_acc = crc8_update(crc_acc, b);
        crc_idx++;
        if (crc_idx >= 8u) {
            scratchpad[0] = pend_t[0];
            scratchpad[1] = pend_t[1];
            scratchpad[8] = crc_acc;
            update_alarm_from_sp(scratchpad);
            crc_pending = 0;
            conv_busy   = 0;
        }
        return;
    }

    /* 2) TWI0 進行中ステップを1つだけ進める */
    twi_service();

    /* 3) TMP117 要求・ポーリング遷移 */
    if (twi_state == TWI_ST_IDLE && twi_bus_ready()) {
        if (tmp117_req_start) {
            uint16_t cfg_val = ((scratchpad[4] & 0x60u) == 0x00u)
                               ? TMP117_CFG_1AVG
                               : TMP117_CFG_8AVG;
            tmp117_req_start = 0;
            tmp_retry        = 0;
            twi_start_op(TWI_OP_WR_CFG, cfg_val);
        } else if (tmp_phase == TMP_PH_RETRY_WR) {
            if ((uint16_t)(TCA0.SINGLE.CNT - tmp_poll_tca) >= MS_TO_TCA(10)) {
                uint16_t cfg_val = ((scratchpad[4] & 0x60u) == 0x00u)
                                   ? TMP117_CFG_1AVG
                                   : TMP117_CFG_8AVG;
                twi_start_op(TWI_OP_WR_CFG, cfg_val);
            }
        } else if (tmp_phase == TMP_PH_WAIT_READY) {
            if ((uint16_t)(TCA0.SINGLE.CNT - tmp_poll_tca) >= MS_TO_TCA(10)) {
                twi_start_op(TWI_OP_RD_CFG, 0);
            }
        } else if (tmp_phase == TMP_PH_REQ_TEMP) {
            twi_start_op(TWI_OP_RD_TEMP, 0);
        }
    }

    /* 4) I2C 不調時にマスターの変換待ちポーリングが固まらないよう上限で解除 */
    if (conv_busy && (uint16_t)(TCA0.SINGLE.CNT - conv_start_tca) >= conv_timeout_tca) {
        conv_busy = 0;
    }
}

/* ---------------- 1-Wire 物理層 ---------------- */
static uint8_t wait_high_cap(uint16_t start_tcb, uint16_t max_us) {
    uint16_t ticks = US_TO_TCB(max_us);
    while (!(PORTA.IN & DQ_PIN_bm)) {
        if ((uint16_t)(TCB0.CNT - start_tcb) >= ticks) {
            return 0u; /* 短絡/異常Low */
        }
    }
    return 1u;
}

static uint8_t ow_wait_high_or_reset(uint16_t t_fall) {
    while (!(PORTA.IN & DQ_PIN_bm)) {
        if ((uint16_t)(TCB0.CNT - t_fall) >= US_TO_TCB(400)) {
            if (wait_high_cap(t_fall, 2500u)) {
                ow_status = OW_RESET;
            } else {
                ow_status = OW_TIMEOUT;
            }
            return 1u;
        }
    }
    return 0u;
}

static uint8_t ow_wait_reset_idle(void) {
    for (;;) {
        while (PORTA.IN & DQ_PIN_bm) {
            bg_service();
        }
        uint16_t t0 = TCB0.CNT;
        /* ごく短いノイズスパイク除去 */
        if (PORTA.IN & DQ_PIN_bm) {
            continue;
        }
        while (!(PORTA.IN & DQ_PIN_bm)) {
            if ((uint16_t)(TCB0.CNT - t0) >= US_TO_TCB(400)) {
                if (wait_high_cap(t0, 2500u)) {
                    return 1u;
                }
                break;
            }
        }
    }
}

static uint8_t ow_send_presence(void) {
    delay_tcb_us(25);    /* tPDH: 15-60us */
    dq_drive_low();
    delay_tcb_us(120);   /* tPDL: 60-240us */
    dq_release();
    delay_tcb_us(3);     /* 立ち上がり待ち */

    /* 他ノードの Presence が残っている場合を考慮 */
    if (!wait_high_cap(TCB0.CNT, 200u)) {
        return 0u;
    }
    return 1u;
}

static uint8_t ow_wait_falling_timeout(void) {
    uint16_t t_idle = TCA0.SINGLE.CNT;
    while (PORTA.IN & DQ_PIN_bm) {
        if ((uint16_t)(TCA0.SINGLE.CNT - t_idle) >= MS_TO_TCA(50)) {
            ow_status = OW_TIMEOUT;
            return 0u;
        }
    }
    return 1u;
}

static uint8_t ow_read_bit(void) {
    if (!ow_wait_falling_timeout()) {
        return 0u;
    }
    uint16_t t0 = TCB0.CNT;
    while ((uint16_t)(TCB0.CNT - t0) < US_TO_TCB(28)) {
    }
    uint8_t bit = (PORTA.IN & DQ_PIN_bm) ? 1u : 0u;
    (void)ow_wait_high_or_reset(t0);
    return bit;
}

static uint8_t ow_read_byte(void) {
    uint8_t v = 0;
    for (uint8_t i = 0; i < 8; i++) {
        uint8_t bit = ow_read_bit();
        if (ow_status != OW_OK) {
            return 0u;
        }
        if (bit) {
            v |= (uint8_t)(1u << i);
        }
    }
    return v;
}

static void ow_write_bit(uint8_t bit) {
    if (!ow_wait_falling_timeout()) {
        return;
    }
    uint16_t t0 = TCB0.CNT;
    if (!bit) {
        dq_drive_low();
        while ((uint16_t)(TCB0.CNT - t0) < US_TO_TCB(35)) {
        }
        dq_release();
        delay_tcb_us(3);
    }
    (void)ow_wait_high_or_reset(t0);
}

static void ow_write_byte(uint8_t v) {
    for (uint8_t i = 0; i < 8; i++) {
        ow_write_bit((uint8_t)((v >> i) & 0x01u));
        if (ow_status != OW_OK) {
            return;
        }
    }
}

static void ow_poll_busy_bit(void) {
    for (;;) {
        while (PORTA.IN & DQ_PIN_bm) {
            bg_service();
        }
        uint16_t t0 = TCB0.CNT;
        if (conv_busy || eep_is_busy()) {
            dq_drive_low();
            while ((uint16_t)(TCB0.CNT - t0) < US_TO_TCB(30)) {
            }
            dq_release();
            delay_tcb_us(3);
        }
        if (ow_wait_high_or_reset(t0)) {
            return; /* Reset 検出で復帰 */
        }
    }
}

/* ---------------- 1-Wire ROM / ファンクション ---------------- */
static uint8_t ow_match_rom(void) {
    for (uint8_t byte_idx = 0; byte_idx < 8; byte_idx++) {
        uint8_t expected = rom_id[byte_idx];
        for (uint8_t bit_idx = 0; bit_idx < 8; bit_idx++) {
            uint8_t mbit = ow_read_bit();
            if (ow_status != OW_OK) {
                return 0u;
            }
            if (mbit != ((expected >> bit_idx) & 0x01u)) {
                return 0u;
            }
        }
    }
    return 1u;
}

static void ow_search_rom(uint8_t alarm_only) {
    if (alarm_only && !alarm_flag) {
        return; /* アラーム非該当なら完全沈黙 */
    }
    for (uint8_t byte_idx = 0; byte_idx < 8; byte_idx++) {
        uint8_t b = rom_id[byte_idx];
        for (uint8_t bit_idx = 0; bit_idx < 8; bit_idx++) {
            uint8_t bit = (uint8_t)((b >> bit_idx) & 0x01u);
            ow_write_bit(bit);
            if (ow_status != OW_OK) return;
            ow_write_bit((uint8_t)!bit);
            if (ow_status != OW_OK) return;
            uint8_t dir = ow_read_bit();
            if (ow_status != OW_OK) return;
            if (dir != bit) {
                return; /* 他ノード側へ分岐したので Reset まで沈黙 */
            }
        }
    }
}

static void start_conversion(void) {
    crc_pending      = 0;
    conv_busy        = 1u;
    conv_start_tca   = TCA0.SINGLE.CNT;
    conv_timeout_tca = conv_timeout_for_cfg(scratchpad[4]);
    tmp117_req_start = 1u;
}

/* ---------------- メイン ---------------- */
int main(void) {
    dq_release();
    clock_init_max();
    timers_init();
    twi0_reset_bus();
    init_rom_id();
    eeprom_load_config();

    for (;;) {
        if (ow_status == OW_RESET) {
            ow_status = OW_OK;
        } else {
            ow_status = OW_OK;
            if (!ow_wait_reset_idle()) {
                continue;
            }
        }

        if (!ow_send_presence()) {
            continue;
        }

        /* ---- ROM コマンドフェーズ ---- */
        uint8_t rom_cmd = ow_read_byte();
        if (ow_status != OW_OK) {
            continue;
        }

        uint8_t selected = 0;
        switch (rom_cmd) {
            case 0xF0u: ow_search_rom(0); continue;     /* SEARCH ROM */
            case 0xECu: ow_search_rom(1); continue;     /* ALARM SEARCH */
            case 0x33u:                                 /* READ ROM */
                for (uint8_t i = 0; i < 8; i++) {
                    ow_write_byte(rom_id[i]);
                    if (ow_status != OW_OK) break;
                }
                selected = (ow_status == OW_OK) ? 1u : 0u;
                break;
            case 0x55u: selected = ow_match_rom(); break; /* MATCH ROM */
            case 0xCCu: selected = 1u; break;             /* SKIP ROM */
            default:    continue;
        }

        if (!selected || ow_status != OW_OK) {
            continue;
        }

        /* ---- ファンクションコマンドフェーズ ---- */
        uint8_t fn_cmd = ow_read_byte();
        if (ow_status != OW_OK) {
            continue;
        }

        switch (fn_cmd) {
            case 0x44u: /* CONVERT T */
                start_conversion();
                ow_poll_busy_bit();
                break;

            case 0xBEu: { /* READ SCRATCHPAD */
                uint8_t snap[9];
                for (uint8_t i = 0; i < 9; i++) {
                    snap[i] = scratchpad[i];
                }
                for (uint8_t i = 0; i < 9; i++) {
                    ow_write_byte(snap[i]);
                    if (ow_status != OW_OK) break;
                }
                break;
            }

            case 0x4Eu: { /* WRITE SCRATCHPAD */
                uint8_t th  = ow_read_byte();
                if (ow_status != OW_OK) break;
                uint8_t tl  = ow_read_byte();
                if (ow_status != OW_OK) break;
                uint8_t cfg = ow_read_byte();
                if (ow_status != OW_OK) break;

                scratchpad[2] = th;
                scratchpad[3] = tl;
                scratchpad[4] = normalize_cfg(cfg);
                update_alarm_from_sp();
                scratchpad[8] = crc8_maxim(scratchpad, 8);
                if (crc_pending) {
                    crc_idx = 0;
                    crc_acc = 0;
                }
                break;
            }

            case 0x48u: /* COPY SCRATCHPAD -> EEPROM */
                eeprom_save_config(scratchpad[2], scratchpad[3], scratchpad[4]);
                ow_poll_busy_bit();
                break;

            case 0xB8u: /* RECALL E2 -> Scratchpad */
                eeprom_load_config();
                ow_poll_busy_bit();
                break;

            case 0xB4u: /* READ POWER SUPPLY (3線式外部給電 = 1) */
                break;

            default:
                break;
        }
    }
}
