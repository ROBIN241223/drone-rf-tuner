/**
 * @file fc_rftlm.h
 * @brief Binary telemetry / PID-tuning protocol for the RF link (USART3, NRF24L01 UART bridge).
 *
 * Plain C, no HAL: the firmware (rf_link.c) and the PC tuner (tools/rf_tuner) compile this
 * same file, so both ends always agree on the format.
 *
 * Frame: 0xA5 0x5A | type u8 | len u8 | payload[len] | crc16 u16
 *   crc16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len and payload.
 *   All multi-byte fields little-endian. A telemetry frame is 27 bytes, so it fits one
 *   32-byte NRF24 payload.
 *
 * Messages
 *   FC -> PC  RFTLM_TLM      seq u16, t_ms u32, pulse_us[4] u16, roll/pitch/yaw i16 (0.01 deg),
 *                            flags u8 (bit0 armed, bit1 flight output valid)
 *   FC -> PC  RFTLM_PID      axis u8 (0 roll, 1 pitch, 2 yaw), kp, ki, kd f32 (rate loop gains)
 *   FC -> PC  RFTLM_ACK      cmd u8, status u8 (RFTLM_ACK_*), axis u8
 *   PC -> FC  RFTLM_SET_PID  axis u8, kp, ki, kd f32
 *   PC -> FC  RFTLM_GET_PID  (empty) -> FC answers with three RFTLM_PID frames
 *   FC -> PC  RFTLM_DEVICES  total u8, count u8, count x {bus, addr, id, kind} (fc_devscan.h), max 7
 *   FC -> PC  RFTLM_NRFCFG   valid u8, freq_mhz u16, rate_kbps u16, baud u32, rx_addr[5], tx_addr[5]
 *   PC -> FC  RFTLM_GET_DEVICES (empty) -> FC rescans (if disarmed) and sends DEVICES + NRFCFG
 */
#ifndef FC_RFTLM_H
#define FC_RFTLM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "fc_devscan.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RFTLM_SYNC0 0xA5U
#define RFTLM_SYNC1 0x5AU
#define RFTLM_MAX_PAYLOAD 32U
#define RFTLM_OVERHEAD 6U
#define RFTLM_MAX_FRAME (RFTLM_MAX_PAYLOAD + RFTLM_OVERHEAD)

#define RFTLM_TLM 0x01U
#define RFTLM_PID 0x02U
#define RFTLM_ACK 0x03U
#define RFTLM_SET_PID 0x10U
#define RFTLM_GET_PID 0x11U
#define RFTLM_DEVICES 0x04U
#define RFTLM_NRFCFG 0x05U
#define RFTLM_GET_DEVICES 0x12U
#define RFTLM_MAX_DEVICES 6U   /* 2 + 6*4 + 6 = 32 bytes: every frame fits one nRF24 packet */
#define RFTLM_NRFCFG_LEN 19U

#define RFTLM_TLM_LEN 21U
#define RFTLM_PID_LEN 13U
#define RFTLM_ACK_LEN 3U

#define RFTLM_ACK_OK 0U
#define RFTLM_ACK_BAD_VALUE 1U  /* NaN/inf or outside [0, RFTLM_GAIN_MAX] */
#define RFTLM_ACK_BAD_AXIS 2U
#define RFTLM_ACK_BUSY 3U       /* previous request not applied yet */

#define RFTLM_GAIN_MAX 10.0f

#define RFTLM_FLAG_ARMED 0x01U
#define RFTLM_FLAG_OUTPUT_VALID 0x02U

typedef struct {
    uint16_t seq;
    uint32_t t_ms;
    uint16_t pulse_us[4];
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    uint8_t flags;
} rftlm_tlm_t;

typedef struct {
    uint8_t axis;
    float kp;
    float ki;
    float kd;
} rftlm_pid_t;

typedef struct {
    uint8_t cmd;
    uint8_t status;
    uint8_t axis;
} rftlm_ack_t;

/* Byte-wise decoder. Resynchronises on the next 0xA5 0x5A after any bad frame. */
typedef struct {
    uint8_t state;
    uint8_t type;
    uint8_t len;
    uint8_t pos;
    uint8_t payload[RFTLM_MAX_PAYLOAD];
    uint16_t crc_rx;
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t len_errors;
} rftlm_decoder_t;

uint16_t RFTLM_Crc16(const uint8_t *data, size_t len, uint16_t crc);

/* Encoders return the frame length written to out (>= RFTLM_MAX_FRAME bytes), 0 on bad input. */
size_t RFTLM_EncodeTlm(const rftlm_tlm_t *tlm, uint8_t *out);
size_t RFTLM_EncodePid(uint8_t type, const rftlm_pid_t *pid, uint8_t *out); /* RFTLM_PID or RFTLM_SET_PID */
size_t RFTLM_EncodeAck(const rftlm_ack_t *ack, uint8_t *out);
size_t RFTLM_EncodeGetPid(uint8_t *out);
size_t RFTLM_EncodeGetDevices(uint8_t *out);
/* sends at most RFTLM_MAX_DEVICES entries; total says how many were found */
size_t RFTLM_EncodeDevices(const devscan_entry_t *dev, uint32_t total, uint8_t *out);
size_t RFTLM_EncodeNrfCfg(const devscan_nrf_cfg_t *cfg, uint8_t *out);

void RFTLM_DecoderInit(rftlm_decoder_t *dec);
/* Feed one byte; returns true when a complete, CRC-valid frame is in dec->type/len/payload. */
bool RFTLM_DecoderPush(rftlm_decoder_t *dec, uint8_t byte);

bool RFTLM_ParseTlm(const rftlm_decoder_t *dec, rftlm_tlm_t *tlm);
bool RFTLM_ParsePid(const rftlm_decoder_t *dec, rftlm_pid_t *pid); /* RFTLM_PID or RFTLM_SET_PID */
bool RFTLM_ParseAck(const rftlm_decoder_t *dec, rftlm_ack_t *ack);
/* dev must hold RFTLM_MAX_DEVICES; *count = entries in this frame, *total = found on the FC */
bool RFTLM_ParseDevices(const rftlm_decoder_t *dec, devscan_entry_t *dev, uint32_t *count, uint32_t *total);
bool RFTLM_ParseNrfCfg(const rftlm_decoder_t *dec, devscan_nrf_cfg_t *cfg);

/* true if axis < 3 and all gains finite and within [0, RFTLM_GAIN_MAX] */
bool RFTLM_PidValid(const rftlm_pid_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* FC_RFTLM_H */
