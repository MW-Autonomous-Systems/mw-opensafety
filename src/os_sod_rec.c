/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod_rec.c: the typed CMD and STS records, the payload mapping (the one place for byte order),
 * the object defaults (safe state), the 1004h counters and the 1001h error register.
 *
 * Wire = little endian; the target is big endian, so every field goes through os_put_* and
 * os_get_*. No bitfields, no casts over the payload.
 */
#include "os_sod_priv.h"

/* Bit meaning of the CMD flags byte: b0 enable held, b1 stop this device. */
#define CMD_FLAG_STOP 0x02u
#define STS_STATE_NONE 0xFFu       /* STS state: none */
#define STS_FAULT_NONE 0xFFFFu     /* STS fault code: none */
#define ERR_ANY 0x01u             /* 1001h bit 0: any error, derived */
#define ERR_SETTABLE 0xFEu        /* bits a caller may set */
#define CTR_MAX 0xFFFFFFFFul

/* Payload byte positions of CMD. */
#define CMD_DEVICE 0u
#define CMD_FLAGS 2u
#define CMD_INSTALL 3u
#define CMD_SEQ 7u
#define CMD_CT_HI 8u
/* Payload byte positions of STS. */
#define STS_DEVICE 0u
#define STS_INSTALL 2u
#define STS_STATE 6u
#define STS_FAULT 7u
#define STS_ECHO 9u
#define STS_SEQ 10u
#define STS_CT_HI 11u

static const os_cmd_t cmd_default = {0u, CMD_FLAG_STOP, 0u, 0u, 0u};
static const os_sts_t sts_default = {0u, 0u, STS_STATE_NONE, STS_FAULT_NONE, 0u, 0u, 0u};
/* The same defaults as the app bytes os_spdo maps (payload less the seq and ct_hi bytes). */
#if OS_SNMT_WITH_SCM
static const uint8_t safe_sts[OS_SPDO_APP_STS] = {0u, 0u, 0u, 0u, 0u, 0u,
                                                STS_STATE_NONE, 0xFFu, 0xFFu, 0u};
#else
static const uint8_t safe_cmd[OS_SPDO_APP_CMD] = {0u, 0u, CMD_FLAG_STOP, 0u, 0u, 0u, 0u};
#endif

const uint8_t *os_sod_safe_app(void)
{
#if OS_SNMT_WITH_SCM
    return safe_sts; /* the CONTROLLER receives STS */
#else
    return safe_cmd; /* the DEVICE receives CMD */
#endif
}

void os_sod_cmd_pack(const os_cmd_t *r, uint8_t *pl)
{
    os_put_u16(&pl[CMD_DEVICE], r->device_id);
    pl[CMD_FLAGS] = r->flags;
    os_put_u32(&pl[CMD_INSTALL], r->install_code);
    pl[CMD_SEQ] = r->seq;
    pl[CMD_CT_HI] = r->ct_hi;
}

void os_sod_sts_pack(const os_sts_t *r, uint8_t *pl)
{
    os_put_u16(&pl[STS_DEVICE], r->device_id);
    os_put_u32(&pl[STS_INSTALL], r->install_code);
    pl[STS_STATE] = r->state;
    os_put_u16(&pl[STS_FAULT], r->fault_code);
    pl[STS_ECHO] = r->echo_seq;
    pl[STS_SEQ] = r->seq;
    pl[STS_CT_HI] = r->ct_hi;
}

#if !OS_SNMT_WITH_SCM
/** Decode CMD from a payload into r in one go (the DEVICE receives CMD). */
static void cmd_unpack(const uint8_t *pl, os_cmd_t *r)
{
    r->device_id = os_get_u16(&pl[CMD_DEVICE]);
    r->flags = pl[CMD_FLAGS];
    r->install_code = os_get_u32(&pl[CMD_INSTALL]);
    r->seq = pl[CMD_SEQ];
    r->ct_hi = pl[CMD_CT_HI];
}

#else
/** Decode STS from a payload into r in one go (the CONTROLLER receives STS). */
static void sts_unpack(const uint8_t *pl, os_sts_t *r)
{
    r->device_id = os_get_u16(&pl[STS_DEVICE]);
    r->install_code = os_get_u32(&pl[STS_INSTALL]);
    r->state = pl[STS_STATE];
    r->fault_code = os_get_u16(&pl[STS_FAULT]);
    r->echo_seq = pl[STS_ECHO];
    r->seq = pl[STS_SEQ];
    r->ct_hi = pl[STS_CT_HI];
}
#endif

void os_sod_count(os_sod_t *s, uint8_t i, os_ctr_t c)
{
    if (i < OS_SOD_INST && (uint32_t)c < OS_SOD_CTR_COUNT && s[i].ctr[c] != CTR_MAX) {
        s[i].ctr[c]++;
    }
}

void os_sod_err_set(os_sod_t *s, uint8_t i, uint8_t mask, uint8_t on)
{
    uint8_t e;
    if (i >= OS_SOD_INST) {
        return;
    }
    mask &= ERR_SETTABLE; /* Reason: bit 0 is derived: it is set exactly while another bit is */
    e = on != 0u ? (uint8_t)(s[i].err | mask) : (uint8_t)(s[i].err & (uint8_t)~mask);
    s[i].err = (e & ERR_SETTABLE) != 0u ? (uint8_t)(e | ERR_ANY) : 0u;
}

void os_sod_defaults(os_sod_t *s, uint8_t i)
{
    s[i].cmd[0] = cmd_default;
    s[i].sts[0] = sts_default;
}

void os_sod_rx_safe(os_sod_t *s, uint8_t i, uint8_t rx)
{
    if (i >= OS_SOD_INST || rx >= OS_SPDO_N_RX) {
        return;
    }
#if OS_SNMT_WITH_SCM
    s[i].sts[rx] = sts_default;
#else
    s[i].cmd[rx] = cmd_default;
#endif
    s[i].rx_seen &= ~((uint32_t)1u << rx);
}

int os_sod_unpack(os_sod_t *s, uint8_t i, uint8_t rx, const uint8_t *pl, uint8_t len)
{
#if OS_SNMT_WITH_SCM
    const uint8_t want = OS_SPDO_PAYLOAD_STS;
#else
    const uint8_t want = OS_SPDO_PAYLOAD_CMD;
#endif
    if (i >= OS_SOD_INST || rx >= OS_SPDO_N_RX) {
        return 0;
    }
    if (len != want) {
        os_sod_count(s, i, OS_CTR_SFS_LENGTH); /* refused before any write */
        return 0;
    }
#if OS_SNMT_WITH_SCM
    sts_unpack(pl, &s[i].sts[rx]);
#else
    cmd_unpack(pl, &s[i].cmd[rx]);
#endif
    s[i].rx_seen |= (uint32_t)1u << rx;
    return 1;
}

int os_sod_pack(const os_sod_t *s, uint8_t i, uint8_t tx, uint8_t *pl)
{
    if (i >= OS_SOD_INST || tx >= OS_SPDO_N_TX) {
        return 0;
    }
#if OS_SNMT_WITH_SCM
    os_sod_cmd_pack(&s[i].cmd[tx], pl); /* the CONTROLLER sends CMD */
    return (int)OS_SPDO_PAYLOAD_CMD;
#else
    os_sod_sts_pack(&s[i].sts[tx], pl); /* the DEVICE sends STS */
    return (int)OS_SPDO_PAYLOAD_STS;
#endif
}

void os_sod_cmd_get(const os_sod_t *s, uint8_t i, uint8_t k, os_cmd_t *out)
{
    *out = (i < OS_SOD_INST && k < OS_SOD_REC_N) ? s[i].cmd[k] : cmd_default;
}

void os_sod_sts_get(const os_sod_t *s, uint8_t i, uint8_t k, os_sts_t *out)
{
    *out = (i < OS_SOD_INST && k < OS_SOD_REC_N) ? s[i].sts[k] : sts_default;
}

void os_sod_cmd_set(os_sod_t *s, uint8_t i, uint8_t k, const os_cmd_t *in)
{
    if (i < OS_SOD_INST && k < OS_SOD_REC_N) {
        s[i].cmd[k] = *in;
    }
}

void os_sod_sts_set(os_sod_t *s, uint8_t i, uint8_t k, const os_sts_t *in)
{
    if (i < OS_SOD_INST && k < OS_SOD_REC_N) {
        s[i].sts[k] = *in;
    }
}
