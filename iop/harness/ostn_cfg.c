/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * ostn_cfg.c: command line, commissioned values and port table of the harness node `ostn`.
 * The values come from the independent block builder of the unit tests (test/tb_sod.c); every
 * field of it can be overridden with --set key=value (all instances) or key@k=value (instance
 * k), so a test can make the node agree or disagree with the 1.4 peer on any commissioned value.
 * Test tool only.
 */
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "ostn.h"
#include "os_port_hw_fake.h"

#define ROLE ((uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE))
#define UDID_LEN 6u
#define HEX_PER_BYTE 2u
#define FIRST_GEN 1u
#define DEFAULT_PEER_BASE 19300u /* ports nobody listens on: unused devices of a CONTROLLER */
#define FIELD_BYTES_1 1u
#define FIELD_BYTES_2 2u
#define FIELD_BYTES_4 4u
#define LOOPBACK_A 127u
#define LOOPBACK_D 1u

typedef struct {
    const char *name;
    uint16_t off;
    uint8_t size;
} key_t_;

#define KEY(n, size_) {#n, (uint16_t)offsetof(tb_inst_t, n), size_}
static const key_t_ keys[] = {
    KEY(serial, 4), KEY(install, 4), KEY(reset_ref, 4), KEY(guard, 4), KEY(sct, 4), KEY(td, 4),
    KEY(ts, 4), KEY(cycle, 4), KEY(stamp, 4), KEY(r_ts, 4), KEY(device, 2), KEY(sdn, 2),
    KEY(rx_sadr, 2), KEY(tx_sadr, 2), KEY(mints, 2), KEY(maxts, 2), KEY(minsp, 2),
    KEY(maxsp, 2), KEY(best, 2), KEY(txno, 2), KEY(refresh, 2), KEY(r_sadr, 2), KEY(r_tx2, 2),
    KEY(r_tx2no, 2), KEY(reset_max, 1), KEY(life, 1), KEY(m, 1), KEY(ntres, 1), KEY(seq_w, 1),
    KEY(confirm, 1), KEY(id_rsv, 1),
};

typedef struct {
    const char *name;
    uint16_t off;
} udid_key_t;
static const udid_key_t ukeys[] = {
    {"udid", (uint16_t)offsetof(tb_inst_t, udid)},
    {"scm_udid", (uint16_t)offsetof(tb_inst_t, scm_udid)},
    {"r_udid", (uint16_t)offsetof(tb_inst_t, r_udid)},
};

/** Parse 12 hex digits into 6 bytes. Returns: 0 ok. */
static int parse_hex6(const char *s, uint8_t *out)
{
    uint8_t k;
    char b[HEX_PER_BYTE + 1u];
    char *end;

    if (strlen(s) != UDID_LEN * HEX_PER_BYTE) {
        return 1;
    }
    for (k = 0u; k < UDID_LEN; k++) {
        b[0] = s[HEX_PER_BYTE * k];
        b[1] = s[HEX_PER_BYTE * k + 1u];
        b[2] = '\0';
        out[k] = (uint8_t)strtoul(b, &end, 16);
        if (*end != '\0') {
            return 1;
        }
    }
    return 0;
}

/** Store a value of size bytes little-endian-agnostic into a host field. */
static void store(uint8_t *p, uint8_t size, unsigned long v)
{
    if (size == FIELD_BYTES_1) {
        *p = (uint8_t)v;
    } else if (size == FIELD_BYTES_2) {
        uint16_t x = (uint16_t)v;
        (void)memcpy(p, &x, sizeof x);
    } else {
        uint32_t x = (uint32_t)v;
        (void)memcpy(p, &x, sizeof x);
    }
}

/** Set one field of one instance. Returns: 0 ok, 1 unknown key or bad value. */
static int set_one(tb_inst_t *v, const char *name, size_t nlen, const char *val)
{
    size_t i;
    char *end = NULL;
    unsigned long x;

    for (i = 0u; i < sizeof ukeys / sizeof ukeys[0]; i++) {
        if (strlen(ukeys[i].name) == nlen && strncmp(ukeys[i].name, name, nlen) == 0) {
            return parse_hex6(val, (uint8_t *)v + ukeys[i].off);
        }
    }
    x = strtoul(val, &end, 0);
    if (end == val || *end != '\0') {
        return 1;
    }
    for (i = 0u; i < sizeof keys / sizeof keys[0]; i++) {
        if (strlen(keys[i].name) == nlen && strncmp(keys[i].name, name, nlen) == 0) {
            store((uint8_t *)v + keys[i].off, keys[i].size, x);
            return 0;
        }
    }
    return 1;
}

int ostn_apply_set(tb_inst_t *v, uint8_t n, const char *kv)
{
    const char *eq = strchr(kv, '=');
    const char *at;
    size_t nlen;
    uint8_t k;

    if (eq == NULL) {
        return 1;
    }
    nlen = (size_t)(eq - kv);
    at = memchr(kv, '@', nlen);
    if (at != NULL) {
        k = (uint8_t)strtoul(at + 1, NULL, 10);
        return k < n ? set_one(&v[k], kv, (size_t)(at - kv), eq + 1) : 1;
    }
    for (k = 0u; k < n; k++) {
        if (set_one(&v[k], kv, nlen, eq + 1) != 0) {
            return 1;
        }
    }
    return 0;
}

/** Take the value of option --name from argv[i+1]. Returns: pointer or NULL. */
static const char *optval(int argc, char **argv, int i)
{
    return i + 1 < argc ? argv[i + 1] : NULL;
}

int ostn_parse(int argc, char **argv, ostn_args_t *a)
{
    int i;
    uint8_t k;

    (void)memset(a, 0, sizeof *a);
    for (k = 0u; k < OS_NLINKS; k++) {
        a->peer_port[k] = (uint16_t)(DEFAULT_PEER_BASE + k);
    }
    for (i = 1; i < argc; i++) {
        const char *v = optval(argc, argv, i);

        if (v == NULL) {
            (void)fprintf(stderr, "ostn: option %s needs a value\n", argv[i]);
            return 1;
        }
        if (strcmp(argv[i], "--bind") == 0) {
            a->bind_port = (uint16_t)strtoul(v, NULL, 10);
        } else if (strcmp(argv[i], "--peer") == 0) { /* K:PORT */
            k = (uint8_t)strtoul(v, NULL, 10);
            a->peer_port[k < OS_NLINKS ? k : 0u] = (uint16_t)strtoul(strchr(v, ':') + 1, NULL, 10);
        } else if (strcmp(argv[i], "--idx") == 0) {
            a->idx = (uint8_t)strtoul(v, NULL, 10);
        } else if (strcmp(argv[i], "--trace") == 0) {
            a->trace_path = v;
        } else if (strcmp(argv[i], "--set") == 0 && a->n_set < 32u) {
            a->set[a->n_set++] = v;
        } else {
            (void)fprintf(stderr, "ostn: unknown option %s\n", argv[i]);
            return 1;
        }
        i++;
    }
    return a->bind_port == 0u ? 1 : 0;
}

void ostn_port_cfg(const ostn_args_t *a, os_port_cfg_t *c)
{
    uint8_t k;

    (void)memset(c, 0, sizeof *c);
    for (k = 0u; k < OS_NLINKS; k++) {
        c->peer[k].ip[0] = LOOPBACK_A;
        c->peer[k].ip[3] = LOOPBACK_D;
        c->peer[k].port = a->peer_port[k];
    }
    c->n_peers = (uint8_t)OS_NLINKS;
    c->local_port = a->bind_port;
    c->rti_clk_hz = OS_PORT_RTI_CLK_HZ;
    c->tx_stale_ms = OS_PORT_TX_STALE_MS;
    c->jobs_per_pass = (uint8_t)(ROLE == TB_DEVICE ? OS_PORT_JOBS_PER_PASS : OS_PORT_JOBS_MAX);
}

/** Fill the value table of this node from the builder defaults and the --set options. */
static uint8_t make_values(const ostn_args_t *a, tb_inst_t *v)
{
    uint8_t k;
    uint8_t n = (uint8_t)(ROLE == TB_DEVICE ? 1u : OS_SOD_INST);

    for (k = 0u; k < n; k++) {
        if (ROLE == TB_DEVICE) {
            tb_inst_default(&v[k], a->idx, TB_DEVICE);
        } else {
            tb_inst_t r;

            tb_inst_default(&v[k], k, TB_CONTROLLER);
            tb_inst_default(&r, k, TB_DEVICE);
            v[k].r_sadr = r.tx_sadr;
            v[k].r_ts = r.stamp;
            (void)memcpy(v[k].r_udid, r.udid, UDID_LEN);
        }
    }
    for (k = 0u; k < a->n_set; k++) {
        if (ostn_apply_set(v, n, a->set[k]) != 0) {
            (void)fprintf(stderr, "ostn: bad --set %s\n", a->set[k]);
            exit(1);
        }
    }
    return n;
}

void ostn_build_flash(const ostn_args_t *a)
{
    static uint8_t file[TB_SLOT_MAX];
    uint8_t n;
    uint16_t len;

    tb_opts_clear();
    n = make_values(a, tb_v);
    len = tb_slot_build(file, ROLE, n, FIRST_GEN, tb_v);
    os_fake_reset();
    tb_flash_slot(0u, file, len);
}
