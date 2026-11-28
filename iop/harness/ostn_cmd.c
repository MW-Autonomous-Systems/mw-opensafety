/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * ostn_cmd.c: the command channel and the pass loop of the harness node `ostn`.
 * One command per stdin line, one answer line on stdout (flushed). Commands: tick N, state,
 * stat, sod I IDX SUB, cmd I FLAGS (CONTROLLER), status STATE FAULT (DEVICE), preop I, fi ..., quit.
 * Time is scripted: a pass is OSTN_PASS_US of virtual time and nothing else moves the clock,
 * so a run is repeatable. Test tool only.
 */
#include <stdlib.h>
#include <string.h>

#include "os_port_hw.h"
#include "os_port_hw_fake.h"
#include "os_stack.h"
#include "tfl.h"
#include "ostn.h"
#include "ostn_fi.h"
#include "udp_seam.h"

#define TICKS_PER_US_DIV 100u /* OS_CT_US */
#define BOOT_SPIN_STEP 1u
#define MAX_PASSES 4000000u
#define SOD_BUF 64u
#define ROLE_CONTROLLER (OS_SNMT_WITH_SCM != 0u)

static uint32_t now_us;
static uint8_t cmd_flags[OS_NLINKS];
static uint8_t f2_state;
static uint16_t f2_fault = 0xFFFFu;

int ostn_boot(const ostn_args_t *a)
{
    os_port_cfg_t c;
    int r;

    ostn_port_cfg(a, &c);
    os_stack_set_app(tfl_stack_app());
    os_fake_set_auto_step(BOOT_SPIN_STEP);
    r = os_stack_init(&c, now_us);
    os_fake_set_auto_step(0u);
    os_fake_set_ticks(now_us / TICKS_PER_US_DIV);
    return r;
}

/** One pass of scripted time. */
static void one_pass(void)
{
    uint8_t i;

    now_us += OSTN_PASS_US;
    os_fake_set_ticks(now_us / TICKS_PER_US_DIV);
#if OS_SNMT_WITH_SCM
    for (i = 0u; i < OS_NLINKS; i++) {
        tfl_controller_cmd(i, cmd_flags[i]);
    }
#else
    (void)i;
#endif
    udp_seam_flush();
    os_stack_pass(now_us);
#if !OS_SNMT_WITH_SCM
    tfl_sc_status(f2_state, f2_fault);
#endif
}

/** Print a comma separated list of n values from f(i). */
static void csv(const char *name, uint8_t n, unsigned (*f)(uint8_t))
{
    uint8_t i;

    (void)printf(" %s=", name);
    for (i = 0u; i < n; i++) {
        (void)printf("%s%u", i == 0u ? "" : ",", f(i));
    }
}

static unsigned g_sn(uint8_t i) { return (unsigned)os_stack_sn_state(i); }
static unsigned g_link(uint8_t i) { return tfl_link_up(i); }
static unsigned g_en(uint8_t i) { return tfl_enable(i); }
static unsigned g_arm(uint8_t i) { return tfl_arm_ok(i); }
static unsigned g_stop(uint8_t i)
{
    tfl_cause_t c = TFL_C_NONE;

    return (unsigned)tfl_stop(i, &c) | ((unsigned)c << 4u);
}
#if OS_SNMT_WITH_SCM
static unsigned g_scm(uint8_t i) { return (unsigned)os_scm_status(i); }
static unsigned g_rok(uint8_t i) { return tfl_controller_ret(i)->ret_ok; }
static unsigned g_rst(uint8_t i) { return tfl_controller_ret(i)->ret_state; }
static unsigned g_rfl(uint8_t i) { return tfl_controller_ret(i)->ret_fault; }
#endif

static void cmd_state(void)
{
    uint8_t n = (uint8_t)OS_NLINKS;

    (void)printf("state t=%u init=%d healthy=%u any_op=%u", (unsigned)now_us,
                 os_stack_init_result(), (unsigned)os_stack_healthy(),
                 (unsigned)os_stack_any_op());
    csv("sn", n, g_sn);
    csv("link", n, g_link);
    csv("en", n, g_en);
    csv("arm", n, g_arm);
    csv("stop", n, g_stop);
#if OS_SNMT_WITH_SCM
    csv("scm", n, g_scm);
    csv("ret_ok", n, g_rok);
    csv("ret_state", n, g_rst);
    csv("ret_fault", n, g_rfl);
#endif
    (void)printf("\n");
}

static void cmd_stat(void)
{
    uint8_t i;

    (void)printf("stat rej=");
    for (i = 0u; i < OS_REJ_COUNT; i++) {
        (void)printf("%s%u", i == 0u ? "" : ",", (unsigned)os_stat_get(i));
    }
    (void)printf(" rx_ok=%u tx_ok=%u port_rx_drop=%u udp_rx=%u udp_tx=%u skipped=%u\n",
                 (unsigned)os_stat_get(OS_STAT_RX_OK), (unsigned)os_stat_get(OS_STAT_TX_OK),
                 (unsigned)os_port_stat(OS_PORT_CTR_RX_DROP), (unsigned)udp_seam_rx_count(),
                 (unsigned)udp_seam_tx_count(), (unsigned)udp_seam_rx_skipped());
}

static void cmd_sod(const char *args)
{
    unsigned i, idx, sub;
    uint8_t buf[SOD_BUF], len = SOD_BUF, k;
    uint32_t r;

    if (sscanf(args, "%u %x %u", &i, &idx, &sub) != 3 || i >= OS_NLINKS) {
        (void)printf("err sod args\n");
        return;
    }
    r = os_sod_read(os_stack_sod(), (uint8_t)i, (uint16_t)idx, (uint8_t)sub, buf, &len);
    (void)printf("sod abort=%08X len=%u data=", (unsigned)r, (unsigned)len);
    for (k = 0u; r == 0u && k < len; k++) {
        (void)printf("%02X", (unsigned)buf[k]);
    }
    (void)printf("\n");
}

static void cmd_fi(char *args)
{
    char dir[8], op[8];
    unsigned a = 0u, b = 0u, cnt = 0u, id = FI_ANY_ID, mask = FI_FULL_MASK;
    uint8_t d;

    if (strncmp(args, "off", 3) == 0) {
        ostn_fi_clear();
    } else if (sscanf(args, "loss %7s %u %u", dir, &a, &b) == 3) {
        d = strcmp(dir, "tx") == 0 ? FI_TX : strcmp(dir, "rx") == 0 ? FI_RX : FI_BOTH;
        ostn_fi_loss(d, a, b);
    } else if (sscanf(args, "jitter %7s %u %u %u %u", dir, &a, &b, &cnt, &id) >= 3) {
        /* fi jitter DIR MAX_TICKS SEED [SPIKE_PERMILLE SPIKE_TICKS] */
        d = strcmp(dir, "tx") == 0 ? FI_TX : strcmp(dir, "rx") == 0 ? FI_RX : FI_BOTH;
        ostn_fi_jitter(d, a, 0u, 0u, b);
        if (sscanf(args, "jitter %7s %u %u %u %u", dir, &a, &b, &cnt, &id) == 5) {
            ostn_fi_jitter(d, a, cnt, id, b);
        }
    } else if (sscanf(args, "%7s %7s %u %u %u %u %u", dir, op, &a, &b, &cnt, &id, &mask) >= 3) {
        d = strcmp(dir, "tx") == 0 ? FI_TX : strcmp(dir, "rx") == 0 ? FI_RX : FI_BOTH;
        uint8_t o = strcmp(op, "xor") == 0 ? FI_XOR : strcmp(op, "trunc") == 0 ? FI_TRUNC :
                    strcmp(op, "pad") == 0 ? FI_PAD : strcmp(op, "dup") == 0 ? FI_DUP :
                    strcmp(op, "swap") == 0 ? FI_SWAP : strcmp(op, "delay") == 0 ? FI_DELAY :
                    strcmp(op, "hold") == 0 ? FI_HOLD : FI_DROP;
        if (ostn_fi_rule(d, o, (uint16_t)a, (uint16_t)b, cnt, (uint8_t)id, (uint8_t)mask) != 0) {
            (void)printf("err fi full\n");
            return;
        }
    } else {
        (void)printf("err fi args\n");
        return;
    }
    (void)printf("ok fi\n");
}

/** take: print the datagram parked by a hold rule (hex) and free the slot. */
static void cmd_take(void)
{
    uint8_t b[OS_HW_DGRAM_MAX];
    uint16_t n, i;

    n = udp_seam_take(b, (uint16_t)sizeof b);
    (void)printf("held ");
    for (i = 0u; i < n; i++) {
        (void)printf("%02X", (unsigned)b[i]);
    }
    (void)printf("%s\n", n == 0u ? "none" : "");
}

/** put HEX: send a datagram to the port of the parked one (the script's replacement). */
static void cmd_put(const char *hex)
{
    uint8_t b[OS_HW_DGRAM_MAX];
    uint16_t n = 0u;
    unsigned v;

    while (n < OS_HW_DGRAM_MAX && sscanf(hex + 2u * n, "%2x", &v) == 1) {
        b[n++] = (uint8_t)v;
    }
    (void)printf("ok put %d\n", udp_seam_put(b, n));
}

/** Handle one line. Returns: 1 to quit. */
static int handle(char *line)
{
    unsigned n, i, f, st;

    if (sscanf(line, "tick %u", &n) == 1) {
        for (i = 0u; i < n && i < MAX_PASSES; i++) {
            one_pass();
        }
        (void)printf("t=%u tx=%u rx=%u\n", (unsigned)now_us, (unsigned)udp_seam_tx_count(),
                     (unsigned)udp_seam_rx_count());
    } else if (strncmp(line, "state", 5) == 0) {
        cmd_state();
    } else if (strncmp(line, "stat\n", 5) == 0 || strcmp(line, "stat") == 0) {
        cmd_stat();
    } else if (strncmp(line, "sod ", 4) == 0) {
        cmd_sod(line + 4);
    } else if (strncmp(line, "take", 4) == 0) {
        cmd_take();
    } else if (strncmp(line, "put ", 4) == 0) {
        cmd_put(line + 4);
    } else if (strncmp(line, "fi ", 3) == 0) {
        cmd_fi(line + 3);
    } else if (sscanf(line, "cmd %u %x", &i, &f) == 2 && i < OS_NLINKS) {
        cmd_flags[i] = (uint8_t)f;
        (void)printf("ok cmd\n");
    } else if (sscanf(line, "status %u %x", &st, &f) == 2) {
        f2_state = (uint8_t)st;
        f2_fault = (uint16_t)f;
        (void)printf("ok status\n");
    } else if (sscanf(line, "preop %u", &i) == 1) {
        os_snmt_sn_force_preop((os_sn_t *)(uintptr_t)os_stack_sn((uint8_t)i), 2u, 1u);
        (void)printf("ok preop\n");
    } else if (strncmp(line, "quit", 4) == 0) {
        return 1;
    } else {
        (void)printf("err unknown command\n");
    }
    (void)fflush(stdout);
    return 0;
}

int ostn_command_loop(const ostn_args_t *a)
{
    char line[OSTN_LINE_MAX];
    int r = ostn_boot(a);

    (void)printf("ready init=%d role=%s\n", r, ROLE_CONTROLLER ? "controller" : "device");
    (void)fflush(stdout);
    while (fgets(line, sizeof line, stdin) != NULL) {
        if (handle(line) != 0) {
            break;
        }
    }
    return 0;
}
