/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_params.c - tunable values of the openSAFETY 1.4 reference peer.
 *
 * Purpose: every number the peer commissions into the 1.4 SOD is a named parameter with a
 * default here and a "--set key=value" override on the command line (values are parameters,
 * never hidden guesses). Defaults follow where it names a value; the rest are
 * the stack's own demo defaults and are marked "unknown" in the README until the bench settles
 * them. Test peer only.
 */
#include <stdlib.h>
#include <string.h>

#include "peer.h"

osp_params_t osp_p;

/* name, address of the field, byte size. Sizes are 1, 2 or 4. */
typedef struct { const char *name; void *field; UINT8 size; } key_t_;

#define K(n, f) { n, &osp_p.f, (UINT8)sizeof(osp_p.f) }
static const key_t_ keys[] = {
  K("cycle_us", cycle_us), K("guard_time", guard_time), K("life_factor", life_factor),
  K("preop_signal", preop_signal), K("preop_retries", preop_retries), K("sct", sct),
  K("consec_treq", consec_treq), K("delay_treq", delay_treq), K("delay_sync", delay_sync),
  K("min_sync_delay", min_sync_delay), K("max_sync_delay", max_sync_delay),
  K("min_spdo_delay", min_spdo_delay), K("max_spdo_delay", max_spdo_delay),
  K("best_tres_delay", best_tres_delay), K("treq_cycle", treq_cycle),
  K("refresh_prescale", refresh_prescale), K("spdo_period_us", spdo_period_us),
  K("num_tres", num_tres), K("sdn", sdn),
  K("snmt_timeout", snmt_timeout), K("snmt_retries", snmt_retries),
  K("ssdo_timeout", ssdo_timeout), K("ssdo_retries", ssdo_retries),
  K("max_ssdo_payload", max_ssdo_payload), K("poll_interval", poll_interval),
  K("param_timestamp", param_timestamp), K("param_crc", param_crc), K("device_id", device_id),
  K("install_code", install_code), K("sts_state", sts_state), K("sts_fault", sts_fault),
  K("cmd_flags", cmd_flags), K("vendor_id", vendor_id), K("product_code", product_code),
  K("revision", revision),
};

/** Sets every parameter to its default. */
void osp_params_default(void)
{
  osp_params_t d = {
    .cycle_us = 500U,            /* one 0.5 ms pass */
    .guard_time = 6000U,         /* 0.6 s guard, life factor 2: PRE-OP at 1.2 s */
    .life_factor = 2U,
    .preop_signal = 1000U,       /* 100 ms; unknown: demo default 100000 us */
    .preop_retries = 5U,         /* unknown: demo default */
    .sct = 3000U,                /* 300 ms: three CMD/STS periods at the default 100 ms */
    .consec_treq = 1U,           /* unknown: demo default */
    .delay_treq = 0U,            /* unknown: demo default */
    .delay_sync = 10000U,        /* unknown: 1 s between time syncs (demo default is 1 tick) */
    .min_sync_delay = 1U,        /* unknown: demo default */
    .max_sync_delay = 3225U,     /* 322.5 ms delay window */
    .min_spdo_delay = 1U,        /* unknown: demo default */
    .max_spdo_delay = 3225U,     /* 322.5 ms delay window */
    .best_tres_delay = 0U,       /* unknown: demo default */
    .treq_cycle = 10000U,        /* unknown: 1 s at 100 us, demo default is 1 */
    .refresh_prescale = 1U,      /* one frame per call of SPDO_BuildTxSpdo() */
    .spdo_period_us = 100000U,   /* CMD/STS period P: 50 to 100 ms, default 100 */
    .num_tres = 1U,              /* unknown: demo default is 0 */
    .sdn = 1U,                   /* one safety domain */
    .snmt_timeout = 10000U,      /* 1 s; unknown: SCM side */
    .snmt_retries = 3U,          /* unknown: SCM side, demo default */
    .ssdo_timeout = 10000U,      /* 1 s; unknown: SCM side */
    .ssdo_retries = 3U,          /* unknown: SCM side, demo default */
    .max_ssdo_payload = EPLS_cfg_MAX_PYLD_LEN,  /* 12 byte, equal to the stack scaling */
    .poll_interval = 0U,         /* 0 = no CRC poll, SCM side */
    .param_timestamp = 0x00000001U,  /* commissioned stand-in */
    .param_crc = 0x00000000U,
    .device_id = 1U,
    .install_code = 0x11223344U,
    .sts_state = 0U,
    .sts_fault = 0U,
    .cmd_flags = 0U,
    .vendor_id = 1U,
    .product_code = 1U,
    .revision = 1U,
  };
  osp_p = d;
}

/** Applies "key=value" (decimal or 0x hex). Returns FALSE on unknown key or bad number. */
BOOLEAN osp_params_set(const char *kv)
{
  const char *eq = strchr(kv, '=');
  char *end = NULL;
  unsigned long v;
  if (eq == NULL) {
    return FALSE;
  }
  v = strtoul(eq + 1, &end, 0);
  if (end == eq + 1 || *end != '\0') {
    return FALSE;
  }
  for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
    size_t klen = (size_t)(eq - kv);
    if (strlen(keys[i].name) == klen && strncmp(keys[i].name, kv, klen) == 0) {
      if (keys[i].size == 1U) {
        *(UINT8 *)keys[i].field = (UINT8)v;
      } else if (keys[i].size == 2U) {
        *(UINT16 *)keys[i].field = (UINT16)v;
      } else {
        *(UINT32 *)keys[i].field = (UINT32)v;
      }
      return TRUE;
    }
  }
  return FALSE;
}
