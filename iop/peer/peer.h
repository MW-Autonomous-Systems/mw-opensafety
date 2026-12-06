/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer.h - shared declarations of the openSAFETY 1.4 reference peer (ost_peer).
 *
 * Purpose: one test peer built on the openSAFETY release 1.4 SN and SCM sources (test tool only,
 *; its code never enters the firmware). Host build. Roles: sn-device (one SN with the
 * DEVICE profile, Rx CMD 9 byte, Tx STS 12 byte), scm-controller (1.4 SCM plus one SN per device link with
 * the mirror profile, up to 7), frames (golden frame emitter).
 */
#ifndef PEER_H
#define PEER_H

#include "EPLScfg.h"
#include "EPLStarget.h"
#include "EPLStypes.h"
#include "SERRapi.h"
#include "SHNF.h"
#include "SODapi.h"
#include "SPDOapi.h"
#include "SNMTSapi.h"
#include "SSCapi.h"
#include "SCMapi.h"

/* ---- named constants (no magic numbers in the peer) ------------------------------------- */
#define OSP_MAX_FRAME 600U        /* bytes; SSC_k_MAX_TEL_LEN_LONG 521 plus margin */
#define OSP_UDID_LEN 6U           /* EPLS_k_UDID_LEN, spec 5.6.4.9 */
#define OSP_CMD_LEN 9U             /* CMD payload bytes */
#define OSP_STS_LEN 12U            /* STS payload bytes */
#define OSP_MAX_LINKS 7U          /* device links per CONTROLLER */
#define OSP_INST_SCM 0U           /* instance of the SCM node, fixed by the stack */
#define OSP_NO_SADR 0U            /* SADR of a node that has none assigned yet */
#define OSP_TX_POOL 4U            /* tx memory blocks, rotating */
#define OSP_CT_TICK_US 100U       /* one CT tick, 1200h sub 3 = 2 (100 us), spec 5.6.4.10 */
#define OSP_CTB_100US 2           /* value of the consecutive time base object */
#define OSP_RESP_CHK_LEN 8U       /* timestamp u32 + one CRC32, 1018h sub 6 */

/* ---- tunable values; defaults here, overridden by "--set key=value" ------------------ */
typedef struct {
  UINT32 cycle_us;          /* peer pass period, us (default 500) */
  UINT32 guard_time;     /* 100Ch sub 1 guard time, CT ticks (time base 1200h sub 3) */
  UINT8 life_factor;        /* 100Ch sub 2 life time factor */
  UINT32 preop_signal;   /* 100Dh refresh time of PRE-OP signal, CT ticks */
  UINT8 preop_retries;      /* 100Eh retries */
  UINT32 sct;               /* 1400h sub 2 SCT, CT ticks */
  UINT8 consec_treq;        /* 1400h sub 3 */
  UINT32 delay_treq;        /* 1400h sub 4 */
  UINT32 delay_sync;        /* 1400h sub 5 */
  UINT16 min_sync_delay;    /* 1400h sub 6 */
  UINT16 max_sync_delay;    /* 1400h sub 7 */
  UINT16 min_spdo_delay;    /* 1400h sub 8 */
  UINT16 max_spdo_delay;    /* 1400h sub 9 */
  UINT16 best_tres_delay;   /* 1400h sub A */
  UINT32 treq_cycle;        /* 1400h sub B */
  UINT16 refresh_prescale;  /* 1C00h sub 2, counted in calls of SPDO_BuildTxSpdo() */
  UINT32 spdo_period_us;    /* time between calls of SPDO_BuildTxSpdo(): the CMD/STS period P */
  UINT8 num_tres;           /* 1C00h sub 3 */
  UINT16 sdn;               /* 1200h sub 1 safety domain number */
  UINT32 snmt_timeout;      /* 1202h sub 1, CT ticks, SCM side */
  UINT8 snmt_retries;       /* 1202h sub 2, SCM side */
  UINT32 ssdo_timeout;      /* 1201h sub 1, CT ticks, SCM side */
  UINT8 ssdo_retries;       /* 1201h sub 2, SCM side */
  UINT16 max_ssdo_payload;  /* C400h sub 8 */
  UINT32 poll_interval;     /* C400h sub 9, SNMT CRC poll interval */
  UINT32 param_timestamp;   /* 1018h sub 7 and the timestamp in 1018h sub 6 */
  UINT32 param_crc;         /* the CRC32 word in 1018h sub 6 (commissioned, not recomputed) */
  UINT16 device_id;          /* CMD/STS device id */
  UINT32 install_code;      /* CMD/STS install code */
  UINT8 sts_state;           /* STS state byte */
  UINT16 sts_fault;          /* STS fault code */
  UINT8 cmd_flags;           /* CMD flags byte */
  UINT32 vendor_id;         /* 1018h sub 1 */
  UINT32 product_code;      /* 1018h sub 2 */
  UINT32 revision;          /* 1018h sub 3 */
} osp_params_t;
extern osp_params_t osp_p;
void osp_params_default(void);
/** Applies "key=value"; returns FALSE on unknown key or bad number. */
BOOLEAN osp_params_set(const char *kv);

/* ---- node description -------------------------------------------------------------------- */
typedef enum { OSP_KIND_NONE = 0, OSP_KIND_SCM, OSP_KIND_DEVICE, OSP_KIND_CONTROLLER } osp_kind_t;

typedef struct {
  osp_kind_t kind;
  BOOLEAN used;         /* instance takes part; unused ones are built but never started */
  UINT16 sadr;          /* SADR the node will hold (commissioned at the SCM, assigned by SNMT) */
  UINT16 peer_sadr;     /* SADR of the SPDO partner (Rx comm param sub 1) */
  UINT8 udid[OSP_UDID_LEN];
  UINT8 scm_udid[OSP_UDID_LEN];
  UINT16 scm_sadr;
  UINT32 serial;
  UINT8 spdo_peer;      /* in-process SPDO partner instance, OSP_NO_INST = over UDP */
  int link;             /* UDP link of the SPDO partner (or of the SCM for an SN), -1 = none */
} osp_node_t;
#define OSP_NO_INST 0xFFU

/* Remote SNs the in-process SCM manages over UDP (scm-controller role). */
typedef struct { UINT16 sadr; int link; } osp_remote_t;
extern osp_remote_t osp_remote[OSP_MAX_LINKS];
extern UINT32 osp_remote_n;
extern BOOLEAN osp_scm_local;   /* SCM runs in this process (scm-controller, frames) */

typedef struct { BOOLEAN local; UINT8 inst; int link; BOOLEAN valid; } osp_dest_t;
/** Where a frame leaving instance src goes: another instance here, or a UDP link. */
osp_dest_t osp_app_dest(UINT8 src, const UINT8 *frame);
/** Instance that receives a frame arriving on UDP link; OSP_NO_INST if none. */
UINT8 osp_app_rx_inst(int link, const UINT8 *frame);
extern osp_node_t osp_node[EPLS_cfg_MAX_INSTANCES];

/* SPDO payload records (CMD 9 byte, STS 12 byte), pointed at by SOD objects 6000h and 6100h. */
typedef struct {
  UINT16 device_id; UINT8 flags; UINT32 install; UINT8 seq; UINT8 ct_hi;
} osp_cmd_t;
typedef struct {
  UINT16 device_id; UINT32 install; UINT8 state; UINT16 fault; UINT8 echo; UINT8 seq; UINT8 ct_hi;
} osp_sts_t;
typedef struct { osp_cmd_t cmd; osp_sts_t sts; } osp_rec_t;
extern osp_rec_t osp_rec[EPLS_cfg_MAX_INSTANCES];

/* ---- modules ---------------------------------------------------------------------------- */
void osp_sod_build(void);                 /* peer_sod.c: fills tables and defaults */
UINT16 osp_sod_sadr(UINT8 inst);          /* current SADR held by an instance (1C00h sub 1) */
void osp_scm_list_add(UINT8 idx, UINT16 sadr, const UINT8 *udid); /* peer_sod.c */
void osp_scm_row_set(UINT8 idx, UINT32 ts, UINT32 crc);   /* test hooks, after apply */
void osp_scm_row_ts(UINT8 idx, UINT32 ts);
void osp_scm_udid_clear(UINT16 sadr);
void osp_scm_list_apply(void);            /* after SSC_InitAll(): SOD_Init zeroes the rows */

/* peer_hnf.c: transmit hook; frames leave the stack here (SHNF_MarkTxMemBlock). */
typedef void (*osp_tx_fn)(UINT8 inst, const UINT8 *frame, UINT16 len);
void osp_hnf_init(osp_tx_fn tx);
UINT8 osp_ref_crc8(UINT8 poly, UINT8 init, INT32 len, const void *data);
UINT16 osp_ref_crc16(UINT16 poly, UINT16 init, INT32 len, const UINT8 *data);
UINT16 osp_frame_len(const UINT8 *frame);   /* bytes of a frame from its LE field */
BOOLEAN osp_id_is_slim(UINT8 id);          /* SLIM SSDO: sub frame two carries no payload */
UINT8 osp_frame_id(const UINT8 *frame);     /* 6 bit frame ID */
UINT16 osp_frame_adr(const UINT8 *frame);   /* 10 bit ADR of sub frame one (bytes 0 and 1) */

/* peer_sapl.c: log sink (set by main) and error counter. */
typedef void (*osp_log_fn)(const char *line);
extern osp_log_fn osp_log_hook;
extern UINT32 osp_err_count;
void osp_log(const char *fmt, ...);
void osp_sapl_poll(void);                 /* answers pending SN callbacks */

/* peer_app.c: cyclic work and routing. */
typedef void (*osp_rx_hook)(UINT8 inst, const UINT8 *frame, UINT16 len);
extern osp_rx_hook osp_rx_trace;            /* called for each frame handed to the stack */
void osp_app_init(void);
void osp_app_queue_rx(UINT8 inst, const UINT8 *frame, UINT16 len);
void osp_app_step(UINT32 ct);               /* one peer pass at consecutive time ct */
BOOLEAN osp_app_scm_start(void);
void osp_app_scm_pause(BOOLEAN pause);     /* stop or resume SCM_Trigger() (guard loss test) */
UINT32 osp_ct(void);                        /* current time in CT ticks */
extern UINT32 osp_now_us;                   /* driven by peer_net.c */

#endif /* PEER_H */
