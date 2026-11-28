/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * EPLScfg.h - stack configuration of the openSAFETY 1.4 reference peer: the example profile.
 *
 * Purpose: scale the 1.4 stack to OUR profile: one SPDO pair per link,
 * CMD 9 byte and STS 12 byte payload, 16-bit CT (1.4 has no 40-bit CT), CRC-16 for payload above
 * 8 byte, SOD objects 6000h (CMD record, 5 entries) and 6100h (STS record, 7 entries).
 * Instance 0 is the SCM node (fixed by the stack); instances 1..7 are SNs (one per device link).
 * The SCM list holds both ends of each link (remote DEVICE SN and local CONTROLLER SN): 14 nodes.
 * Test peer only.
 */
#ifndef EPLSCFG_H
#define EPLSCFG_H

#define EPLS_k_ENABLE 1U
#define EPLS_k_DISABLE 0U
#define EPLS_k_NOT_APPLICABLE 2000

#define EPLS_k_CONFIGURATION_STRING_PEER "mw-opensafety IOP peer, profile CMD 9 B / STS 12 B"
#define EPLS_k_CONFIGURATION_STRING EPLS_k_CONFIGURATION_STRING_PEER

/* Instance 0 = SCM node, 1..7 = SN instances (one per device link). */
#define EPLS_cfg_MAX_INSTANCES 8
#define EPLS_cfg_ERROR_STRING EPLS_k_DISABLE
#define EPLS_cfg_ERROR_STATISTIC EPLS_k_ENABLE
#define EPLS_cfg_SCM EPLS_k_ENABLE

/* Largest SSDO payload and largest SPDO payload (STS = 12 byte). */
#define EPLS_cfg_MAX_PYLD_LEN 12
#define EPLS_cfg_MAX_PYLD_LEN_FAST_SSDO ((EPLS_cfg_MAX_PYLD_LEN - 1) * 2)

#define SCM_cfg_MAX_NUM_OF_NODES 14
#define SCM_cfg_NUM_OF_PROCESSED_NODES_PER_CALL 1
#define SCM_cfg_MAX_SADR_VALUE 32

#define SPDO_cfg_FRAME_CPY_INTERN EPLS_k_DISABLE
#define SPDO_cfg_SPDO_NUM_LOOK_UP_TABLE EPLS_k_DISABLE
#define SPDO_cfg_MAX_NO_TX_SPDO 1
#define SPDO_cfg_MAX_NO_TX_SPDO_SDG 1
#define SPDO_cfg_NO_TX_SPDO_ACT_PER_CALL 1
#define SPDO_cfg_MAX_TX_SPDO_MAPP_ENTRIES 7
#define SPDO_cfg_MAX_LEN_OF_TX_SPDO 12
#define SPDO_cfg_MAX_SYNC_RX_SPDO 1
#define SPDO_cfg_CONNECTION_VALID_BIT_FIELD EPLS_k_ENABLE
#define SPDO_cfg_CONNECTION_VALID_STATISTIC EPLS_k_ENABLE
#define SPDO_cfg_MAX_NO_RX_SPDO 1
#define SPDO_cfg_MAX_NO_RX_SPDO_SDG 1
#define SPDO_cfg_NO_RX_SPDO_ACT_PER_CALL 1
#define SPDO_cfg_MAX_RX_SPDO_MAPP_ENTRIES 7
#define SPDO_cfg_MAX_LEN_OF_RX_SPDO 12

/* Unanswered time requests before a time synchronisation error (OST-IOP-10). */
#ifndef SPDO_cfg_NO_NOT_ANSWERED_TR
#define SPDO_cfg_NO_NOT_ANSWERED_TR 100
#endif

#define SOD_cfg_APPLICATION_OBJ EPLS_k_DISABLE

#endif /* EPLSCFG_H */
