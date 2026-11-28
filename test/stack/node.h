/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * node.h: the table of one stack node of the integration test (test/stack/node.c). The same
 * adapter source is built once per variant and the objects are linked several times under
 * different symbol prefixes (see the Makefile target stack-test), so one process holds a CONTROLLER
 * and up to seven DEVICE nodes, each with its own module state and its own fake hardware seam.
 * Only node_api() is exported by an object; the test reads everything through the table.
 */
#ifndef NODE_H
#define NODE_H

#include <stdint.h>

/**
 * Safety UDP port of every node and the CONTROLLER IPv4 address; DEVICE k is at NODE_IP_BASE + k.
 */
#define NODE_PORT 9000u
#define NODE_IP_CONTROLLER 1u
#define NODE_IP_BASE 10u
/** Instance count of the CONTROLLER, equal to the number of DEVICE nodes a CONTROLLER serves. */
#define NODE_LINKS 7u

/** One node. Functions of the other variant return 0 and do nothing. */
typedef struct {
    /** 1 = DEVICE, 2 = CONTROLLER (os_sod_role_t). */
    uint8_t role;
    /**
     * Power on: fresh fake seam, commissioned block of DEVICE index idx (or of the CONTROLLER with
     * its seven remote records), then os_stack_init. Returns: os_stack_init result.
     */
    int (*power_on)(uint8_t idx, uint32_t now_us);
    /** Power cycle: keep the flash, os_stack_init again at now_us. Returns: init result. */
    int (*reboot)(uint32_t now_us);
    /** One pass at now_us (a multiple of 100): clock, os_stack_pass, DEVICE tfl_sc_status. */
    void (*pass)(uint32_t now_us);
    /** Pop a datagram the node sent. Returns: 1 and fills the outputs, 0 if none. */
    int (*pop)(uint8_t ip[4], uint16_t *port, uint8_t *buf, uint16_t cap, uint16_t *len);
    /** Hand a datagram to the node as if the W5500 had received it. Returns: 0 queued. */
    int (*push)(const uint8_t ip[4], uint16_t port, const uint8_t *buf, uint16_t len);
    /* stack readers */
    uint8_t (*sn_state)(uint8_t i);
    uint8_t (*any_op)(void);
    uint8_t (*healthy)(void);
    uint8_t (*slot_event)(void);
    uint32_t (*stat)(uint8_t id);
    /* tfl readers */
    uint8_t (*link_up)(uint8_t i);
    uint8_t (*enable)(uint8_t i);
    uint8_t (*stop)(uint8_t i, uint8_t *why);
    uint8_t (*arm_ok)(uint8_t i);
    /** CONTROLLER STS view of device i: ret_ok, state and fault code. */
    uint8_t (*ret_ok)(uint8_t i);
    uint8_t (*ret_state)(uint8_t i);
    uint16_t (*ret_fault)(uint8_t i);
    /** CONTROLLER: wanted CMD flags of device i. */
    void (*controller_cmd)(uint8_t i, uint8_t flags);
    /** DEVICE: the device state and fault the application reports in STS (every pass). */
    void (*set_status)(uint8_t state, uint16_t fault);
    /** Force SN i to PRE-OP as a parameter walk fault would. */
    void (*force_preop)(uint8_t i);
    /** Install code and device ID of instance i as os_sod holds them (identity record). */
    uint32_t (*install)(uint8_t i);
    uint16_t (*device)(uint8_t i);
    /**
     * Commission a new block that differs from the current one in the install code (all
     * instances) and carries generation gen. Returns: os_sod_res_t of the last step.
     */
    int (*commit_new)(uint32_t install, uint32_t gen);
    /** Flip one bit of the node's flash image (a damaged slot). Args: off, bit. */
    void (*flash_flip)(uint32_t off, uint8_t bit);
} node_api_t;

/** Exported by every node object (renamed by the prefix). */
const node_api_t *node_api(void);

#endif /* NODE_H */
