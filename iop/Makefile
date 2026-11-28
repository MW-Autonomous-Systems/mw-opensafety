# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
# Peer Makefile: builds the openSAFETY 1.4 reference peer (test peer only) in the
# mwos-iop:0.1 image, where the 1.4 sources sit at $(OS14). Targets: peer, golden, clean.
# Run from the repo root: tools/run-in-container.sh -i mwos-iop:0.1 -d iop peer
OS14 ?= /opt/os14
STK := $(OS14)/src/eplssrc
OUT := out
CC ?= gcc
# Stack sources are third party: no -Werror there. Peer sources are ours: warnings are errors.
# Reason: the 1.4 stack keeps SOD entry handles in 32 bit (dw_hdl, PTR_TYPE UINT32). A non-PIE
# executable puts every static, including the SOD tables, below 4 GB on a 64 bit host.
EXTRA ?=
PIE := -fno-pie
STK_CFLAGS := $(PIE) $(EXTRA) -std=gnu11 -O1 -g -w -Ipeer/cfg -I$(STK)/SN -I$(STK)/SCM
PEER_CFLAGS := $(PIE) $(EXTRA) -std=gnu11 -O1 -g -Wall -Wextra -Werror -Wno-unused-parameter \
  -Ipeer/cfg -I$(STK)/SN -I$(STK)/SCM -Ipeer
STK_SRC := $(wildcard $(STK)/SN/*.c) $(wildcard $(STK)/SCM/*.c)
CRC_DIR := $(OS14)/src/tools/oschecksum
CRC_OBJ := $(OUT)/stk/crc.o $(OUT)/stk/crc_protocol.o
STK_OBJ := $(patsubst $(STK)/%.c,$(OUT)/stk/%.o,$(STK_SRC))
PEER_SRC := $(wildcard peer/*.c)
PEER_OBJ := $(patsubst peer/%.c,$(OUT)/peer/%.o,$(PEER_SRC))

.PHONY: peer golden golden-check peek smoke sizes all clean ostn iop
peer: $(OUT)/ost_peer

$(OUT)/ost_peer: $(STK_OBJ) $(CRC_OBJ) $(PEER_OBJ)
	$(CC) -no-pie $(EXTRA) -o $@ $^
	@echo "peer: built $@ ($(words $(STK_SRC)) stack files, $(words $(PEER_SRC)) peer files)"

$(OUT)/stk/%.o: $(STK)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(STK_CFLAGS) -c $< -o $@

# The 1.4 CRC library, used for the golden CRC report (peer_golden.c).
$(OUT)/stk/crc.o: $(CRC_DIR)/crc.c
	@mkdir -p $(dir $@)
	$(CC) $(STK_CFLAGS) -I$(CRC_DIR)/include -c $< -o $@

$(OUT)/stk/crc_protocol.o: $(CRC_DIR)/crc_protocol.c
	@mkdir -p $(dir $@)
	$(CC) $(STK_CFLAGS) -I$(CRC_DIR)/include -c $< -o $@

$(OUT)/peer/%.o: peer/%.c
	@mkdir -p $(dir $@)
	$(CC) $(PEER_CFLAGS) -c $< -o $@

golden: peer
	mkdir -p golden
	./$(OUT)/ost_peer frames --out golden

# The checked-in golden frames must equal a fresh run (deterministic, virtual clock).
golden-check: peer
	mkdir -p $(OUT)/gold
	./$(OUT)/ost_peer frames --out $(OUT)/gold 2>/dev/null
	diff -r -x README.md $(OUT)/gold golden
	@echo "golden-check: checked-in frames equal a fresh run"

# Debug aid: run the emitter (exit status ignored) and print the first N lines (default 60)
# of golden file F, for example: make peek F=frame_keys.txt
peek: peer
	mkdir -p golden
	-./$(OUT)/ost_peer frames --out golden 2>/dev/null
	@head -n $(or $(N),60) golden/$(F) | cut -c1-$(or $(W),400)

# Two-process UDP smoke test on loopback: scm-controller with one device against sn-device, real clock.
# Pass: the SCM reports the nodes OPERATIONAL and frames cross the link both ways.
SMOKE_MS ?= 3000
smoke: peer
	mkdir -p $(OUT)/smoke
	./$(OUT)/ost_peer sn-device --bind 127.0.0.1:19201 --remote 127.0.0.1:19200 --sadr 2 \
	  --peer-sadr 3 --udid 020000000002 --scm-sadr 1 --scm-udid 020000000001 --clock real \
	  --run-ms $(SMOKE_MS) --trace $(OUT)/smoke/device.txt > $(OUT)/smoke/device.log 2>&1 & \
	./$(OUT)/ost_peer scm-controller --bind 127.0.0.1:19200 --scm-sadr 1 --scm-udid 020000000001 \
	  --device 2:020000000002:3:020000000003:127.0.0.1:19201 --clock real --verbose \
	  --run-ms $(SMOKE_MS) --trace $(OUT)/smoke/controller.txt > $(OUT)/smoke/controller.log 2>&1; \
	wait
	echo "tick 100" | ./$(OUT)/ost_peer sn-device --bind 127.0.0.1:19202 --remote 127.0.0.1:19203 \
	  --sadr 2 --peer-sadr 3 --udid 020000000002 --scm-sadr 1 --scm-udid 020000000001 \
	  --clock virtual > $(OUT)/smoke/virtual.txt
	python3 smoke_check.py

# Size limits of the peer sources: file 500 lines, line 100 chars, function 50 lines.
sizes:
	python3 check_sizes.py

# ---- our own stack (host build, DEVICE and CONTROLLER) as one process per node -------------------
# ostn-<variant> = src/ + port/host + examples/ (fake clock and flash; its three UDP functions renamed
# away) + harness/udp_seam.c (the UDP part of the seam) + the block builder of the unit tests.
# The driver iop_test.py starts these and the peer in lockstep (virtual time, loopback only).
OS := ..
OSN_WARN := -std=c11 -Wall -Wextra -Wconversion -Wsign-conversion -Wshadow -Wcast-align \
  -Wstrict-prototypes -Wmissing-prototypes -Wundef -Werror
OSN_INC := -I$(OS)/include -I$(OS)/gen -I$(OS)/port/host -I$(OS)/test -Iharness \
  -I$(OS)/examples/two_frame_link/include
OSN_SRC := $(sort $(wildcard $(OS)/src/*.c) $(wildcard $(OS)/examples/*/src/*.c))
CFG_DEVICE := -DOS_BUILD_SN_INSTANCES=1u -DOS_BUILD_SCM=0u
CFG_CONTROLLER := -DOS_BUILD_SN_INSTANCES=7u -DOS_BUILD_SCM=1u
OSN_HARN := $(sort $(wildcard harness/*.c))
OSN_RENAME := -Dos_hw_udp_open=fake_udp_open -Dos_hw_udp_rx=fake_udp_rx -Dos_hw_udp_tx=fake_udp_tx
OSN_OBJ = $(patsubst $(OS)/%.c,$(OUT)/ostn-$(1)/%.o,$(OSN_SRC)) $(OUT)/ostn-$(1)/fake.o \
  $(OUT)/ostn-$(1)/tb_sod.o $(patsubst harness/%.c,$(OUT)/ostn-$(1)/h_%.o,$(OSN_HARN))

define OSN_RULES
$(OUT)/ostn-$(1)/src/%.o: $(OS)/src/%.c
	@mkdir -p $$(dir $$@)
	@$(CC) $$(OSN_WARN) -O1 -g -DOS_HOST_TEST $(CFG_$(2)) $$(OSN_INC) -c $$< -o $$@
$(OUT)/ostn-$(1)/examples/%.o: $(OS)/examples/%.c
	@mkdir -p $$(dir $$@)
	@$(CC) $$(OSN_WARN) -O1 -g -DOS_HOST_TEST $(CFG_$(2)) $$(OSN_INC) -c $$< -o $$@
$(OUT)/ostn-$(1)/fake.o: $(OS)/port/host/os_port_hw_fake.c
	@mkdir -p $$(dir $$@)
	@$(CC) $$(OSN_WARN) -O1 -g -DOS_HOST_TEST $(CFG_$(2)) $$(OSN_RENAME) $$(OSN_INC) -c $$< -o $$@
$(OUT)/ostn-$(1)/tb_sod.o: $(OS)/test/tb_sod.c
	@mkdir -p $$(dir $$@)
	@$(CC) $$(OSN_WARN) -O1 -g -DOS_HOST_TEST $(CFG_$(2)) $$(OSN_INC) -c $$< -o $$@
$(OUT)/ostn-$(1)/h_%.o: harness/%.c
	@mkdir -p $$(dir $$@)
	@$(CC) $$(OSN_WARN) -O1 -g -DOS_HOST_TEST $(CFG_$(2)) $$(OSN_INC) -c $$< -o $$@
$(OUT)/bin/ostn-$(1): $$(call OSN_OBJ,$(1))
	@mkdir -p $(OUT)/bin
	@$(CC) $$^ -o $$@
endef
$(eval $(call OSN_RULES,device,DEVICE))
$(eval $(call OSN_RULES,controller,CONTROLLER))

ostn: $(OUT)/bin/ostn-device $(OUT)/bin/ostn-controller
	@echo "ostn: built ostn-device and ostn-controller"

# Interop run: every OST-IOP row, scripted and seeded. DIFF-SPEC rows do not fail the run.
iop: peer ostn
	python3 harness/iop_test.py --out $(OUT)/iop $(IOP_ARGS)

all: peer golden golden-check smoke sizes

clean:
	rm -rf $(OUT)
