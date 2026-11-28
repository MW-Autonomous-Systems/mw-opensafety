# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
# Makefile of the openSAFETY safety-node stack mw-opensafety.
# Run inside the mwos-tool image (see README.md). Sources are globbed, never listed by hand:
#   src/*.c  port/host/*.c  port/tms570/*.c  test/test_*.c  examples/*/{src,test}/*.c
# (a new module needs no edit here). Output goes to out/.
# The tests and gates run in two configurations of one source tree, named by the matrix below:
#   DEVICE      build.sn_instances = 1, build.scm = false
#   CONTROLLER  build.sn_instances = 7, build.scm = true
# The product configuration is in config/opensafety.yaml; the matrix overrides it with -D.

SHELL := /bin/bash
VARIANTS := DEVICE CONTROLLER
YAML := config/opensafety.yaml
GEN_PARAMS := tools/gen_params.py
CFG_DEVICE := -DOS_BUILD_SN_INSTANCES=1u -DOS_BUILD_SCM=0u
CFG_CONTROLLER := -DOS_BUILD_SN_INSTANCES=7u -DOS_BUILD_SCM=1u
# Shell: set c to the -D flags of the configuration named in $$v.
PICKCFG := case $$v in DEVICE) c='$(CFG_DEVICE)';; CONTROLLER) c='$(CFG_CONTROLLER)';; esac
OUT := out

WARN := -std=c11 -Wall -Wextra -Wconversion -Wsign-conversion -Wshadow -Wcast-align \
        -Wstrict-prototypes -Wmissing-prototypes -Wundef -Werror
INC := -Iinclude -Igen -Iport/host -Iexamples/two_frame_link/include \
       -Iexamples/two_frame_link/test
# Target seam: the TMS570 example port (TI register headers as system headers).
TGT_INC := -Iport/tms570 -isystem port/tms570/third_party
SRC := $(sort $(wildcard src/*.c))
APPSRC := $(sort $(wildcard examples/*/src/*.c))
HOSTPORT := $(sort $(wildcard port/host/*.c))
TGTPORT := $(sort $(wildcard port/tms570/*.c))
TESTS := $(filter-out test/test_main.c,$(sort $(wildcard test/test_*.c) \
         $(wildcard examples/*/test/test_*.c)))
TESTHELP := $(sort $(wildcard test/tb_*.c) $(wildcard test/fi/*.c) \
            $(wildcard examples/*/test/tb_*.c))
SUITES := $(OUT)/os_suites.inc
# ONLY=snmt+scm builds just those modules (src/os_<m>*.c, test/test_os_<m>*.c) plus os_frame and
# os_crc, so one worker can run its own suite while another module is half written.
ONLY ?=
ifneq ($(ONLY),)
ONLY_M := $(subst +, ,$(ONLY))
SRC := $(filter src/os_frame% src/os_crc% $(addprefix src/os_,$(addsuffix %,$(ONLY_M))),$(SRC))
TESTS := $(filter test/test_os_frame% test/test_os_crc% \
         $(addprefix test/test_os_,$(addsuffix %,$(ONLY_M))),$(TESTS))
TESTHELP := $(filter test/tb_frame% $(addprefix test/tb_,$(addsuffix %,$(ONLY_M))),$(TESTHELP))
endif

# Big-endian ARM as the TMS570 example port: BE32, Cortex-R4, soft float.
ARM_COMMON := -mcpu=cortex-r4 -mbig-endian -mbe32 -mfloat-abi=soft
ARM_ISA_arm := -marm
ARM_ISA_thumb := -mthumb
TGT_FLAGS := -Os -ffreestanding -fno-builtin-memcpy -ffunction-sections -fdata-sections \
             -fstack-usage -nostdlib

.PHONY: all test stack-test be-test be-stack-test target check cover gen gen-write clean golden-py \
        err ver fuzz rs sanitize mutants pytools sdepth widewarn
all: gen test stack-test be-test target check cover ver err sanitize fuzz mutants rs

# ---- generated files --------------------------------------------------------------------------
gen:
	@mkdir -p $(OUT)
	python3 $(GEN_PARAMS) --selftest
	python3 $(GEN_PARAMS) --yaml $(YAML) --check gen/os_params_gen.h
	python3 tools/gen_crc_tables.py --check gen/os_crc_tab_gen.h
	MYPYPATH=config mypy --strict --ignore-missing-imports --cache-dir=/tmp/mypy \
	    tools/gen_params.py config/schema.py
	cd tools && mypy --strict --ignore-missing-imports --cache-dir=/tmp/mypy \
	    gen_crc_tables.py size_limits.py

gen-write:
	python3 $(GEN_PARAMS) --yaml $(YAML) --out gen/os_params_gen.h
	python3 tools/gen_crc_tables.py --out gen/os_crc_tab_gen.h

$(SUITES): $(TESTS) Makefile
	@mkdir -p $(OUT)
	@: > $@
	@for f in $(TESTS); do \
	  s=$$(sed -n 's/^OS_SUITE(\([A-Za-z0-9_]*\)).*/\1/p' $$f | head -1); \
	  grep -o '^OS_TEST([A-Za-z0-9_]*)' $$f | sed "s/OS_TEST(\(.*\))/OS_REG($$s, \1)/" >> $@; \
	  for v in DEVICE:'!OS_SNMT_WITH_SCM' CONTROLLER:'OS_SNMT_WITH_SCM'; do \
	    grep -o "^OS_TEST_$${v%%:*}([A-Za-z0-9_]*)" $$f | \
	    sed "s/OS_TEST_$${v%%:*}(\(.*\))/#if $${v##*:}\nOS_REG($$s, \1)\n#endif/" >> $@; done; \
	done

# ---- host tests (both variants, gcov) ---------------------------------------------------------
HOST_CC := gcc
HOST_FLAGS = $(WARN) -O0 -g --coverage -fprofile-update=atomic -DOS_HOST_TEST $(INC) -Itest -Itest/fi -Iexamples/two_frame_link/test \
             -I$(OUT) -MMD -MP

define HOST_RULES
$(OUT)/host-$(1)/%.o: %.c $(SUITES) gen/os_params_gen.h
	@mkdir -p $$(dir $$@)
	$(HOST_CC) $$(HOST_FLAGS) $(CFG_$(1)) -c $$< -o $$@
HOST_OBJS_$(1) := $$(patsubst %.c,$(OUT)/host-$(1)/%.o,$$(SRC) $$(APPSRC) $$(HOSTPORT) $$(TESTS) \
                  $$(TESTHELP) test/test_main.c test/host_io.c)
$(OUT)/host-$(1)/ostest: $$(HOST_OBJS_$(1))
	$(HOST_CC) --coverage $$^ -o $$@
endef
$(foreach v,$(VARIANTS),$(eval $(call HOST_RULES,$(v))))
-include $(shell find $(OUT) -name '*.d' 2>/dev/null)

test: $(foreach v,$(VARIANTS),$(OUT)/host-$(v)/ostest)
	@set -e; for v in $(VARIANTS); do \
	  find $(OUT)/host-$$v -name '*.gcda' -delete; \
	  echo "== host test $$v"; ./$(OUT)/host-$$v/ostest; \
	done

# ---- integration test: one CONTROLLER and seven DEVICE nodes in one process --------------------------
# The stack keeps its state in file-scope variables, one set per build variant, so two nodes
# cannot share a process by linking alone. Each node is its own partial link (ld -r) of the host
# objects of one variant (sources, fake seam, block builder, test/stack/node.c) whose global
# symbols are renamed with a prefix (objcopy --redefine-syms); node_api() of each prefix is the
# only entry. The unit test objects of out/host-V are reused, so gcov counts both runs (the
# counters of the stack run are added to those of `test`, which deletes them first).
STK := $(OUT)/stack
STK_DEVICES := 0 1 2 3 4 5 6
STK_SRC := $(sort $(wildcard test/stack/test_os_stack*.c))

define NODE_RULES
$(STK)/node-$(1).o: $$(patsubst %.c,$(OUT)/host-$(1)/%.o,$$(SRC) $$(APPSRC) $$(HOSTPORT) test/tb_sod.c \
                    test/stack/node.c)
	@mkdir -p $$(dir $$@)
	ld -r $$^ -o $$@
	nm -g --defined-only $$@ | awk 'NF == 3 {print $$$$3}' | sort -u > $$@.syms
endef
$(foreach v,$(VARIANTS),$(eval $(call NODE_RULES,$(v))))

# PREFIXED(variant, name): copy of node-<variant>.o with every global symbol renamed <name>_<sym>
define PREFIXED
$(STK)/$(2).o: $(STK)/node-$(1).o
	sed 's/.*/& $(2)_&/' $$<.syms > $$@.map
	objcopy --redefine-syms=$$@.map $$< $$@
endef
$(eval $(call PREFIXED,CONTROLLER,d))
$(foreach k,$(STK_DEVICES),$(eval $(call PREFIXED,DEVICE,a$(k))))

$(STK)/os_suites.inc: $(STK_SRC) Makefile
	@mkdir -p $(STK)
	@: > $@; for f in $(STK_SRC); do \
	  s=$$(sed -n 's/^OS_SUITE(\([A-Za-z0-9_]*\)).*/\1/p' $$f | head -1); \
	  grep -o '^OS_TEST([A-Za-z0-9_]*)' $$f | sed "s/OS_TEST(\(.*\))/OS_REG($$s, \1)/" >> $@; \
	done

STK_CFLAGS = $(WARN) -O0 -g -DOS_HOST_TEST $(CFG_CONTROLLER) $(INC) -Itest -Itest/stack -I$(STK)
$(STK)/%.o: %.c $(STK)/os_suites.inc gen/os_params_gen.h
	@mkdir -p $(dir $@)
	$(HOST_CC) $(STK_CFLAGS) -c $< -o $@
$(STK)/stack-test: $(STK)/test/test_main.o $(patsubst %.c,$(STK)/%.o,$(STK_SRC)) \
                   $(STK)/test/host_io.o $(STK)/d.o $(foreach k,$(STK_DEVICES),$(STK)/a$(k).o)
	$(HOST_CC) --coverage $^ -o $@

stack-test: test $(STK)/stack-test
	@echo "== integration test (1 CONTROLLER + 7 DEVICE in one process)"; ./$(STK)/stack-test

# ---- big-endian run under qemu-armeb ----------------------------------------------------------
BE_FLAGS = $(WARN) -O1 -g $(ARM_COMMON) -marm -ffreestanding -DOS_HOST_TEST -DOS_BE_TEST $(INC) \
           -Itest -Itest/fi -I$(OUT) -MMD -MP

define BE_RULES
$(OUT)/be-$(1)/%.o: %.c $(SUITES) gen/os_params_gen.h
	@mkdir -p $$(dir $$@)
	arm-none-eabi-gcc $$(BE_FLAGS) $(CFG_$(1)) -c $$< -o $$@
$(OUT)/be-$(1)/start.o: test/be/start.S
	@mkdir -p $$(dir $$@)
	arm-none-eabi-gcc $(ARM_COMMON) -marm -c $$< -o $$@
BE_OBJS_$(1) := $(OUT)/be-$(1)/start.o $$(patsubst %.c,$(OUT)/be-$(1)/%.o,$$(SRC) $$(APPSRC) \
                $$(HOSTPORT) $$(TESTS) $$(TESTHELP) test/test_main.c test/be/os_be_rt.c)
$(OUT)/be-$(1)/ostest-be: $$(BE_OBJS_$(1)) test/be/link.ld
	arm-none-eabi-gcc $(ARM_COMMON) -marm -nostdlib -static -Wl,-T,test/be/link.ld \
	    -Wl,--no-warn-rwx-segments $$(BE_OBJS_$(1)) -o $$@
endef
$(foreach v,$(VARIANTS),$(eval $(call BE_RULES,$(v))))

be-test: $(foreach v,$(VARIANTS),$(OUT)/be-$(v)/ostest-be)
	@set -e; for v in $(VARIANTS); do \
	  readelf -h $(OUT)/be-$$v/ostest-be | grep -q "big endian" || { echo "not big endian"; exit 1; }; \
	  echo "== big-endian test $$v (qemu-armeb)"; qemu-armeb $(OUT)/be-$$v/ostest-be; \
	done

# ---- target static libraries (ARM and Thumb-2) and the size report ----------------------------
define TGT_RULES
$(OUT)/tgt-$(1)-$(2)/%.o: %.c gen/os_params_gen.h
	@mkdir -p $$(dir $$@)
	arm-none-eabi-gcc $$(WARN) $(TGT_FLAGS) $(ARM_COMMON) $(ARM_ISA_$(2)) $$(INC) $(TGT_INC) \
	    $(CFG_$(1)) -c $$< -o $$@
$(OUT)/libos-$(1)-$(2).a: $$(patsubst %.c,$(OUT)/tgt-$(1)-$(2)/%.o,$$(SRC) $$(TGTPORT))
	rm -f $$@; arm-none-eabi-ar rcs $$@ $$^
endef
$(foreach v,$(VARIANTS),$(foreach i,arm thumb,$(eval $(call TGT_RULES,$(v),$(i)))))

target: $(foreach v,$(VARIANTS),$(foreach i,arm thumb,$(OUT)/libos-$(v)-$(i).a))
	@{ echo "# size report (arm-none-eabi-size, Berkeley), $$(date -u +%FT%TZ)"; \
	  for v in $(VARIANTS); do for i in arm thumb; do \
	    echo "## $$v $$i"; arm-none-eabi-size -t $(OUT)/libos-$$v-$$i.a; done; done; \
	} > $(OUT)/report-size.txt
	@echo "target: 4 libraries built, report in $(OUT)/report-size.txt"
	python3 tools/size_report.py $(OUT) --budget-header gen/os_params_gen.h

# ---- static checks ----------------------------------------------------------------------------
CHECK_C := $(SRC) $(APPSRC) $(TGTPORT) $(HOSTPORT)

check:
	@mkdir -p $(OUT)/check
	@echo "== headers compile alone"
	@set -e; for v in $(VARIANTS); do $(PICKCFG); for h in include/*.h port/host/*.h; do \
	  echo "#include \"$$(basename $$h)\"" | gcc -x c $(WARN) -fsyntax-only $(INC) \
	      $$c -DOS_HOST_TEST - ; \
	done; done
	@echo "== gcc -fanalyzer"
	@set -e; for v in $(VARIANTS); do $(PICKCFG); for f in $(SRC) $(APPSRC) $(HOSTPORT); do \
	  gcc $(WARN) -O1 -fanalyzer -ffreestanding -DOS_HOST_TEST $(INC) $$c \
	      -c $$f -o /dev/null; \
	done; done
	@echo "== target seam compiles for the ARM (analyzer)"
	@set -e; for v in $(VARIANTS); do $(PICKCFG); for f in $(TGTPORT); do \
	  arm-none-eabi-gcc $(WARN) -O1 -fanalyzer $(ARM_COMMON) -marm -ffreestanding $(INC) \
	      $(TGT_INC) $$c -c $$f -o /dev/null; \
	done; done
	@echo "== cppcheck"
	@for v in DEVICE CONTROLLER; do $(PICKCFG); cppcheck --enable=all --inline-suppr --error-exitcode=1 --quiet \
	    --check-level=exhaustive --suppress=missingIncludeSystem --suppress=unusedFunction \
	    --suppress=staticFunction --suppress=checkersReport \
	    $$c -DOS_HOST_TEST $(INC) $(CHECK_C) || exit 1; done
	@echo "== only os_port may start a datagram (OST-PORT-12)"
	@if grep -n 'os_hw_udp_tx' $(SRC) | grep -v '^src/os_port.c'; then \
	    echo "os_hw_udp_tx called outside os_port"; exit 1; fi
	@echo "== banned constructs"
	@if grep -nE '\b(malloc|calloc|realloc|free|alloca)[[:space:]]*\(|\bgoto\b|\bsetjmp\b' \
	    $(SRC) $(APPSRC) $(TGTPORT) include/*.h; then echo "banned construct"; exit 1; fi
	@if grep -nE '^[[:space:]]*(u?int[0-9]+_t|unsigned|int|bool)[[:space:]]+[A-Za-z_0-9]+[[:space:]]*:[[:space:]]*[0-9]+[[:space:]]*;' \
	    $(SRC) $(APPSRC) include/*.h; then echo "bitfield"; exit 1; fi
	@echo "== target libraries need no libc (undefined symbols only os_ and osf_)"
	@$(MAKE) --no-print-directory target >/dev/null
	@for l in $(OUT)/libos-*.a; do arm-none-eabi-nm -u $$l | grep ' U ' | grep -Ev ' U (osf?_|w5500_|board_|pin_|Fapi_)' \
	    && { echo "libc symbol needed by $$l"; exit 1; }; true; done
	@echo "== size limits and recursion"
	python3 tools/size_limits.py .

# ---- coverage ---------------------------------------------------------------------------------
cover: test stack-test
	@mkdir -p $(OUT)
	@{ for m in line branch; do \
	    echo "## merged (both variants) $$m coverage of src/os_*.c (gcovr)"; \
	    gcovr -r . $(foreach v,$(VARIANTS),$(OUT)/host-$(v)) --filter 'src/os_.*\.c' \
	        --merge-mode-functions=merge-use-line-0 \
	        --exclude-unreachable-branches --exclude-throw-branches \
	        --txt-metric $$m --txt 2>&1 | grep -v '^\(Warning\|\*\*\*\)'; \
	  done; \
	  for v in $(VARIANTS); do \
	  for m in line branch; do \
	    echo "## $$v $$m coverage of src/os_*.c (gcovr)"; \
	    gcovr -r . $(OUT)/host-$$v --object-directory $(OUT)/host-$$v --filter 'src/os_.*\.c' \
	        --exclude-unreachable-branches --exclude-throw-branches \
	        --txt-metric $$m --txt 2>&1 | grep -v '^\(Warning\|\*\*\*\)'; \
	  done; done; } > $(OUT)/report-cover.txt
	@echo "cover: report in $(OUT)/report-cover.txt"; grep -E '^(src/|TOTAL)' $(OUT)/report-cover.txt | head -40
	python3 tools/cover_gate.py $(OUT)/report-cover.txt tools/coverage_gaps.txt

# Golden frames of the independent Python builder and of the 1.4 peer, as C tables.
# Run with RUN_COPYBACK="test/golden_py" (see tools/run-in-container.sh).
golden-py:
	python3 tools/ost_frame.py --golden test/golden_py
	python3 tools/ost_frame.py --iop iop/golden test/golden_py

# ==== verification layer: error classes, sanitizers, fuzzing, gates ===========================
# Own build variants of the host tests, each in out/<name>-<VARIANT>/ with its own suite list:
#   err       the OST-ERR and OST-VER suites, full sweeps (all triples, 10^6 random patterns), -O2
#   san       every suite of `test` with AddressSanitizer and UndefinedBehaviorSanitizer
#   fuzz      the receive-path fuzz driver tools/fuzz_rx.c on the san objects
ERRTESTS := $(sort $(wildcard test/test_os_err*.c test/test_os_ver*.c))
SAN := -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer
HOSTX_COMMON := $(WARN) -DOS_HOST_TEST $(INC) -Itest -Itest/fi

# HOSTX_SUITES(name, tests): the registration include of a build variant.
define HOSTX_SUITES
$(OUT)/$(1)/os_suites.inc: $(2) Makefile tools/mk_suites.sh
	@mkdir -p $$(dir $$@)
	tools/mk_suites.sh $$@ $(2)
endef
# HOSTX_VAR(name, flags, tests, variant): objects and the ostest binary of one variant.
define HOSTX_VAR
$(OUT)/$(1)-$(4)/%.o: %.c $(OUT)/$(1)/os_suites.inc gen/os_params_gen.h
	@mkdir -p $$(dir $$@)
	$(HOST_CC) $(HOSTX_COMMON) $(2) -I$(OUT)/$(1) $(CFG_$(4)) -c $$< -o $$@
$(OUT)/$(1)-$(4)/ostest: $(patsubst %.c,$(OUT)/$(1)-$(4)/%.o,$(SRC) $(APPSRC) $(HOSTPORT) $(3) $(TESTHELP) \
                         test/test_main.c test/host_io.c)
	$(HOST_CC) $(2) $$^ -o $$@
endef
$(eval $(call HOSTX_SUITES,err,$(ERRTESTS)))
$(eval $(call HOSTX_SUITES,san,$(TESTS)))
$(foreach v,$(VARIANTS),$(eval $(call HOSTX_VAR,err,-O2 -g -DOST_ERR_FULL,$(ERRTESTS),$(v))))
$(foreach v,$(VARIANTS),$(eval $(call HOSTX_VAR,san,-O0 -g -Wno-error $(SAN),$(TESTS),$(v))))

err: $(foreach v,$(VARIANTS),$(OUT)/err-$(v)/ostest)
	@set -e; for v in $(VARIANTS); do \
	  echo "== err (every flip, pair and triple, 10^6 random patterns, -O2) $$v"; \
	  ./$(OUT)/err-$$v/ostest; \
	done

sanitize: $(foreach v,$(VARIANTS),$(OUT)/san-$(v)/ostest)
	@set -e; for v in $(VARIANTS); do \
	  echo "== ASan + UBSan, every suite, $$v"; \
	  ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
	      ./$(OUT)/san-$$v/ostest; \
	done

# Fuzz driver on the sanitizer objects (the test runner's main is renamed away).
FUZZ_N ?= 1000000
FUZZ_SEED ?= 1
$(OUT)/fuzz/os_suites.inc: Makefile tools/mk_suites.sh
	@mkdir -p $(dir $@)
	tools/mk_suites.sh $@
define FUZZ_VAR
$(OUT)/fuzz-$(1)/%.o: %.c $(OUT)/fuzz/os_suites.inc gen/os_params_gen.h
	@mkdir -p $$(dir $$@)
	$(HOST_CC) $(HOSTX_COMMON) -O0 -g -Wno-error $(SAN) -Itest/stack -I$(OUT)/fuzz -Dmain=os_test_main_unused \
	    $(CFG_$(1)) -c $$< -o $$@
$(OUT)/fuzz-$(1)/tools/fuzz_rx.o: tools/fuzz_rx.c $(OUT)/fuzz/os_suites.inc gen/os_params_gen.h
	@mkdir -p $$(dir $$@)
	$(HOST_CC) $(HOSTX_COMMON) -O0 -g -Wno-error $(SAN) -Itest/stack $(CFG_$(1)) -c $$< -o $$@
$(OUT)/fuzz-$(1)/fuzz_rx: $(patsubst %.c,$(OUT)/san-$(1)/%.o,$(SRC) $(APPSRC) $(HOSTPORT) $(TESTHELP) \
                          test/host_io.c) $(OUT)/fuzz-$(1)/test/test_main.o \
                          $(OUT)/fuzz-$(1)/test/stack/node.o $(OUT)/fuzz-$(1)/tools/fuzz_rx.o
	$(HOST_CC) $(SAN) $$^ -o $$@
endef
$(foreach v,$(VARIANTS),$(eval $(call FUZZ_VAR,$(v))))

fuzz: $(foreach v,$(VARIANTS),$(OUT)/fuzz-$(v)/fuzz_rx)
	@set -e; for v in $(VARIANTS); do \
	  echo "== fuzz $$v: seed $(FUZZ_SEED), $(FUZZ_N) patterns (ASan + UBSan)"; \
	  ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
	      ./$(OUT)/fuzz-$$v/fuzz_rx $(FUZZ_SEED) $(FUZZ_N); \
	done

# Residual error rate: Tab. 124 regression (OST-VER-02) and the rates of the YAML (OST-VER-03).
rs:
	python3 tools/rs_check.py --rates --report --yaml $(YAML)

# Hand-made mutants (OST-VER-07, 08): a stack build without the sub frame compare, and one without
# the CT order check. The tests that guard those checks must fail on them (proof they can fail).
MUT := $(OUT)/mut
mutants: test
	@mkdir -p $(MUT)/gcov
	@set -e; v=DEVICE; $(PICKCFG); \
	sed 's/return diff == 0u ? OS_REJ_NONE : OS_REJ_COMPARE;/return (diff | 1u) != 0u ? OS_REJ_NONE : OS_REJ_COMPARE;/' \
	    src/os_frame_dec.c > $(MUT)/os_frame_dec.c; \
	sed 's/if (d == 0u || d >= OS_SPDO_CT_HALF) {/if ((d | 1u) == 0u) {/' \
	    src/os_spdo_rx.c > $(MUT)/os_spdo_rx.c; \
	cmp -s src/os_frame_dec.c $(MUT)/os_frame_dec.c && { echo "mutant 1 not applied"; exit 1; }; \
	cmp -s src/os_spdo_rx.c $(MUT)/os_spdo_rx.c && { echo "mutant 2 not applied"; exit 1; }; \
	for m in os_frame_dec:OST_ERR_06 os_spdo_rx:OST_ERR_10; do \
	  f=$${m%%:*}; t=$${m##*:}; \
	  $(HOST_CC) $(HOST_FLAGS) -Isrc $$c -c $(MUT)/$$f.c -o $(MUT)/$$f.o; \
	  $(HOST_CC) --coverage $(MUT)/$$f.o \
	      $$(echo "$(HOST_OBJS_DEVICE)" | tr ' ' '\n' | grep -v "src/$$f.o" | tr '\n' ' ') \
	      -o $(MUT)/$$f.bin; \
	  if GCOV_PREFIX=$$(pwd)/$(MUT)/gcov ./$(MUT)/$$f.bin > $(MUT)/$$f.log 2>&1; then \
	    echo "mutant $$f survived: the tests did not fail"; exit 1; fi; \
	  grep -q "FAIL $$t " $(MUT)/$$f.log || { echo "mutant $$f: $$t did not fail"; exit 1; }; \
	  echo "mutant $$f: killed by $$t"; \
	done

# Static gates of OST-VER: wider warning set, bounded loops, Python tools, golden table drift,
# stack depth, and the two gate fixtures (VER-09 stack depth, VER-10 coverage).
WIDE := -Wcast-qual -Wswitch-enum -Wdouble-promotion -Wformat=2 -Wcast-align -Wundef
widewarn:
	@echo "== wider warning set on every source (host and target seam)"
	@set -e; for v in $(VARIANTS); do $(PICKCFG); for f in $(SRC) $(APPSRC) $(HOSTPORT); do \
	  gcc $(WARN) $(WIDE) -O1 -fsyntax-only -ffreestanding -DOS_HOST_TEST $(INC) \
	      $$c $$f; \
	done; done
	@echo "== bounded loops: no while(1) and no for(;;) in the stack"
	@if grep -nE 'while[[:space:]]*\((1|true)\)|for[[:space:]]*\([[:space:]]*;[[:space:]]*;' \
	    $(SRC) $(APPSRC) $(TGTPORT) $(HOSTPORT); then echo "unbounded loop"; exit 1; fi

pytools:
	@echo "== Python tools: mypy strict, self-tests, golden tables"
	cd tools && mypy --strict --ignore-missing-imports --cache-dir=/tmp/mypy rs_check.py \
	    ost_frame.py stack_depth.py ost_proxy.py cover_gate.py size_report.py
	python3 tools/ost_frame.py --selftest
	python3 tools/ost_proxy.py --selftest
	python3 tools/ost_frame.py --golden $(OUT)/golden_py
	python3 tools/ost_frame.py --iop iop/golden $(OUT)/golden_py
	@for f in test/golden_py/golden_py_gen.h test/golden_py/golden_iop_gen.h; do \
	  cmp -s $$f $(OUT)/golden_py/$$(basename $$f) || { echo "$$f drifted: run make golden-py"; exit 1; }; \
	done

SDV := $(OUT)/sd
# Public functions of the example that it installs as hooks (called through pointers).
SD_HOOKS := tfl_tick,tfl_sn_op,tfl_stagger_us
sdepth:
	@echo "== worst stack depth of the pass entry (target, Thumb-2) against stack_budget_bytes"
	@set -e; for v in $(VARIANTS); do $(PICKCFG); mkdir -p $(SDV)-$$v; \
	  for f in $(SRC) $(APPSRC); do arm-none-eabi-gcc $(WARN) $(TGT_FLAGS) -fcallgraph-info=su $(ARM_COMMON) \
	      $(ARM_ISA_thumb) $(INC) $$c -c $$f -o $(SDV)-$$v/$$(basename $$f .c).o; done; \
	  python3 tools/stack_depth.py $(SDV)-$$v --entry os_stack_pass --header gen/os_params_gen.h \
	      --callbacks $(SD_HOOKS) \
	      | tee $(OUT)/report-stack-$$v.txt; \
	done
	@echo "== OST-VER-09: the script on a fixture with a known chain"
	@mkdir -p $(SDV)-fix
	arm-none-eabi-gcc -Os -mcpu=cortex-r4 -mthumb -mbig-endian -mbe32 -mfloat-abi=soft -fstack-usage \
	    -fcallgraph-info=su -c tools/fixtures/stackdepth_fix.c -o $(SDV)-fix/fix.o
	python3 tools/stack_depth.py $(SDV)-fix --entry fx_a --expect-chain fx_a,fx_b,fx_c --budget 4096
	@if python3 tools/stack_depth.py $(SDV)-fix --entry fx_a --budget 8; then \
	  echo "fixture above the budget did not fail"; exit 1; fi; echo "fixture above budget fails: ok"

COVFIX := $(OUT)/covfix
covfix:
	@echo "== OST-VER-10: the coverage gate on a fixture with one uncovered branch"
	@mkdir -p $(COVFIX)
	cp tools/fixtures/cover_fix.c $(COVFIX)/cover_fix.c
	cd $(COVFIX) && gcc --coverage -O0 -o fix cover_fix.c && ./fix
	{ echo "## merged (both variants) line coverage of the fixture"; \
	  gcovr -r $(COVFIX) $(COVFIX) --object-directory $(COVFIX) --txt-metric line --txt 2>/dev/null \
	  | sed 's#^cover_fix.c#src/cover_fix.c#'; } > $(COVFIX)/report.txt
	: > $(COVFIX)/none.txt
	@if python3 tools/cover_gate.py $(COVFIX)/report.txt $(COVFIX)/none.txt; then \
	  echo "gate did not fail on an unlisted gap"; exit 1; fi
	echo "src/cover_fix.c:$$(grep -n 'never reached' $(COVFIX)/cover_fix.c | cut -d: -f1) fixture" \
	    > $(COVFIX)/listed.txt
	python3 tools/cover_gate.py $(COVFIX)/report.txt $(COVFIX)/listed.txt

ver: widewarn pytools sdepth covfix rs
	@echo "ver: OST-VER gates passed"

# Big-endian integration test: one CONTROLLER and seven DEVICE nodes in one qemu-armeb process, built
# like the host stack-test (partial link and symbol prefixes) from the big-endian objects.
STKB := $(OUT)/stack-be
define BE_NODE_RULES
$(STKB)/node-$(1).o: $$(patsubst %.c,$(OUT)/be-$(1)/%.o,$$(SRC) $$(APPSRC) $$(HOSTPORT) test/tb_sod.c \
                     test/stack/node.c)
	@mkdir -p $$(dir $$@)
	arm-none-eabi-gcc $(ARM_COMMON) -marm -nostdlib -r $$^ -o $$@
	arm-none-eabi-nm -g --defined-only $$@ | awk 'NF == 3 {print $$$$3}' | sort -u > $$@.syms
endef
define BE_PREFIXED
$(STKB)/$(2).o: $(STKB)/node-$(1).o
	sed 's/.*/& $(2)_&/' $$<.syms > $$@.map
	arm-none-eabi-objcopy --redefine-syms=$$@.map $$< $$@
endef
$(foreach v,$(VARIANTS),$(eval $(call BE_NODE_RULES,$(v))))
$(eval $(call BE_PREFIXED,CONTROLLER,d))
$(foreach k,$(STK_DEVICES),$(eval $(call BE_PREFIXED,DEVICE,a$(k))))
$(STKB)/%.o: %.c $(STK)/os_suites.inc gen/os_params_gen.h
	@mkdir -p $(dir $@)
	arm-none-eabi-gcc $(WARN) -O1 -g $(ARM_COMMON) -marm -ffreestanding -DOS_HOST_TEST -DOS_BE_TEST \
	    $(INC) -Itest -Itest/stack -I$(STK) $(CFG_CONTROLLER) -c $< -o $@
$(STKB)/stack-be: $(OUT)/be-CONTROLLER/start.o $(STKB)/test/test_main.o \
                  $(patsubst %.c,$(STKB)/%.o,$(STK_SRC)) \
                  $(STKB)/test/be/os_be_rt.o $(STKB)/d.o $(foreach k,$(STK_DEVICES),$(STKB)/a$(k).o) \
                  test/be/link.ld
	arm-none-eabi-gcc $(ARM_COMMON) -marm -nostdlib -static -Wl,-T,test/be/link.ld \
	    -Wl,--no-warn-rwx-segments $(filter %.o,$^) -o $@

be-stack-test: $(STKB)/stack-be
	@readelf -h $(STKB)/stack-be | grep -q "big endian" || { echo "not big endian"; exit 1; }
	@echo "== big-endian integration test (1 CONTROLLER + 7 DEVICE, qemu-armeb)"; qemu-armeb $(STKB)/stack-be
be-test: be-stack-test

# ---- interop with the 1.4 peer -----------------------------------------------------------
# Runs in the image mwos-iop:0.1 (docker/iop.Dockerfile: it holds the 1.4 sources), not in
# mwos-tool, and is not part of `all`: tools/run-in-container.sh -i mwos-iop:0.1 iop. It builds
# our stack as host nodes from src/ and port/host and runs every OST-IOP row against the 1.4 peer
# (see iop/README.md).
.PHONY: iop
iop:
	$(MAKE) -C iop iop

clean:
	rm -rf $(OUT)
