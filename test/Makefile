# Minimal Tiny Tapeout convenience wrapper delegating to the converged pytest + cocotb suite.
# Preserves TT CLI env vars: SIM, GATES, GL_NETLIST, SDF_FILE, SDF_TIMING, WAVES, AMS_NGSPICE,
# SPEF_FILE, NUM_SAMPLES, TT_CORE_RTL, PDK_ROOT, and COCOTB_TEST_FILTER (mapped to pytest `-k`
# keyword expressions with `|` converted to ` or `).

SIM         ?= verilator
GATES       ?=
SDF_FILE    ?=
SDF_TIMING  ?= max
WAVES       ?= $(if $(filter yes,$(GATES)),0,1)
AMS_NGSPICE ?=
PYTEST      ?= pytest

export SIM GATES SDF_FILE SDF_TIMING WAVES AMS_NGSPICE
unexport COCOTB_TEST_FILTER

AMS_NGSPICE_LC := $(shell printf '%s' '$(strip $(AMS_NGSPICE))' | tr '[:upper:]' '[:lower:]')
AMS_TESTS := $(if $(filter 1 true yes on require,$(AMS_NGSPICE_LC)),test_top_cocotb_extams.py,)
FILTER_EXPR := $(if $(COCOTB_TEST_FILTER),tt and ($(subst |, or ,$(COCOTB_TEST_FILTER))),tt)

.PHONY: all test clean

all: test

results.xml: test

test:
	$(PYTEST) test_top_cocotb.py test_tt_cocotb.py $(AMS_TESTS) \
		-k "$(FILTER_EXPR)" \
		--junitxml=results.xml \
		-v

clean:
	rm -rf sim_build results*.xml *.fst *.vcd *.fst.hier __pycache__
