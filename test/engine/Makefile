# Engine-level tests: RTL vs golden model in lockstep, sigrok as protocol oracle.
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR ?= $(CURDIR)/../../src
VERILOG_SOURCES = $(SRC_DIR)/rosetta_engine.v $(SRC_DIR)/rosetta_fifo.v $(CURDIR)/rosetta_engine_tb.v
COMPILE_ARGS += -g2012
TOPLEVEL = rosetta_engine_tb
COCOTB_TEST_MODULES ?= test_uart_tx,test_edges,test_random
export PYTHONPATH := $(CURDIR)/../../tools:$(CURDIR):$(PYTHONPATH)
include $(shell cocotb-config --makefiles)/Makefile.sim
