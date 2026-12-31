# cocotb test of the protocol emulator (Tiny Tapeout template layout).
#   make                RTL simulation with the IHP SRAM behavioral models
#   make GATES=yes      gate-level simulation of the hardened netlist (copied in
#                       as gate_level_netlist.v by the GDS action); needs PDK_ROOT
# See https://docs.cocotb.org/en/stable/quickstart.html

SIM ?= icarus
FST ?= -fst
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(CURDIR)/../src
PROJECT_SOURCES = tt_um_lucas_rigsby_protoemu.v host_spi.v core.v engine.v slot_sched.v latch_word.v clk_gate.v pe_fifo.v imem.v imem_bank.v dmem.v dmem_bank.v rst_sync.v

# IHP SRAM behavioral models, vendored from IHP-Open-PDK 89d42ee6
# (libs.ref/sg13cmos5l_sram/verilog), see ihp_sram/README.md
SRAM_MODEL_DIR ?= $(CURDIR)/ihp_sram
SRAM_MODELS = $(SRAM_MODEL_DIR)/RM_IHPSG13_1P_core_behavioral.v \
              $(SRAM_MODEL_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
              $(SRAM_MODEL_DIR)/RM_IHPSG13_1P_64x16_c2.v \
              $(SRAM_MODEL_DIR)/RM_IHPSG13_1P_512x32_c2_bm_bist.v

# SIM selects the behavioral models over the black boxes in src/sram_bb.v;
# FUNCTIONAL selects the zero-delay functional view of the SRAM models
COMPILE_ARGS += -DSIM -DFUNCTIONAL

ifneq ($(GATES),yes)

SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

SIM_BUILD = sim_build/gl
COMPILE_ARGS += -DGL_TEST
COMPILE_ARGS += -DUNIT_DELAY=\#1
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(CURDIR)/gate_level_netlist.v

endif

VERILOG_SOURCES += $(SRAM_MODELS)

COMPILE_ARGS += -I$(SRC_DIR)

VERILOG_SOURCES += $(CURDIR)/tb.v
TOPLEVEL = tb

COCOTB_TEST_MODULES = test

include $(shell cocotb-config --makefiles)/Makefile.sim
