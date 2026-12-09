# Simulates Rocket cores with CHI Issue B ports and a Home Node model, in Verilator. See docs/src/chi.md.
#
#   make CORES=2            build the simulator, build/2/sim
#   make CORES=2 run        run the coherence test, with SEED=1
#   make CORES=2 errtest    check how error responses of the Home Node are handled
#
# Needs: mill and a JDK (as the rest of rocket-chip), firtool, verilator, and a RISC-V gcc.
CORES   ?= 1
SEED    ?= 1
THREADS ?= $(CORES)
CONFIG  := freechips.rocketchip.system.CHI$(word $(CORES),Single Dual 3 Quad)CoreConfig
SWFLAGS ?= -DSWEEP_KB=64
CROSS   ?= riscv64-linux-gnu-
MILL    ?= mill
CHISEL  ?= 6.7.0

ROOT := $(abspath ..)
B    := build/$(CORES)
NRN  := $(shell expr $(CORES) + 1)
JAR  := $(ROOT)/out/rocketchip/$(CHISEL)/assembly.dest/out.jar

all: $(B)/sim

$(JAR): $(shell find $(ROOT)/src/main/scala -name '*.scala')
	cd $(ROOT) && $(MILL) -i 'rocketchip[$(CHISEL)].assembly'
	touch $@

# The elaboration has to run in $(ROOT), where the boot ROM is
$(B)/rtl/CHIHarness.sv: $(JAR)
	rm -rf $(B)/fir $(B)/rtl; mkdir -p $(B)/fir
	cd $(ROOT) && java -jar $(JAR) --dir $(abspath $(B))/fir --top freechips.rocketchip.system.CHIHarness --config $(CONFIG) \
	  > $(abspath $(B))/elaborate.log
	firtool $(B)/fir/CHIHarness.fir --annotation-file=$(B)/fir/CHIHarness.anno.json --disable-annotation-unknown \
	  --split-verilog --lowering-options=disallowLocalVariables -o=$(B)/rtl

$(B)/sim: $(B)/rtl/CHIHarness.sv main.cpp home_node.hpp flit.hpp
	verilator --cc --exe --build -j 0 -O3 --threads $(THREADS) -Wno-fatal -Wno-lint -Wno-style --no-timing --assert \
	  +define+PRINTF_COND=0 --top-module CHIHarness -Mdir $(B)/obj -I$(B)/rtl $(B)/rtl/*.sv \
	  -CFLAGS "-O2 -std=c++20 -DNRN=$(NRN)" main.cpp -o ../sim

$(B)/%.bin: sw/%.c sw/start.S sw/lib.c sw/lib.h sw/link.ld
	@mkdir -p $(B)
	$(CROSS)gcc -march=rv64gc -mabi=lp64d -mcmodel=medany -O2 -ffreestanding -fno-builtin -fno-common -fno-pic \
	  -fno-stack-protector -nostdlib -nostartfiles -static -Wall -DNHARTS=$(CORES) $(SWFLAGS) -o $(B)/$*.elf \
	  sw/start.S sw/lib.c $< -T sw/link.ld -Wl,--build-id=none -lgcc
	$(CROSS)objcopy -O binary $(B)/$*.elf $@

# the coherence test
run: $(B)/sim $(B)/cohtest.bin
	$(B)/sim -s $(SEED) $(B)/cohtest.bin

# error responses (DERR, NDERR) from the Home Node
errtest: $(B)/sim $(B)/errtest.bin
	$(B)/sim -s $(SEED) -o errors=1 $(B)/errtest.bin

clean:
	rm -rf build

.PHONY: all run errtest clean
