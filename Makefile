
RTL := $(wildcard rtl/*.v)
BUILD := build
SIM := iverilog
VVP := vvp
YOSYS := yosys
.PHONY: test synth acceptance clean
$(BUILD):
	mkdir -p $(BUILD)
$(BUILD)/tb_core: $(RTL) tests/tb_core.sv | $(BUILD)
	$(SIM) -g2012 -Wall -Wno-timescale -s tb_core -o $@ $(RTL) tests/tb_core.sv
$(BUILD)/tb_units: $(RTL) tests/tb_units.sv | $(BUILD)
	$(SIM) -g2012 -Wall -Wno-timescale -s tb_units -o $@ $(RTL) tests/tb_units.sv
test: $(BUILD)/tb_units $(BUILD)/tb_core
	$(VVP) $(BUILD)/tb_units
	$(VVP) $(BUILD)/tb_core
synth: | $(BUILD)
	$(YOSYS) -Q -T -l $(BUILD)/synth.log -p 'read_verilog $(RTL); hierarchy -check -top reader_scanner; proc; select -assert-none t:$$dlatch; synth -top reader_scanner; check -assert; select -assert-none t:$$_DLATCH_*; select -assert-max 13000 t:$$_*; stat'
acceptance: $(BUILD)/tb_core
	$(VVP) $(BUILD)/tb_core +acceptance
clean:
	rm -rf $(BUILD)
