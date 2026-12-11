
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
$(BUILD)/tb_dual: $(RTL) tests/tb_dual.sv | $(BUILD)
	$(SIM) -g2012 -Wall -Wno-timescale -s tb_dual -o $@ $(RTL) tests/tb_dual.sv
test: $(BUILD)/tb_units $(BUILD)/tb_core $(BUILD)/tb_dual
	$(VVP) $(BUILD)/tb_units
	$(VVP) $(BUILD)/tb_core
	$(VVP) $(BUILD)/tb_dual
synth: | $(BUILD)
	$(YOSYS) -Q -T -l $(BUILD)/synth.log -p 'read_verilog $(RTL); hierarchy -check -top reader_scanner; proc; select -assert-none t:$$dlatch; synth -top reader_scanner; check -assert; select -assert-none t:$$_DLATCH_*; select -assert-max 13000 t:$$_*; stat'
	$(YOSYS) -Q -T -l $(BUILD)/synth_dual.log -p 'read_verilog $(RTL); hierarchy -check -top dual_scanner; proc; select -assert-none t:$$dlatch; synth -top dual_scanner; check -assert; select -assert-none t:$$_DLATCH_*; select -assert-max 13000 t:$$_*; stat'
acceptance: $(BUILD)/tb_core $(BUILD)/tb_dual
	$(VVP) $(BUILD)/tb_core +acceptance
	$(VVP) $(BUILD)/tb_dual +acceptance
clean:
	rm -rf $(BUILD)
