SYNTH_TOPS := radar_frontend traffic_controller

.PHONY: test model sim synth clean

test: model sim

model:
	cd model && python3 -m unittest -v

sim:
	./hw/scripts/run_sim.sh

synth: $(addprefix synth-,$(SYNTH_TOPS))

synth-%:
	mkdir -p build/synth/$*
	cd build/synth/$* && vivado -mode batch -source ../../../hw/scripts/synth_check.tcl -tclargs $*

clean:
	rm -rf build
