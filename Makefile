.PHONY: test model sim synth clean

test: model sim

model:
	cd model && python3 -m unittest -v

sim:
	./hw/scripts/run_sim.sh

synth:
	mkdir -p build/synth
	cd build/synth && vivado -mode batch -source ../../hw/scripts/synth_check.tcl

clean:
	rm -rf build
