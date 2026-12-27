SYNTH_TOPS := radar_frontend radar_target_filter pedestrian_zone_detector sensor_fusion \
              vehicle_density_estimator adaptive_timer system_monitor traffic_controller nightcross_core

.PHONY: test model sim synth selftest-bit selftest-run clean

test: model sim

model:
	cd model && python3 -m unittest -v

sim:
	./hw/scripts/run_sim.sh

synth: $(addprefix synth-,$(SYNTH_TOPS))

synth-%:
	mkdir -p build/synth/$*
	cd build/synth/$* && vivado -mode batch -source ../../../hw/scripts/synth_check.tcl -tclargs $*

selftest-bit:
	rm -rf build/selftest && mkdir -p build/selftest
	python3 model/gen_radar_vectors.py --count 200 --out build/selftest
	cd build/selftest && vivado -mode batch -source ../../hw/scripts/build_selftest.tcl

selftest-run:
	cd build/selftest && vivado -mode batch -nojournal -log run.log -source ../../hw/scripts/run_selftest.tcl

clean:
	rm -rf build
