# traffic_light_control

#Jeery and Adeeb on work


## Build and test

Requires Python 3.9+ and Vivado on `PATH`.

| Command | Purpose |
|---|---|
| `make test` | Reference model tests and RTL simulation |
| `make sim SEED=2` | RTL simulation with another random seed |
| `make synth` | Out-of-context synthesis and timing for the Kria K26 |
| `make selftest-bit` | Build the KV260 self-test bitstream |
| `make selftest-run` | Load it over JTAG and check the results |

The self-test replaces the running FPGA design until the board is rebooted.

## Layout

| Path | Contents |
|---|---|
| `hw/rtl` | Synthesizable Verilog |
| `hw/tb` | Self-checking testbenches |
| `hw/board` | KV260 self-test design and constraints |
| `hw/scripts` | Simulation and synthesis scripts |
| `sw/tools` | Live view, radar recorder and camera check for the KV260 |
| `data/radar` | Recorded LD2450 data used as test input |
| `model` | Python reference model and vector generator |
