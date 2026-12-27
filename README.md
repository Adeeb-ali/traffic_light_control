# traffic_light_control

#Jeery and Adeeb on work


## Build and test

Requires Python 3.9+ and Vivado on `PATH`.

| Command | Purpose |
|---|---|
| `make test` | Reference model tests and RTL simulation |
| `make sim SEED=2` | RTL simulation with another random seed |
| `make synth` | Out-of-context synthesis and timing for the Kria K26 |

## Layout

| Path | Contents |
|---|---|
| `hw/rtl` | Synthesizable Verilog |
| `hw/tb` | Self-checking testbenches |
| `hw/scripts` | Simulation and synthesis scripts |
| `model` | Python reference model and vector generator |
