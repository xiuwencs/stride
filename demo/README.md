# File-436 Demo

This demo provides a representative input trace for the STRIDE processing pipeline. The input file, `input/436-www.telegram.org.txt.bin`, is a preprocessed stream of 32-bit literal and pointer tokens.

## Generate the Stimulus

From the repository root, run:

```bash
python3 demo/scripts/generate_tb.py
```

The generator reads the bundled input file and writes `demo/generated/generated_436_stimulus.vh`. It builds Ethernet/IPv4/UDP stimulus with the nibble ordering used by the original testbench. The generated file contains declarations and procedural blocks intended for integration into a compatible testbench.

To use a different trace or output location:

```bash
python3 demo/scripts/generate_tb.py --input /path/to/tokens.bin --output /path/to/stimulus.vh
```

## Run in Vivado

1. Open Vivado 2024.2 and restore or open a compatible project.
2. Ensure the simulation top is `tb_main` and that the testbench uses the generated stimulus if you want to exercise this particular trace. The launch script adds an include directory; it does not insert an include into the testbench or replace existing stimulus blocks.
3. From the repository root, run:

```tcl
source demo/run_436_demo.tcl
```

The script selects `tb_main`, adds `demo/generated` to the simulation include path, and runs behavioral simulation for **300 microseconds**. Inspect the waveform and completion/status signals to confirm processing; reaching the configured runtime is not an automatic correctness check.

`demo/project_3.tcl` is an older project export with dependencies on the original `project_3.srcs` layout. Those dependencies must be available or its paths adjusted before it can restore that project. See the root [README](../readme.md) for the current project setup and missing restoration dependencies.

If the project uses the in-band update RTL, regenerate the writable STT IP as described in [In-band STT Updates](../docs/stt_inband_update.md) before compiling the simulation.

## Automated STT Regression

The file-436 waveform demo is separate from the automated update regression. To validate update packets and pipeline pause/resume behavior, run:

```bash
python3 tests/run_tests.py
```
