# STRIDE

STRIDE is an FPGA matching pipeline for streams of literal and pointer tokens. It receives data over Ethernet, looks up state transitions in a BRAM-backed state transition table (STT), verifies referenced data, and returns indexed states over UDP.

The project also supports in-band STT updates: a validated control packet pauses the matching pipeline, writes a batch of table entries, and resumes processing without resetting pipeline state.

## Repository Layout

| Path | Purpose |
| --- | --- |
| `project_1.srcs/sources_1/new/` | RTL for the datapath, STT wrapper, update controller, and Ethernet interfaces |
| `project_1.srcs/sources_1/ip/` | Xilinx IP configurations and supplied IP artifacts |
| `project_1.srcs/sim_1/new/` | Original board-level simulation testbench |
| `project_1.srcs/constrs_1/new/` | Board pin constraints |
| `project_1.tcl` | Exported Vivado project restoration script |
| `scripts/` | STT IP configuration and update-packet utilities |
| `tests/` | Portable STT update and pipeline pause/resume regressions |
| `docs/` | Protocol and integration documentation |
| `demo/` | File-436 token trace and simulation stimulus generator |

## Vivado Setup

Use **Vivado 2024.2**, the version used to export the project. Other versions may report restoration or IP compatibility errors.

From the Vivado Tcl Console, change to the repository root and restore the project:

```tcl
cd /path/to/stride
source project_1.tcl
```

The export creates a project in a separate output directory. Keep the generated project separate from the source and restoration files. The script can also be selected through **Tools > Run Tcl Scripts** after setting the working directory.

The original export references files not present in this checkout, including the STT initialization file `transition.coe` and some older simulation assets. Restore those dependencies from the original project or use an existing configured project. Do not replace the STT initialization file with an unrelated rule set.

## In-band STT Updates

The default update destination is **192.168.0.234:21332** (UDP port `0x5354`). Each packet contains 1 to 128 address/state pairs. The controller validates and buffers the entire payload before pausing the pipeline and committing its writes.

The checked-in STT IP is a ROM configuration. Before synthesis, run the following in an open project that uses the updated RTL:

```tcl
source scripts/configure_stt_update.tcl
```

The root restoration script invokes this configuration step automatically. It regenerates STT as writable dual-port RAM with the required read latency and port behavior.

To build a payload without sending it:

```bash
python3 scripts/stt_update.py 0x61:0x401
```

To send it to a connected board:

```bash
python3 scripts/stt_update.py --host 192.168.0.234 0x61:0x401
```

See [In-band STT Updates](docs/stt_inband_update.md) for the packet format, pause timing, failure handling, update semantics, and hardware integration requirements. No network acknowledgement is currently implemented.

## Portable Regression

Install Python 3 and Icarus Verilog, then run from the repository root:

```bash
python3 tests/run_tests.py
```

The regression checks packet validation, STT writes/readback, and pipeline freezing and resumption. Literal-only and pointer-containing outputs are compared against unpaused baselines. Generated files and logs are stored under `work/stt_tests/`.

These tests use behavioral IP models. Run Vivado IP simulation, synthesis, timing analysis, and board validation before treating a build as hardware-qualified.

## Current Implementation and Paper Version

The released RTL favors debugging and differs from the paper implementation:

| Aspect | Paper implementation | Current repository |
| --- | --- | --- |
| Processing | Processes incoming data as it arrives | Buffers the input stream before starting the initial scan |
| Reported states | Reports accepting-state matches | Emits every state to make execution traces easier to inspect |
| Result delivery | Uses output buffering | Collects results in an output FIFO and starts transmission after collection completes |

The large input and output FIFOs increase BRAM consumption relative to the core matching logic. Several modules retain commented-out earlier implementations for reference.

## File-436 Demo

See the [demo instructions](demo/README.md) for the sample token stream, stimulus generation, and Vivado simulation setup.

## Source Encoding

Project-maintained RTL comments and Markdown documentation are written in English and saved as UTF-8. Generated Xilinx IP artifacts retain their vendor-provided contents.
