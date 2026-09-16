# In-band STT Updates

The existing Ethernet interface accepts special UDP packets that modify the state transition table (STT). The default destination is `192.168.0.234:21332`; port `21332` is `0x5354` and is configurable through `main.STT_UPDATE_PORT`.

Other UDP ports retain the ordinary token-input behavior, even if their payload begins with `STTU`. Packets addressed to the update port go exclusively to the update controller. They do not enter the token FIFO or assert ordinary-data completion signals.

## Packet Format

All fields use network byte order (big-endian). Each word is 32 bits. Send updates as unfragmented IPv4 UDP packets.

| Word offset | Contents |
| --- | --- |
| 0 | Magic: `0x53545455`, the ASCII string `STTU` |
| 1 | Bits `[31:24]`: version `1`; bits `[23:16]`: opcode `1` (write); bits `[15:0]`: entry count N |
| 2 + 2i | STT address for entry i; bits above the configured address width must be zero |
| 3 + 2i | Next-state value for entry i; bits above the configured state width must be zero |
| 2 + 2N | Checksum: the 32-bit two's complement of the sum of all preceding words |

The sum of every word, including the checksum, must be zero modulo `2^32`. The payload length must be exactly `12 + 8*N` bytes. The default limit is `1 <= N <= 128`, giving a maximum payload of 1036 bytes. If a packet contains the same address more than once, the last entry wins.

With the default `STATE_WIDTH=11` and `LITERAL_WIDTH=8`, addresses are 18 bits (`0..0x3ffff`) and next-state values are 11 bits (`0..0x7ff`). The next-state value retains the existing accepting-state flag. Address construction matches the normal lookup path:

```text
address = ((previous_state & 0x3ff) << 8) | literal
```

For example, address `0x61` selects the transition from state 0 on literal `a`.

## Build or Send an Update

Run these commands from the repository root:

```bash
# Print a payload as hexadecimal without sending network traffic.
python3 scripts/stt_update.py 0x61:0x401

# Save a raw UDP payload.
mkdir -p work
python3 scripts/stt_update.py --output work/update.bin 0x61:0x401

# Send two entries to the board.
python3 scripts/stt_update.py --host 192.168.0.234 0x61:0x401 0x62:0x002
```

The script sends network traffic only when `--host` is specified. There is currently no network acknowledgement or readback command. A `Sent` message means that the payload was handed to the host's UDP stack, not that the FPGA confirmed the update.

## Pause, Commit, and Resume

1. At the end of the UDP header, `udp_rx` reports the packet type, payload length, and start pulse. It then emits payload words and a completion or abort event.
2. `stt_inband_update` buffers addresses and states and accumulates the checksum. The matching pipeline continues running during reception and validation.
3. After validation, the controller enters `COMMIT`, asserts `stt_update_busy`, and deasserts `pipeline_ce`. It writes one entry per clock cycle. An N-entry update pauses the pipeline for N cycles: at most 128 cycles, or 1.024 microseconds at 125 MHz, with the default configuration.
4. All clocked state in scan, verification, MM, and tracker holds. Input FIFO reads, pointer FIFO reads/writes, result FIFO writes, and both ports of the MM BRAMs stop.
5. STT port A performs updates while port B stops reading. `reme` saves the two pre-pause lookup responses and retains them through the first resumed clock edge, protecting in-flight results from write activity.
6. After the final write, the controller restores `pipeline_ce` and pulses `stt_update_done` for one cycle.

Ethernet RX continues running, so ordinary payload words can still enter the existing 16384-word input FIFO. An active TX frame continues transmitting; a new TX request is deferred until the pipeline resumes. There is no PHY backpressure. If the input FIFO fills, further words are not enqueued and the sticky `data_in_overflow` flag is set until reset. Input traffic must therefore remain within the existing buffering and processing limits.

## Errors and Update Semantics

An invalid magic, version, opcode, count, length, address, state, checksum, or truncated payload prevents commitment. These failures neither modify the STT nor pause the pipeline. IPv4-fragmented update packets are rejected by the receive parser.

An update packet that starts during `COMMIT` is discarded in full and causes an `stt_update_error` pulse. Send updates serially and allow enough time for the preceding commit. Larger tables require multiple packets; each packet takes effect separately, so a multi-packet update is not atomic.

The internal `main` signals `stt_update_busy`, `stt_update_we`, `stt_update_addr`, `stt_update_data`, `stt_update_done`, `stt_update_error`, and `data_in_overflow` are available for simulation observation or integration with an ILA. The receiver's early header rejections do not necessarily produce a controller error pulse.

Updates preserve existing matching state, MM caches, and completed in-flight lookups. Already processed data is not recomputed. The operation means "pause the current computation, write the table, then continue"; it does not guarantee that an entire input stream uses one rule version. Update at a stream boundary if stream-wide version consistency is required.

Reset interrupts a commit without rolling back entries already written. The payload checksum provides simple error detection; this feature does not add Ethernet FCS, IPv4/UDP checksum validation, or authentication to the existing receiver.

## Vivado Integration

The STT XCI checked into the repository is configured as `Dual_Port_ROM` and cannot accept the new write ports directly. Run the configuration script in an open Vivado 2024.2 project to regenerate the IP interface and output products:

```tcl
# Run from the repository root; the project must use the updated RTL files.
source scripts/configure_stt_update.tcl
```

The script adds `stt_inband_update.v`, selects `True_Dual_Port_RAM`, sets both ports to `NO_CHANGE`, and preserves ENA/ENB, one-cycle read latency, and the existing initialization contents. The root `project_1.tcl` also invokes this script after importing the STT IP.

If the Vivado project uses imported copies of the sources, synchronize main, udp_rx, reme, scan, MM, verification, and tracker before synthesis. Do not add `tests/ip_models.v` to the synthesis fileset.

The original STT initialization configuration references `../../new/transition.coe`, which is absent from the current repository. The original restore script also references some older COE and testbench files that are not included. These are existing restoration dependencies; this change does not substitute a different rule set. Preserve the initialization data in an existing working project, or restore the matching files before regenerating the IP. Changing RTL parameters alone does not change the generated Xilinx IP widths or depths.

## Verification

Run from the repository root:

```bash
python3 tests/run_tests.py
```

The regression requires Python 3 and Icarus Verilog (`iverilog` and `vvp`). Logs, compiled simulations, and generated register-freeze assertions are written to `work/stt_tests/`.

Coverage includes:

- Host payload byte order, checksum calculation, and parameter bounds.
- Ordinary/update packet routing through the real `udp_rx` RTL using GMII byte streams.
- Valid writes and dual-port STT readback, including the maximum address, accepting-state flag, and duplicate addresses.
- Invalid protocol fields, out-of-range values, truncation, fragmentation, unaligned lengths, oversized packets, busy-time rejection, and reset recovery.
- Register freezing in scan, MM, verification, and tracker, plus disabled MM/FIFO accesses during commitment.
- Literal-only and pointer-containing streams with updates inserted at multiple processing positions. Updates rewrite the existing table values so output can be compared directly against an unpaused baseline.
- A maximum 128-cycle pause during an active 1024-token stream, with all results compared against the baseline.

The integration also corrects pre-existing duplicate declarations, an MM `+ :` part-select typo, and nonstandard zero-fill replication syntax so the full RTL compiles in the portable simulator. Those syntax corrections do not change the algorithm.

Simulation uses behavioral models of the configured one-cycle BRAMs and standard FIFOs. It does not replace Xilinx IP simulation, synthesis, implementation timing analysis, or board testing. Vivado is not installed in the development environment used for this change, so those hardware checks have not been performed.
