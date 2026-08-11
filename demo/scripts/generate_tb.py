#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Generate Verilog simulation stimulus for the STRICE file-436 demo.

Default directory layout:

demo_436/
├── input/
│   └── 436-www.telegram.org.txt.bin
├── scripts/
│   └── generate_tb.py
└── generated/
    └── generated_436_stimulus.vh

The script:
1. reads the preprocessed 32-bit token stream;
2. splits it into UDP payloads;
3. constructs Ethernet/IP/UDP frames;
4. converts each frame to the nibble ordering required by the existing testbench;
5. writes the generated Verilog stimulus directly to a .vh file.

The frame-generation logic is kept consistent with the original project script.
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path


# ==================== Default demo parameters ====================

SCRIPT_DIR = Path(__file__).resolve().parent
DEMO_DIR = SCRIPT_DIR.parent

DEFAULT_INPUT = DEMO_DIR / "input" / "436-www.telegram.org.txt.bin"
DEFAULT_OUTPUT = DEMO_DIR / "generated" / "generated_436_stimulus.vh"

MAX_PAYLOAD = 1400
INTER_PACKET_GAP = 96

ETH_DST_MAC = bytes.fromhex("ff ff ff ff ff ff")
ETH_SRC_MAC = bytes.fromhex("12 34 56 78 9a bc")

IP_SRC = bytes.fromhex("c0 a8 00 91")
IP_DST = bytes.fromhex("c0 a8 00 ea")

UDP_SRC_PORT = 1234
UDP_DST_PORT = 1234

PREAMBLE = bytes([0x55] * 7 + [0x5D])

# ================================================================


def calc_checksum(data: bytes) -> int:
    """Calculate the 16-bit one's-complement checksum."""
    s = 0
    for i in range(0, len(data), 2):
        w = (data[i] << 8) + (data[i + 1] if i + 1 < len(data) else 0)
        s += w
        s = (s & 0xFFFF) + (s >> 16)
    return (~s) & 0xFFFF


def build_udp_frame(payload: bytes, ip_id: int, is_last: bool) -> bytes:
    """
    Build one Ethernet + IPv4 + UDP frame including the preamble.

    The frame body is nibble-swapped to preserve the behavior of the
    original STRICE simulation-generation script.

    Parameters
    ----------
    payload:
        UDP payload bytes.
    ip_id:
        IPv4 identification value.
    is_last:
        True for the last generated packet. The existing project behavior
        sets MF=1 for all preceding packets and MF=0 for the final packet.
    """

    # UDP header
    udp_len = 8 + len(payload)
    udp_header = struct.pack(
        ">HHHH",
        UDP_SRC_PORT,
        UDP_DST_PORT,
        udp_len,
        0,
    )

    # IPv4 header
    ip_ver_ihl = 0x45
    ip_tos = 0
    ip_ttl = 64
    ip_proto = 17
    ip_total_len = 20 + udp_len

    # Keep the original project behavior:
    # DF=0, MF=1 except for the last packet.
    mf = 0 if is_last else 1
    df = 0
    flags = (df << 1) | mf
    offset = 0
    ip_flags_off = (flags << 13) | offset

    ip_header = bytearray()
    ip_header.append(ip_ver_ihl)
    ip_header.append(ip_tos)
    ip_header.extend(struct.pack(">H", ip_total_len))
    ip_header.extend(struct.pack(">H", ip_id))
    ip_header.extend(struct.pack(">H", ip_flags_off))
    ip_header.append(ip_ttl)
    ip_header.append(ip_proto)
    ip_header.extend(struct.pack(">H", 0))
    ip_header.extend(IP_SRC)
    ip_header.extend(IP_DST)

    ip_checksum = calc_checksum(ip_header)
    ip_header[10:12] = struct.pack(">H", ip_checksum)

    pseudo_header = (
        IP_SRC
        + IP_DST
        + b"\x00"
        + struct.pack("B", ip_proto)
        + struct.pack(">H", udp_len)
    )

    udp_checksum_data = pseudo_header + udp_header + payload
    if len(udp_checksum_data) % 2 == 1:
        udp_checksum_data += b"\x00"

    udp_checksum = calc_checksum(udp_checksum_data)

    udp_header = struct.pack(
        ">HHHH",
        UDP_SRC_PORT,
        UDP_DST_PORT,
        udp_len,
        udp_checksum,
    )

    frame_without_preamble = (
        ETH_DST_MAC
        + ETH_SRC_MAC
        + b"\x08\x00"
        + ip_header
        + udp_header
        + payload
    )

    # Swap the high and low nibble of each byte.
    swapped_frame = bytes(
        ((b & 0x0F) << 4) | (b >> 4)
        for b in frame_without_preamble
    )

    return PREAMBLE + swapped_frame


def generate_verilog_code(frames: list[bytes]) -> str:
    """Generate the Verilog stimulus block used by tb_main."""
    n = len(frames)

    if n == 0:
        return "// No input data.\n"

    # Number of nibbles in each packet.
    # Preserve the original special handling of packet 2.
    pack_nibbles = [len(frame) * 2 for frame in frames]
    if n >= 2:
        pack_nibbles[1] += 1

    starts = [0] * n
    ends = [0] * n

    ends[0] = pack_nibbles[0]

    for i in range(1, n):
        starts[i] = ends[i - 1] + INTER_PACKET_GAP
        ends[i] = starts[i] + pack_nibbles[i]

    # Preserve the original project behavior.
    total_end = ends[-1] + 1

    # ------------------------------------------------------------
    # data_mem declarations
    # ------------------------------------------------------------

    decl_lines = []

    for i in range(1, n + 1):
        frame = frames[i - 1]

        if i == 2:
            width = len(frame) * 8 + 4
        else:
            width = len(frame) * 8

        decl_lines.append(
            f"reg  [{width - 1}:0]  data_mem{i};"
        )

    for i in range(1, n + 1):
        decl_lines.append(
            f"reg             data_mem{i}_en;"
        )

    decl_code = "\n".join(decl_lines)

    # ------------------------------------------------------------
    # Initialization
    # ------------------------------------------------------------

    init_lines = []

    for i, frame in enumerate(frames, start=1):

        if i == 2:
            width = len(frame) * 8 + 4
            hex_str = "5" + frame.hex()
        else:
            width = len(frame) * 8
            hex_str = frame.hex()

        init_lines.append(
            f"        data_mem{i}    <=  {width}'h{hex_str};"
        )

    init_code = "\n".join(init_lines)

    # ------------------------------------------------------------
    # Nibble shifting
    # ------------------------------------------------------------

    shift_lines = []

    for i, frame in enumerate(frames, start=1):

        width = (
            len(frame) * 8 + 4
            if i == 2
            else len(frame) * 8
        )

        if i == 1:
            shift_lines.append(
                f"        if(eth_rxdv == 1'b1 && data_mem{i}_en) begin"
            )
            shift_lines.append(
                f"            eth_rx_data <= data_mem{i}[{width - 1}:{width - 4}];"
            )
            shift_lines.append(
                f"            data_mem{i}    <=  data_mem{i} << 4;"
            )
            shift_lines.append(
                "        end"
            )
        else:
            shift_lines.append(
                f"        else if(eth_rxdv == 1'b1 && data_mem{i}_en) begin"
            )
            shift_lines.append(
                f"            data_mem{i}    <=  data_mem{i} << 4;"
            )
            shift_lines.append(
                f"            eth_rx_data <= data_mem{i}[{width - 1}:{width - 4}];"
            )
            shift_lines.append(
                "        end"
            )

    shift_code = "\n".join(shift_lines)

    # ------------------------------------------------------------
    # data_mem enable control
    # ------------------------------------------------------------

    en_lines = []

    en_lines.append("    if(sys_rst_n == 1'b0) begin")
    en_lines.append("        data_mem1_en  <= 1'd1;")

    for i in range(2, n + 1):
        en_lines.append(
            f"        data_mem{i}_en  <= 1'd0;"
        )

    en_lines.append("    end else begin")
    en_lines.append(
        f"        if(cnt_data == {ends[0]}) begin"
    )
    en_lines.append(
        "            data_mem1_en <= 1'd0;"
    )
    en_lines.append(
        "            eth_rx_data <= 4'd0;"
    )
    en_lines.append(
        "        end"
    )

    for i in range(2, n + 1):
        start = starts[i - 1]
        end = ends[i - 1]

        en_lines.append(
            f"        else if(cnt_data == {start}) begin"
        )
        en_lines.append(
            f"            data_mem{i}_en <= 1'd1;"
        )
        en_lines.append(
            "        end"
        )

        en_lines.append(
            f"        else if(cnt_data == {end}) begin"
        )
        en_lines.append(
            f"            data_mem{i}_en <= 1'd0;"
        )
        en_lines.append(
            "            eth_rx_data <= 4'd0;"
        )
        en_lines.append(
            "        end"
        )

    en_lines.append("        else begin")

    for i in range(1, n + 1):
        en_lines.append(
            f"            data_mem{i}_en <= data_mem{i}_en;"
        )

    en_lines.append("        end")
    en_lines.append("    end")

    en_code = "\n".join(en_lines)

    # ------------------------------------------------------------
    # eth_rxdv control
    # ------------------------------------------------------------

    rxdv_code = f"""always@(posedge eth_rxc_x2 or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        eth_rxdv <= 1'b0;
    else if(cnt_data == {total_end}) begin
        eth_rxdv <= 1'b0;
        cnt_continue <= 1'b0;
    end
    else if(start_flag == 1'b1)
        eth_rxdv <= 1'b1;
    else
        eth_rxdv <= eth_rxdv;"""

    # ------------------------------------------------------------
    # cnt_data control
    # ------------------------------------------------------------

    cnt_code = """always@(posedge eth_rxc_x2 or negedge sys_rst_n)
    if(sys_rst_n == 1'b0) begin
        cnt_continue <= 1'b0;
        cnt_data <= 32'd0;
    end
    else if(eth_rxdv == 1'b1) begin
        cnt_data <= cnt_data + 1'b1;
        cnt_continue <= 1'b1;
    end
    else if(cnt_continue)
        cnt_data <= cnt_data + 1'b1;
    else
        cnt_data <= cnt_data;"""

    # ------------------------------------------------------------
    # Final generated include file
    # ------------------------------------------------------------

    final_code = f"""// ============================================================================
// AUTO-GENERATED STRICE SIMULATION STIMULUS
//
// Generated by:
//     demo_436/scripts/generate_tb.py
//
// Input:
//     preprocessed 32-bit token stream
//
// NOTE:
//     MF=1 for all packets except the final packet, preserving the behavior
//     of the original project script.
// ============================================================================

// data_mem declarations and enable signals
{decl_code}

// Block 1: reset initialization and nibble output
always@(posedge eth_rxc_x2 or negedge sys_rst_n)
    if(sys_rst_n == 1'b0) begin
{init_code}
    end else begin
{shift_code}
    end

// Block 2: data_mem enable control
always@(posedge eth_rxc_x2 or negedge sys_rst_n)
{en_code}

// Block 3: eth_rxdv control
{rxdv_code}

// Block 4: cnt_data control
{cnt_code}

// ============================================================================
// END OF AUTO-GENERATED STIMULUS
// ============================================================================
"""

    return final_code


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Generate Verilog/RGMII simulation stimulus from a "
            "preprocessed STRICE token file."
        )
    )

    parser.add_argument(
        "--input",
        type=Path,
        default=DEFAULT_INPUT,
        help=(
            "Input token file. Default: "
            "demo_436/input/436-www.telegram.org.txt.bin"
        ),
    )

    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT,
        help=(
            "Generated Verilog include file. Default: "
            "demo_436/generated/generated_436_stimulus.vh"
        ),
    )

    return parser.parse_args()


def main() -> int:
    args = parse_args()

    input_file = args.input.expanduser().resolve()
    output_file = args.output.expanduser().resolve()

    if not input_file.exists():
        print(
            f"[ERROR] Input file does not exist:\n{input_file}",
            file=sys.stderr,
        )
        return 1

    if not input_file.is_file():
        print(
            f"[ERROR] Input path is not a regular file:\n{input_file}",
            file=sys.stderr,
        )
        return 1

    data = input_file.read_bytes()

    if not data:
        print(
            f"[ERROR] Input file is empty:\n{input_file}",
            file=sys.stderr,
        )
        return 1

    payloads = [
        data[i:i + MAX_PAYLOAD]
        for i in range(0, len(data), MAX_PAYLOAD)
    ]

    frames = []

    for idx, payload in enumerate(payloads):
        is_last = idx == len(payloads) - 1

        frame = build_udp_frame(
            payload=payload,
            ip_id=idx,
            is_last=is_last,
        )

        frames.append(frame)

    verilog_code = generate_verilog_code(frames)

    output_file.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    output_file.write_text(
        verilog_code,
        encoding="utf-8",
        newline="\n",
    )

    print("=" * 68)
    print("STRICE simulation stimulus generated successfully")
    print("=" * 68)
    print(f"Input file          : {input_file}")
    print(f"Input size          : {len(data)} bytes")
    print(f"MAX_PAYLOAD         : {MAX_PAYLOAD} bytes")
    print(f"Generated packets   : {len(frames)}")
    print(f"Inter-packet gap    : {INTER_PACKET_GAP} nibbles")
    print(f"Output file         : {output_file}")
    print("=" * 68)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
