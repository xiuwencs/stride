#!/usr/bin/env python3
"""Build/send one STTU datagram (default RTL: 18-bit address, 11-bit state)."""
import argparse
from pathlib import Path
import socket
import struct


def build_payload(entries, addr_width=18, state_width=11):
    entries = list(entries)
    if not 1 <= len(entries) <= 128:
        raise ValueError('one packet requires 1..128 entries')
    words = [0x53545455, 0x01010000 | len(entries)]
    for address, state in entries:
        if not 0 <= address < (1 << addr_width):
            raise ValueError(f'address out of range: {address}')
        if not 0 <= state < (1 << state_width):
            raise ValueError(f'state out of range: {state}')
        words.extend((address, state))
    words.append((-sum(words)) & 0xffffffff)
    return struct.pack(f'>{len(words)}I', *words)


def entry(text):
    try:
        address, state = text.split(':')
        return int(address, 0), int(state, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError('expected ADDRESS:STATE, decimal or 0x hex') from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('entries', nargs='+', type=entry, help='ADDRESS:STATE')
    parser.add_argument('--host', help='send over UDP to this board IP')
    parser.add_argument('--port', type=int, default=0x5354)
    parser.add_argument('--output', type=Path, help='save raw UDP payload')
    args = parser.parse_args()
    try:
        payload = build_payload(args.entries)
    except ValueError as exc:
        parser.error(str(exc))
    if args.output:
        args.output.write_bytes(payload)
    if args.host:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.sendto(payload, (args.host, args.port))
        print(f'Sent {len(args.entries)} entries ({len(payload)} bytes); no hardware ACK is implemented.')
    if not args.host and not args.output:
        print(payload.hex())


if __name__ == '__main__':
    main()
