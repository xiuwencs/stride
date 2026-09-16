#!/usr/bin/env python3
"""Portable RTL regression. Requires Icarus Verilog (iverilog and vvp)."""
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'project_1.srcs/sources_1/new'
BUILD = ROOT / 'work/stt_tests'
BUILD.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(ROOT / 'scripts'))
from stt_update import build_payload
import struct


def run(args, log=None):
    result = subprocess.run([str(a) for a in args], cwd=ROOT, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120)
    if log:
        log.write_text(result.stdout)
    if result.returncode:
        print(result.stdout[-10000:])
        raise SystemExit(result.returncode)
    return result.stdout


# Verify the host encoder independently of the RTL testbench construction.
payload = build_payload([(0x61, 0x401), (0x3ffff, 0x7ff)])
assert len(payload) == 28
assert sum(struct.unpack('>7I', payload)) & 0xffffffff == 0
assert payload[:8] == bytes.fromhex('5354545501010002')
for entries in [[], [(0, 0)] * 129, [(1 << 18, 0)], [(0, 1 << 11)], [(-1, 0)]]:
    try:
        build_payload(entries)
    except ValueError:
        pass
    else:
        raise AssertionError(f'encoder accepted {entries}')
print('PASS host packet encoder')

unit = BUILD / 'packet.vvp'
run(['iverilog', '-g2012', '-s', 'tb_stt_inband', '-o', unit,
     ROOT / 'tests/tb_stt_inband.v', ROOT / 'tests/ip_models.v',
     SRC / 'udp_rx_1.v', SRC / 'stt_inband_update.v', SRC / 'reme.v'])
print(run(['vvp', unit]).strip())

# Check every sequential register in the four pipeline modules, including wide
# MM caches, throughout the pause. Generate from RTL so new registers are covered.
checks = []
for module in ['scan', 'mm', 'verification', 'tracker']:
    source = (SRC / f'{module}.v').read_bytes().decode('latin1')
    source = re.sub(r'/\*.*?\*/|//[^\n]*', '', source, flags=re.S)
    assigned = set(re.findall(r'\b(\w+)\s*(?:\[[^;\n]*?\])?\s*<=', source))
    registers = set(re.findall(r'\breg\s+(?:\[[^\]]*\]\s*)?(\w+)', source))
    names = sorted(assigned & registers)
    expr = '{' + ','.join(f'dut.{module}_inst.{n}' for n in names) + '}'
    checks.append(f'''
    initial if ($bits({expr}) > 32768) $fatal(1, "snapshot too small");
    wire [32767:0] {module}_snapshot = {expr};
    reg [32767:0] {module}_saved;
    always @(posedge clk) begin
        if(rst_n && !dut.pipeline_ce) begin
            {module}_saved = {module}_snapshot;
            #1;
            if({module}_snapshot !== {module}_saved)
                $fatal(1, "{module} registers changed during pause");
        end
    end
''')
# BRAM outputs must hold as well, and neither port may access MM during pause.
for ram in ['lb0', 'lb1', 'sb0', 'sb1', 'sb_cp0', 'sb_cp1']:
    checks.append(f'''
    always @(posedge clk) if(rst_n && !dut.pipeline_ce &&
        (dut.mm_inst.{ram}.ena || dut.mm_inst.{ram}.enb))
        $fatal(1, "MM RAM {ram} accessed during pause");
''')
(BUILD / 'freeze_checks.vh').write_text(''.join(checks))
files = [SRC / f'{name}.v' for name in ['main', 'scan', 'mm', 'verification', 'tracker',
         'pointer_queue', 'reme', 'stt_inband_update', 'udp_rx_1', 'udp_tx_1', 'crc']]
print('Building full-pipeline simulation...', flush=True)
exe = BUILD / 'pipeline.vvp'
run(['iverilog', '-g2012', '-s', 'tb_pipeline_pause', f'-I{BUILD}', '-o', exe,
     ROOT / 'tests/tb_pipeline_pause.v', ROOT / 'tests/ip_models.v', *files])
for pointers in [0, 1]:
    baseline = run(['vvp', exe, '+INJECT=0', f'+POINTERS={pointers}'],
                   BUILD / f'baseline_{pointers}.log')
    reference = [line for line in baseline.splitlines() if line.startswith('RESULT ')]
    assert reference, 'baseline produced no matching results'
    for offset in [0, 1, 2, 7, 31, 65, 129, 130, 161, 162]:
        output = run(['vvp', exe, '+INJECT=1', f'+OFFSET={offset}', f'+POINTERS={pointers}'],
                     BUILD / f'pause_{pointers}_{offset}.log')
        actual = [line for line in output.splitlines() if line.startswith('RESULT ')]
        assert actual == reference, f'pipeline changed output at offset {offset}, pointers={pointers}'
        print(f'PASS pipeline freeze/resume pointers={pointers} offset={offset}, {len(actual)} results match baseline')
baseline = run(['vvp', exe, '+INJECT=0', '+TOKENS=1024'], BUILD / 'baseline_long.log')
output = run(['vvp', exe, '+INJECT=1', '+TOKENS=1024', '+ENTRIES=128'], BUILD / 'pause_long.log')
assert [x for x in output.splitlines() if x.startswith('RESULT ')] == [
    x for x in baseline.splitlines() if x.startswith('RESULT ')]
print('PASS maximum 128-cycle pause on active pipeline, 1024 results match baseline')
print('All STT update tests passed.')
