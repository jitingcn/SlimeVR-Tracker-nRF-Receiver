#!/usr/bin/env python3
"""Exercise packet rollover and clock sampling under the monitor's IRQ lock."""
from pathlib import Path as _RelayPath
import sys as _relay_sys
_relay_sys.path.insert(0, str(_RelayPath(__file__).resolve().parents[1] / 'harness'))
from relay_config import select_relay

import argparse, os, pathlib, shlex, subprocess, sys, tempfile
here=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'harness'))
from c_extract import extract_block
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source',type=pathlib.Path,default=here.parents[2]/'src/connection/esb.c')
source=select_relay(parser.parse_args().source.read_text())
def function(name):
 return extract_block(source,rf'^static void {name}\([^;{{]*\)\s*\{{')
implementation='\n'.join(function(name) for name in (
 'packet_stats_refresh', 'packet_stats_count', 'packet_stats_monitor',
))
fixture=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define TPS_CALCULATION_INTERVAL_MS 1000
struct packet_stats { uint64_t last_tps_time,last_packet_time; uint32_t current_tps,packets_in_last_second; };
static uint64_t clock_ms;
static unsigned locked,clock_reads_locked;
static unsigned irq_lock(void) { unsigned old=locked;locked=1;return old; }
static void irq_unlock(unsigned key) { locked=key; }
static uint64_t k_uptime_get(void) { clock_reads_locked+=locked;return clock_ms; }
'''
tests=r'''
int main(void) {
 struct packet_stats s={.last_tps_time=1,.packets_in_last_second=120};
 clock_ms=1001;
 packet_stats_count(&s); /* RX rolls the window just before the monitor takes the lock. */
 assert(s.current_tps==120 && s.packets_in_last_second==1 && s.last_tps_time==1001);
 packet_stats_monitor(&s);
 assert(s.current_tps==120 && s.packets_in_last_second==1 && s.last_tps_time==1001);
 assert(clock_reads_locked==2 && !locked);
 clock_ms=2001;packet_stats_monitor(&s);assert(s.current_tps==1 && !s.packets_in_last_second);
 clock_ms=3001;packet_stats_monitor(&s);assert(!s.current_tps);
 s=(struct packet_stats){0};clock_ms=42;packet_stats_monitor(&s);assert(!s.last_tps_time);
 for(unsigned i=0;i<127;i++)packet_stats_count(&s);
 assert(s.packets_in_last_second==127 && s.last_tps_time==42 && s.last_packet_time==42);
 clock_ms=1042;packet_stats_monitor(&s);assert(s.current_tps==127 && !locked);
 s=(struct packet_stats){.last_tps_time=UINT64_C(0xffffffff)-500,.packets_in_last_second=120};
 clock_ms=s.last_tps_time+999;packet_stats_monitor(&s);assert(s.packets_in_last_second==120);
 clock_ms++;packet_stats_monitor(&s);assert(s.current_tps==120 && !s.packets_in_last_second);
 puts("TPS windows: locked clock sampling, atomic rollover, idle decay and 64-bit uptime passed");
}
'''
with tempfile.TemporaryDirectory() as temp:
 c=pathlib.Path(temp)/'test.c';exe=pathlib.Path(temp)/'test'
 c.write_text(fixture+'\n'+implementation+'\n'+tests)
 subprocess.run(shlex.split(os.environ.get('CC','cc'))+['-std=c11','-Wall','-Wextra','-Werror','-O1','-g','-fsanitize=address,undefined',str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
