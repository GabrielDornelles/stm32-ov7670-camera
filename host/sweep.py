#!/usr/bin/env python3
"""Compare clock, slew and drive settings on color bars (stop web.py first)."""
import time
from cam import *
c = Camera()
c.command('I'); c.write_reg(0x71, 0xB5)
base = c.read_reg(0x09); print('COM2 default', hex(base))
def run(clk, xs, drive, pol, n=10):
    fr = []
    try:
        c.write_reg(0x11, clk); c.write_reg(0x09, drive); c.set_xclk_speed(xs); c.set_polarity(pol); time.sleep(0.5)
        for _ in range(n):
            st, total, d = c.frame(); fr.append(d if total == FRAME_BYTES else None)
    except (IOError, TimeoutError) as e:
        print('  error:', e)
    good = [np.frombuffer(d, '>u2') for d in fr if d]
    if len(good) < 2: err = None
    else:
        st = np.stack(good); med = np.median(st, 0).astype(int)
        # count pixels whose green channel is far from the median
        g = lambda a: (a.astype(int) >> 5) & 63
        err = float(np.mean(np.abs(g(st) - g(med)) > 4) * 100)
    print(f'clkrc={clk} xclk={xs} drive={drive} pol={pol}: full {len(good)}/{n}, bad pixels % {err}', flush=True)
for pol in (2, 3):
    for clk in (1, 3, 7):
        for xs in (3, 1):
            for drive in (0, 1, 3):
                run(clk, xs, drive, pol)
