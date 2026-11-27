#!/usr/bin/env python3
"""Count lost bytes on live frames for several camera settings (stop web.py first)."""
import time

from cam import FRAME_BYTES, Camera

cam = Camera()
cam.command("I")
cam.write_reg(0x71, 0x35)
for pol in (2, 3):
    for clk in (1, 3):
        for drive in (0, 1, 3):
            for com10 in (0x00, 0x20):  # 0x20: no pixel clock during horizontal blanking
                try:
                    cam.set_polarity(pol)
                    for reg, val in ((0x11, clk), (0x09, drive), (0x15, com10)):
                        cam.write_reg(reg, val)
                    time.sleep(0.6)
                    sizes = [cam.frame()[1] for _ in range(10)]
                except (IOError, TimeoutError) as error:
                    print("error:", error)
                    continue
                exact = sizes.count(FRAME_BYTES)
                lost = sum(abs(FRAME_BYTES - n) for n in sizes) / len(sizes)
                print(f"pol={pol} clkrc={clk} drive={drive} com10={com10:#04x}: "
                      f"exact {exact}/10, bytes off per frame {lost:.0f}", flush=True)
cam.command("I")
cam.set_polarity(2)
