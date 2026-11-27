# OV7670 camera on an STM32F446RE

Live video from a cheap OV7670 camera module (no FIFO) to the browser, through the
Nucleo board's USB cable. Plain register-level C, no CubeMX and no HAL.

<p align="center">
  <img src="docs/live_view.png" height="480" alt="Live view from the OV7670: a clothespin on a green notebook in front of a mate gourd">
  <img src="docs/setup.jpg" height="480" alt="Phone photo of the same scene, with the Nucleo board, breadboard and wires">
</p>
<p align="center"><em>Left: what the OV7670 sees. Right: the setup, taken with a phone.</em></p>

```
OV7670  --DCMI + DMA-->  STM32F446RE  --USB serial, 2 Mbaud-->  Python  -->  browser
```

160×120 RGB565, about 2 frames per second in the web view.

## Quick start

You need `arm-none-eabi-gcc`, `make`, `st-flash`, and Python 3 with `pyserial`,
`numpy` and `Pillow`.

```bash
make flash            # build and write to the board
python3 host/web.py   # then open http://127.0.0.1:8000
```

If the compiler is not on your `PATH`, the Makefile looks for the one bundled with the
STM32 VS Code extension (snap install). You can also pass `TOOLDIR=/path/to/bin`.

## Wiring

| Camera | STM32 | Camera | STM32 |
|--------|-------|--------|-------|
| 3V3    | 3V3   | D0     | PA9   |
| GND    | GND   | D1     | PC7   |
| SIOC   | PB10  | D2     | PC8   |
| SIOD   | PC12  | D3     | PC9   |
| VSYNC  | PB7   | D4     | PC11  |
| HREF   | PA4   | D5     | PB6   |
| PCLK   | PA6   | D6     | PB8   |
| XCLK   | PA8   | D7     | PB9   |
| RESET  | 3V3   | PWDN   | GND   |

Add a 4.7 kΩ pull-up to 3V3 on both SIOC and SIOD. Use 3.3 V only, and keep the wires
as short as you can.

## Debugging tools

Stop `web.py` first, because only one program can use the serial port.

| `python3 host/cam.py …` | What it tells you |
|-------------------------|-------------------|
| `id`            | Does the camera answer on I2C? (expected ID `7673`) |
| `pulls`         | Which pins are floating, held or driven |
| `probe`         | Signal activity, frame rate, lines per frame |
| `stats`         | Bytes per line for every sync polarity |
| `link`          | Is the serial link dropping data? |
| `power`         | Is a wire connected to PA0 powered? |
| `shot out.png`  | Save one frame |
| `reg 0x09 0`    | Read or write a camera register |

`host/sweep.py` and `host/sweep_live.py` compare clock and drive settings.

## Lessons learned

- **Rainbow stripes mean lost bytes.** With long jumper wires, frames arrived a few bytes
  short, which broke the RGB565 byte pairs. Setting the camera's output drive to its
  weakest level (`COM2`, register `0x09 = 0x00`) fixed it.
- **Sample on the falling edge of PCLK.** On this wiring, the rising edge saw false VSYNC pulses.
- **Silent camera? Check the contacts.** Every dropout here came with floating or dead pins.
- **Blurry picture?** Turn the lens.

## Layout

```
src/      firmware and camera register table
host/     serial protocol, web viewer, test scripts
vendor/   CMSIS headers, startup code and linker script from STMicroelectronics and Arm
```
