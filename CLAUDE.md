# Da Vinci Jr 1.0 custom firmware ("Davinci+")

Original bare-metal C firmware replacing XYZprinting's: custom LCD menu, SD printing, USB G-code, no filament-chip DRM.

## Hardware

- Printer: XYZprinting da Vinci Jr. 1.0 (`dv1J00A000`); Jr Pro (`dv1JP0A000`) nozzle also selectable
- Board: "Junior Engine J3 2015/01/07"
- Main MCU: ATSAM4E8E (Cortex-M4, 512 KB flash at `0x00400000`, 128 KB RAM at `0x20000000`), run at 120 MHz
- Nozzle MCU: NXP LPC1115 (stock firmware kept). It controls the heater, hotend fan and NTC
- Display: 16x4 HD44780-type character LCD, 8-bit bus
- Build volume used: 190 x 190 x 190 mm (soft limit; this unit's real travel is unmeasured)
- Bed: unheated

### Pins (SAM4E8E)

| Function | Pins |
|---|---|
| X step / dir / enable / endstop | PC23 / PD4 / PD3 / PD8 |
| Y step / dir / enable / endstop | PC22 / PE2 / PD5 / PC19 |
| Z step / dir / enable / endstop | PC20 / PD7 / PD6 / PD9 |
| Extruder step / dir / enable | PC28 / PD17 / PD16 (unverified) |
| Buttons Up / Right / Down / Left / Home / OK | PE5 / PE4 / PA21 / PB3 / PD30 / PA17 |
| LCD D0-D7 / RS / RW / E / backlight | PC0-PC7 / PC18 / PC8 / PA22 / PC10 |
| Inside LED / buzzer | PD23 / PA2 |
| SD (HSMCI) / card detect | PA26-PA31 / PA25 (high = card) |
| LPC link (UART1, 115200 8N1) RX / TX | PA5 / PA6 |
| LPC reset / ISP boot | PC15 / PC13 |

All three endstops are confirmed working. Enables are high = on. Reset pull-ups leave motors enabled until firmware drives them low.

Other pins from community schematics, not used here: PA3/PA4 hotend EEPROM I2C, PD10 "distance" (J15), PD27 bottom lamp, PD29 top home.

### Hardware hazards

- The LPC heats by itself after a power cycle until the SAM tells it to stop. This includes SAM-BA mode, an erased SAM and a flash in progress. Unplug the extruder ribbon when flashing or probing.
- Never send heater value 0.

### Recovery

- Shorting TP88-TP89 erases the whole chip into SAM-BA. Have a recovery image first.
- Flash with BOSSA and set "Boot to Flash" before power-cycling.
- Stock image: `dv1J00A000_2.2.0_Atmel_dump.bin`.

## Current firmware

Build: `make davinci.bin` (arm-none-eabi-gcc). The image limit is 508 KB; the last flash page holds settings.

### Menu

- **Print from SD:** file list, then Print or Delete
- **Settings:** Light (1/5/15/30 min/never), USB (G-code / mirror SD), ZOffset, Adv Z-offset (four corners), Firmware (version, Update from SD, Revert from SD, Reboot SAM-BA), Format SD, Motor dir, Factory reset, Nozzle (Jr/Pro, needs reboot)
- **Control:** Home axis, Jog (X/Y/Z/extruder), Heat, Load filament, Unload filament
- **About:** credits

The top row shows temperature, USB and SD status. HOME goes back, or opens Resume/Cancel during a job (homing also has Skip).

### Motion

- Steps/mm: X 80, Y 80, Z 5120, E 96 (E is a guess)
- + directions: X right, Y bed toward front, Z head up
- Homing: X, Y, then Z, toward the switches (position 0). Homing Z also homes X and Y
- Before homing, moves stay within 10 mm (Z 5 mm) of the start point
- Ceilings: XY 150 mm/s and 1000 mm/s², Z 2 mm/s, E 30 mm/s. Default accel 500, XY jerk 10
- 24-move look-ahead queue (SD prints and arcs), linear advance (off by default), bilinear Z compensation

### Temperature

- Limits: target 235 C, cutoff 250 C, minimum extrude 170 C
- Full power, then feed-forward + PID. Latched faults for not heating, lost temperature and runaway
- Stock thermistor tables. The Jr table read about 20 C higher than a thermometer at around 45-55 C (unresolved)
- A heater set from the menu turns off after 10 min idle

### LPC protocol

- Command: `33 CC len ~len payload sum ~sum`
- Jr heater: channel `0x10`, 8-bit value, 100 = off
- Pro heater: channel `0x10`, 16-bit big-endian, 1000 = off, duty capped at 83%
- Fans: channels `0x20`/`0x21` (Pro also `0x23`)
- Status request: `11 EE 00 FF 00 FF`
- Reply: header `11 EE 0C F3`, 18 bytes (Jr) or 28 bytes (Pro); raw temperature is bytes 4-5, little-endian

### G-code

- Motion: G0-G4, G10, G11, G20, G21, G28, G90-G92
- Temperature and fan: M104, M105, M109, M106/M107 (on/off only), M155; M140/M190 ignored
- Extruder and tuning: M82, M83, M92 (E only), M201, M203-M205, M207, M220, M221, M900
- Settings: M500-M503 (M500/M501 cover linear advance K, not E steps or retraction)
- Control and status: M0/M1/M25/M600 (pause), M17, M18/M84, M73, M110, M112, M114, M115, M117, M119, M300, M999
- Not implemented: SD commands over USB, resume over USB (M24), bed levelling

### SD and USB

- FAT16/FAT32, root directory only, `.gcode/.gco/.gc/.g`; FAT32 formatting on the printer
- USB serial for G-code, or mass-storage mode showing the SD card (with Eject)
- Update from SD flashes `davinci.bin`; Revert from SD flashes `stock.bin`
