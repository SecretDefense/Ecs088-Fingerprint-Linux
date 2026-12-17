# Microarray ECS088 (chip id 0x58): protocol notes

Recovered by disassembling `MicroarrayFingerprintSPIDevice.dll` 18.53.16.862
(Windows driver), and checked on an Unowhy Y13 (Jasper Lake, LPSS GSPI1, PCI 00:1e.3).

## Bus

- ACPI `\_SB.PC00.SPI1.FPNT`, HID `MAFP8800`: 4 MHz, mode 0, CS0.
- **The chip select is inverted on this board.** The ACPI tables declare it
  active-low, but the sensor only answers with `SPI_CS_HIGH` (spidev mode 0x04).
  With the declared polarity, every read returns 0x00. The driver tries both.
- The GPIOs declared in ACPI (GpioIo line 176, GpioInt line 160) are not
  needed: the Windows driver does not touch them either.
- A frame is one 13312-byte full-duplex transfer, so spidev needs
  `bufsiz >= 16384`.

## Commands (full duplex)

| Operation | TX | Notes |
|---|---|---|
| Register | `reg val FF FF` | answer in rx[2] |
| Reset | `8C 00` | then poll reg 00 (20 × 1 ms) until 0x41 or 0x45 |
| Chip id | reg 04 | 0x58 = ECS088, 0x24 = FP36 |
| Column table | `78` + 88 bytes + `FF` | per-column offset (calibration) |
| Line read | `70` + 139 × 00 | 88 px of one line from offset 8 |
| Image read | `74` + 13311 × 00 | see below |

Capture sequence: reset; `10=F0`; `14=ref_ctrl`; table; `20=10`; `28=3F`;
`18=ref_ctrl_tp`; `30=00`; `38=01`; `34=59`; `50=00`; image read.

Image layout: 89 lines of 141 bytes starting at offset 149. Each line holds
44 groups of 3 bytes (a, b, c), giving 2 pixels of 12 bits each:
`a<<4 | c>>4` and `b<<4 | c&0xF`. Line 0 is not image data; lines 1..88 form
the 88×88 image.

## Calibration (`MafpSensor88::forceCalibrate`)

1. **Column table**: binary search per column (hi=FF, lo=00, start 7F).
   Setup: reset, `10=F0`, `20=14`, `28=3F`. Loop: write the table, `50=2C`,
   read the line twice; column i uses line[87-i]: if it reads 0, lo=cur,
   otherwise hi=cur. Stop when every hi-lo ≤ 1. The result is hi[].
2. **reg 0x14 (`ref_ctrl`)**: binary search on saturation (any pixel > 0x3FF,
   or more than 88 pixels < 100).
3. **reg 0x18 (`ref_ctrl_tp`)**: binary search until the mean of a line read
   (`50=00`) equals the mean of a background image (`50=01`).

The Windows driver stores its calibration in the registry value
`properties_88` (0x7ad4 bytes, magic 0x58). Its hidden debug log is enabled by
creating the folder `C:\mafp_log`.

## Finger detection

Mean absolute difference to the background: about 5 with no finger, 330–400
with a finger. Thresholds in the driver: ON 120, OFF 60, stability 40.

## Matching (driver v4)

Keypoint matching (SIFT-like, from the FP36 driver) failed on this sensor:
an 88×88 window holds too few distinctive points, and two touches of the
same finger often overlap only partially. The driver therefore works on the
ridge image itself:

1. Preprocessing: background subtraction, high-pass (σ = 6), removal of
   per-column fixed-pattern noise (column median), slight smoothing, local
   contrast normalisation. The result is stored as int8, 7744 bytes per sample.
2. Alignment: 2× downsampling, band-limited phase-only correlation (0.1–0.4
   cycles/px), rotations from -45° to +45° every 3°, top 3 peaks per angle.
3. Scoring: normalised cross-correlation of band-passed ridges (DoG 1/3) over
   the overlap (≥ 1200 px), coarse then ±2 px fine search, then angle
   refinement ±2°.
4. Decision: best score over the samples (15 enrolled + up to 10 learnt)
   ≥ threshold (0.80 by default).
