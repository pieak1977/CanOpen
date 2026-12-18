# Maxon EPOS4 over CANopen with Teensy MicroMod

Drive two **maxon EC motors** with two **EPOS4 50/5** controllers from a **Teensy MicroMod** (i.MX RT1062) using **CANopen** (CiA 301 / CiA 402) in **Profile Velocity Mode (PVM)**.
All commands are sent as **SDO** frames, so every step can be followed frame by frame. An optional **WitMotion JY901 IMU** is read over I2C. The setup is a two-wheel differential-drive robot (Node 1 = left wheel, Node 2 = right wheel).

All CAN frames in this guide were captured on real hardware.

![System overview](docs/images/01-system-overview.jpg)

## What you need

| Item | Details |
| --- | --- |
| MCU | SparkFun Teensy MicroMod (i.MX RT1062, 600 MHz) on a carrier board |
| CAN transceiver | Any **3.3 V** transceiver (e.g. SN65HVD230, TJA1051T/3) |
| Motor controller | 2 × maxon EPOS4 50/5 (Compact CAN) |
| Motor | 2 × maxon EC motor with Hall sensors + 1024 ppr encoder |
| IMU (optional) | WitMotion JY901, I2C address 0x50 |
| Termination | 120 Ω at the Teensy end of the bus |
| Software | VS Code + PlatformIO (`board = teensymm`), maxon EPOS Studio |

> The i.MX RT1062 has three built-in CAN controllers, so only a transceiver is needed (no MCP2515 / SPI).

## Quick start

> **Safety:** lift the wheels off the ground for the first test and start at low speed. Set **Max profile velocity (0x607F)** and current limits in EPOS Studio first.

### 1. Wire the CAN bus

![Wiring diagram](docs/images/02-wiring-diagram.jpg)

| Teensy MicroMod | Transceiver | EPOS4 Compact |
| --- | --- | --- |
| pin 1 (CAN2 TX, pad 17) | TXD | – |
| pin 0 (CAN2 RX, pad 19) | RXD | – |
| 3V3 / GND | VCC / GND | GND (X11 pin 3) |
| – | CANH / CANL | X11 pin 1 / pin 2 |

- Daisy-chain **X11 → X12 → X11** (Node 1 → Node 2) and carry CAN_H, CAN_L and GND.
- Exactly **two 120 Ω** terminators: one at the Teensy transceiver, one in the last drive (**Node 2, DIP 7 = ON**). Measuring CAN_H–CAN_L with power off should give **≈ 60 Ω**.
- EPOS4 connectors: **X1** power, **X3** motor windings, **X4** Hall sensors, **X5** encoder.
- IMU (optional): SDA = pin 18, SCL = pin 19.

### 2. Configure the drives

1. Run the **Startup Wizard** in EPOS Studio (X4 = digital Hall, X5 = incremental encoder 1024 pulses/rev) and **Regulation Tuning**.
2. DIP switches: Node 1 → SW1 = ON, DIP 7 OFF. Node 2 → SW2 = ON, DIP 7 ON. **DIP 6 OFF** on both.
3. Set object **0x2001 = 2** (500 kbit/s) and power-cycle the drives.

### 3. Build, upload, run

```bash
pio run -e teensymm               # build
pio run -e teensymm -t upload     # upload
pio device monitor                # open the Serial Monitor
```

On power-up each drive sends a boot-up frame (`0x701` / `0x702`). Press **`t`** to enable both drives, then drive them with the keys below.

![Serial monitor – SDO responses](docs/images/03-serial-monitor-sdo.png)

| Key | Action |
| --- | --- |
| `t` | Initialise drives (fault reset → PVM → shutdown → enable) |
| `w` / `s` | Forward / backward |
| `a` / `d` | Turn left / right |
| `q` | Stop |
| `u` `j` / `i` `k` | Left / right wheel speed ± 10 % (300 rpm) |
| `m` | Read Statusword (`0x1437` = operation enabled, speed 0) |
| `r` | Read velocity |
| `g` | Read IMU |

Default speed is 30 % of `MaxVelocity` (3000 rpm) = **900 rpm**. The wheels are mounted mirrored, so forward uses opposite signs on the two axes.

## CANopen in brief

![CAN frames between Teensy and the drives](docs/images/04-can-frames.png)

| Object | COB-ID (Node 1 / Node 2) |
| --- | --- |
| NMT | `0x000` |
| SDO request (Teensy → drive) | `0x601` / `0x602` |
| SDO response (drive → Teensy) | `0x581` / `0x582` |
| Boot-up / Heartbeat | `0x701` / `0x702` |
| EMCY | `0x081` / `0x082` |
| RxPDO4 / TxPDO4 | `0x501` / `0x481`, `0x502` / `0x482` |

### SDO frame (expedited, 8 bytes, little-endian)

`[cmd] [index LSB] [index MSB] [sub-index] [data × 4]`

| Command | Meaning |
| --- | --- |
| `0x2F` / `0x2B` / `0x23` | Write 1 / 2 / 4 bytes |
| `0x40` | Read request |
| `0x60` | Reply: write OK |
| `0x4F` / `0x4B` / `0x43` | Reply: 1 / 2 / 4 bytes of data |
| `0x80` | Abort (bytes 4–7 = abort code) |

The data size must match the object: Controlword `0x6040` is 16-bit (`0x2B`), Target velocity `0x60FF` is 32-bit (`0x23`). A mismatch returns abort code `0x06070010`.

Example – read Device type (`0x1000`) from Node 2:
`0x602 : 40 00 10 00 00 00 00 00` → `0x582 : 43 00 10 00 92 01 02 00` (`0x0192` = 402 → CiA 402 drive).

Sequence when pressing `t`, then `w`:

![SDO sequence](docs/images/05-sdo-sequence.png)

## CiA 402 state machine

The motor is powered only in **Operation enabled**. Change state by writing the Controlword (`0x6040`), read it from the Statusword (`0x6041`).

![CiA 402 state machine](docs/images/06-cia402-state-machine.png)

| Controlword | Command |
| --- | --- |
| `0x0080` | Fault reset |
| `0x0006` | Shutdown |
| `0x000F` | Switch on + Enable operation |

Operation enabled: `(statusword & 0x006F) == 0x0027`. Useful bits: bit 3 = fault, bit 10 = target reached, bit 12 = speed 0 (PVM).

## Known issues in the current code (Rev8)

| # | Issue | Severity |
| --- | --- | --- |
| 1 | Profile acceleration / deceleration are sent as 0 (drive keeps the EPOS Studio value) | High |
| 2 | `r` reads demand velocity (`0x606B`) instead of actual velocity (`0x606C`) | High |
| 3 | `ActualPosition_Obj` is `0x6062` (demand); actual is `0x6064` | Medium |
| 4 | `CAN2_ReceiveFrame()` accepts any frame and never checks for Abort (`0x80`) | High |
| 5 | `NMT_Bootup()` uses non-existent NMT command `0x03`; use `0x000 : 82 00` instead | Medium |
| 6 | `NMT_Control()`, `Sync_message()` are wrong (unused); `DIR_POS` / `DIR_NEG` are inverted | Low |

## Next step: velocity control with PDO

An SDO update for two axes takes **8 frames**; PDO needs **3** and returns the actual velocity without polling. Enable TxPDO4 (`0x1803`), set transmission type = 1 (every SYNC), send NMT Start (`0x000 : 01 00`), then each cycle sends RxPDO4 to both nodes followed by one SYNC (`0x080`).

![PDO control cycle](docs/images/07-pdo-cycle.png)

> PDOs are not acknowledged. If the Teensy stops sending, the drive keeps the last velocity. Use heartbeat / node guarding for a real robot.

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| `CANOpen EPOS4 respond time out..` | Set `0x2001 = 2`, DIP 6 OFF, power-cycle |
| `Can't find EPOS4 Maxon motor...` | Power-cycle the drives, or apply issue 5 |
| Bus errors | Check termination (≈ 60 Ω with power off) |
| Reply `80 … 10 00 07 06` | Wrong SDO size: `2B` = 16-bit, `23` = 32-bit, `40` = read |
| EMCY `20 32 04` | Undervoltage: check supply, press `t` |
| Motors don't turn on `w` | Press `m` to check state, then `t` |
| Wheels turn against each other | Swap `DIR_POS` / `DIR_NEG` |

## References

- maxon motor, *EPOS4 Firmware Specification*, *Communication Guide*, *Module/Compact 50/5 Hardware Reference*
- [SparkFun MicroMod Teensy Processor Hookup Guide](https://learn.sparkfun.com/tutorials/micromod-teensy-processor-hookup-guide/all)
- [tonton81/FlexCAN_T4](https://github.com/tonton81/FlexCAN_T4)
- CAN in Automation, CiA 301 and CiA 402 – [can-cia.org](https://www.can-cia.org)

## Credits and license

**Author:** Udom Komin, Intelligent Machines and Virtual Reality Research Team (SMR), IIARG, NECTEC, Thailand.
`include/FlexCAN_T4*` is MIT-licensed by tonton81.

*maxon, EPOS4 and EPOS Studio are trademarks of maxon international ag. This project is not affiliated with maxon.*
