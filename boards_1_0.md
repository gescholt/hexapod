# MicroMod Carrier V1.0 — Teensy Firmware Pinout

Extracted from the current `MicroModCarrierV1.0` schematic netlist and
cross-checked against the saved `MicroModCarrierV1.0.kicad_pcb` pad nets on
**2026-09-28**. This is the firmware-facing hardware contract for **V1.0** with
a **SparkFun MicroMod Teensy** processor board. The KiCad schematics are
authoritative if this file and the hardware ever disagree.

> V1.0 is **not** the later revision (U6 eFuse, Q3 reverse protection, 1x12 J9,
> `MM_3V3_EN`). V1.0 switches servo power with a discrete **Q1/Q2 MOSFET pair**,
> has **no reverse-polarity protection**, and uses a **1x10** J9 header.

## Quick Reference — Teensy Control Pins

| Function | Teensy pin | MicroMod contact / signal | Net | Direction | Default (MCU pin undriven) |
| --- | ---: | --- | --- | --- | --- |
| **Servo power FET enable** | **43** | 46 / G3 | `DXL_PWR_SW` | Out | Off (R9 47 k pull-down) |
| **DYNAMIXEL TX enable (direction)** | **42** | 44 / G2 | `DXL_TXEN_MCU` | Out | Receive (R11 10 k pull-down) |
| DYNAMIXEL UART TX | 17 (`Serial2`) | 22 / UART2 TX | `DXL_TX` | Out | — |
| DYNAMIXEL UART RX | 16 (`Serial2`) | 20 / UART2 RX | `DXL_RX` | In | High (R16 10 k pull-up) |
| Battery voltage sense | 14 (`A0`) | 34 / A0 | `BAT_SENSE` | Analog in | — |
| I2C SDA | 18 (`SDA`, `Wire`) | 12 / I2C SDA | `I2C_SDA` | I/O | 4.7 k pull-up to 3V3 |
| I2C SCL | 19 (`SCL`, `Wire`) | 14 / I2C SCL | `I2C_SCL` | I/O | 4.7 k pull-up to 3V3 |
| NeoPixel data | 2 | 47 / PWM1 | `NEOPIXEL_DIN` | Out | — |
| EYESPI backlight PWM | 3 | 32 / PWM0 | `EYESPI_BACKLITE_PWM` | Out (PWM) | — |
| EYESPI display CS | 10 (`SS`) | 55 / SPI CS | `EYESPI_DISP_CS` | Out | Inactive (100 k pull-up) |
| EYESPI SD CS | 40 | 40 / G0 | `EYESPI_SD_CS` | Out | Inactive (100 k pull-up) |
| EYESPI touch CS | 41 | 42 / G1 | `EYESPI_TS_CS` | Out | Inactive (100 k pull-up) |
| EYESPI memory CS | 44 | 48 / G4 | `EYESPI_MEM_CS` | Out | Inactive (100 k pull-up) |
| EYESPI D/C | 4 | 10 / D0 | `EYESPI_DC` | Out | — |
| EYESPI reset | 5 | 18 / D1 | `EYESPI_RESET_N` | Out | Inactive (100 k pull-up) |
| EYESPI BUSY | 45 | 73 / G5 | `EYESPI_BUSY` | In | — |
| EYESPI touch interrupt | 29 | 16 / I2C_INT | `EYESPI_TS_INT` | In | — (no carrier pull-up) |
| SPI SCK | 13 (`SCK`) | 57 / SPI SCK | `EYESPI_SCK_MCU` | Out | — |
| SPI MOSI | 11 (`MOSI`) | 59 / SPI SDO | `EYESPI_MOSI_MCU` | Out | — |
| SPI MISO | 12 (`MISO`) | 61 / SPI SDI | `EYESPI_MISO_MCU` | In | — |
| UART1 TX (J8) | 1 (`Serial1`) | 17 / UART1 TX | `UART_TX` | Out | — |
| UART1 RX (J8) | 0 (`Serial1`) | 19 / UART1 RX | `UART_RX` | In | — |
| J9 CAN RX | 30 (`CAN1` RX) | 41 / CAN RX | `EXP_CAN_RX` | GPIO | — |
| J9 CAN TX | 31 (`CAN1` TX) | 43 / CAN TX | `EXP_CAN_TX` | GPIO | — |
| J9 G8 | 26 (`A12`) | 67 / G8 | `EXP_G8` | GPIO | — |
| J9 G7 | 9 | 69 / G7 | `EXP_G7` | GPIO | — |
| J9 G6 | 6 | 71 / G6 | `EXP_G6` | GPIO | — |
| J9 A1 | 15 (`A1`) | 38 / A1 | `EXP_A1` | Analog/GPIO | — |

Teensy numbers follow the SparkFun MicroMod Teensy pin table. Select board
**Teensy MicroMod** in Teensyduino (core 1.56 or newer). `LED_BUILTIN` is pin
13 and therefore shares the EYESPI SPI clock.

## Current Reference Designators

| Reference | Part / role |
| --- | --- |
| J1 | MicroMod M.2 E-key socket |
| J2 / D1 / FB1 | USB-C 2.0 device port / `TPD2EUSB30` ESD / VBUS ferrite |
| J3 | 6-13 V battery screw terminal (**no reverse-polarity protection**) |
| U1 | `MPM3610GQV-Z` 5 V buck (always enabled by R1) |
| U2 | `TPS2116DRLR` power mux, **priority mode** (buck first, USB backup) |
| F1 | `SMD0805-100-12` resettable fuse, `+5V_MUX` → `+5V_SYS` |
| U3 | `TLV75733PDBVR` 3.3 V LDO (always enabled by R5) |
| Q1 / Q2 / D2 | `SQS401EN` P-FET servo high-side switch / `2N7002` gate driver / 12 V gate clamp |
| JP1 | `DXL_VDD` source selector (1-2 pre-bridged) |
| U4 / U5 | `74LVC1G126` DYNAMIXEL transmitter / `74LVC1G125` receiver |
| J4 / J5 | Parallel DYNAMIXEL TTL connectors, Molex `22-05-7035` |
| J6 | Hirose `FH12-18S` EYESPI FPC connector |
| J7 / J8 | JST-SH 4-pin Qwiic I2C / 3.3 V UART1 |
| J9 | 1x10, 2.54 mm power and expansion header |
| D3 | `WS2812E-1313` NeoPixel |
| SW1 / SW2 | RESET / BOOT pushbuttons |
| TP1-TP10 | Bring-up pads: VIN_RAW, +5V_SYS, +3V3, GND, DXL_VDD, DXL_TTL, RESET_N, BOOT_N, USB_DP, USB_DM |

## Electrical Rules

- All logic on J6, J7, J8, J9 (pins 5-10) and the NeoPixel data line is
  **3.3 V only**. Do not apply 5 V.
- Battery input is **6-13 V**. `VIN_RAW` on J9 pin 4 is the unprotected
  battery rail — not a logic signal.
- **There is no reverse-polarity protection on J3.** A reversed battery
  directly damages U1, Q1, the servo bus and anything on J9 pin 4.
- MicroMod contact 4 (`3.3V_EN`) and contact 49 (`BATT_VIN`) are
  intentionally **not connected**. The 3.3 V LDO is always on; firmware cannot
  turn off the carrier 3.3 V rail.
- RESET and BOOT are active-low pushbuttons to ground; not general GPIO.
- USB-C is a USB 2.0 device/sink only (5.1 k Rd on CC1/CC2, SBU NC).

## Servo Power Switch (Q1/Q2 FET) — Teensy pin 43

```text
Teensy pin 43 (G3, contact 46) ─ R8 1k ─┬─ Q2 gate (2N7002)
                                        └─ R9 47k ─ GND
Q2 drain ─ R37 1k ─ Q1 gate  ← R7 100k pull-up to VIN_RAW, D2 12 V zener clamp
Q1 (SQS401EN P-FET): source = VIN_RAW, drain = POWER_BUS → JP1 pad 1
```

| Pin 43 | Q2 | Q1 | `POWER_BUS` | `DXL_VDD` (JP1 1-2, default) | `DXL_VDD` (JP1 2-3) |
| --- | --- | --- | --- | --- | --- |
| LOW / undriven / in reset | Off | Off (R7 pulls gate to source) | Off | Off (caps may hold charge) | **Always on** from `+5V_SYS` |
| HIGH | On | On (gate pulled low, VGS clamped by D2) | = `VIN_RAW` | = `VIN_RAW` | **Always on**, pin 43 has no effect |

Important V1.0 limitations:

- Q1 is a plain load switch: **no current limit, no soft-start, no fault
  output**. Turn-on inrush charges C11 (47 µF) + C12 (10 µF) plus the servos'
  own input capacitance directly from the battery. Do not rely on pin 43 as an
  overcurrent protection.
- The servo rail is `VIN_RAW` (6-13 V). Only connect servos rated for the
  full battery voltage range in the default JP1 1-2 position.
- USB alone does not power `VIN_RAW`: with no battery, pin 43 HIGH produces
  no servo supply.
- **JP1:** pads 1-2 ship bridged in copper. For 5 V bench servos, cut 1-2
  first, then bridge 2-3. **Never bridge both** — that ties `VIN_RAW` to
  `+5V_SYS` whenever Q1 turns on.

## DYNAMIXEL Half-Duplex Bus — `Serial2` + pin 42

```text
TX: pin 17 ─ R12 22R ─ U4 A;  U4 Y ─ R13 47R ─ DXL_TTL (J4/J5 pin 3), R14 10k pull-up to +5V_SYS
RX: DXL_TTL ─ U5 A;  U5 Y ─ R15 22R ─ pin 16, R16 10k pull-up to +3V3
DIR: pin 42 ─ R10 22R ─ DXL_TXEN ─ U4 OE (active high) and U5 /OE (active low); R11 10k pull-down
```

| Pin 42 (`DXL_TXEN`) | U4 transmitter | U5 receiver | Bus state |
| --- | --- | --- | --- |
| LOW (default) | Tri-stated | Enabled | Receive / idle |
| HIGH | Drives `DXL_TTL` | Disabled (RX held high by R16) | Transmit |

- U4 runs from `+5V_SYS` (5 V bus levels); U5 runs from `+3V3` and returns
  3.3 V logic to the Teensy.
- Configure `Serial2` 8N1 at the servo baud rate. With Dynamixel2Arduino:
  `Dynamixel2Arduino dxl(Serial2, 42);` — direction pin **42**, not 43.
- If toggling direction manually, call `Serial2.flush()` (waits for the last
  stop bit) before returning pin 42 LOW.
- Compatible with TTL DYNAMIXEL models only — not RS-485 models or PWM servos.
- **Bench-verify:** U4 (`74LVC1G126`) at VCC = 5 V specifies V<sub>IH</sub>
  = 0.7 × VCC ≈ 3.5 V, above a 3.3 V Teensy output. Check TX and OE switching
  margin on hardware before relying on it.

### J4 / J5 pinout (parallel)

| Pin | Net | Meaning |
| ---: | --- | --- |
| 1 | GND | Servo return |
| 2 | `DXL_VDD` | Selected servo supply (JP1) |
| 3 | `DXL_TTL` | Half-duplex TTL data |

## I2C — `Wire` (pins 18/19)

- Shared by J7 (Qwiic) and EYESPI J6 (touch controller etc.).
- 4.7 k pull-ups to `+3V3` (R25/R27) through 0 Ω links R26/R28; remove
  R26/R28 if downstream boards already provide strong pull-ups.
- Capacitive touch interrupt: pin 29 (`EYESPI_TS_INT`, no carrier pull-up).

### J7: Qwiic / STEMMA QT

| Pin | Net |
| ---: | --- |
| 1 | GND |
| 2 | `+3V3` |
| 3 | `I2C_SDA` (pin 18) |
| 4 | `I2C_SCL` (pin 19) |
| 5, 6 | GND (mounting pads) |

## UART1 — `Serial1` (pins 0/1) on J8

TX/RX named from the Teensy's perspective: connect J8 TX to the external
device's RX.

| Pin | Net |
| ---: | --- |
| 1 | GND |
| 2 | `+3V3` |
| 3 | `UART_RX` → Teensy pin 0 |
| 4 | `UART_TX` ← Teensy pin 1 |
| 5, 6 | GND (mounting pads) |

## EYESPI Display — `SPI` (pins 11/12/13)

Every direct GPIO/SPI line to J6 has a 22 Ω series resistor. R38-R42 (100 k
to `+3V3`, connector side) hold DISPCS, SDCS, MEMCS, TSCS and RESET inactive
while the Teensy pins are undriven. J6 uses the standard EYESPI numbering.

| J6 pin | EYESPI | Teensy pin |
| ---: | --- | ---: |
| 1 | 3V3 | — (`+3V3`) |
| 2 | LITE | 3 (PWM, 22 Ω) |
| 3 | GND | — |
| 4 | SCK | 13 |
| 5 | MOSI | 11 |
| 6 | MISO | 12 |
| 7 | DC | 4 |
| 8 | RESET | 5 |
| 9 | TCS (display CS) | 10 |
| 10 | SDCS | 40 |
| 11 | MEMCS | 44 |
| 12 | TSCS | 41 |
| 13 | SCL | 19 |
| 14 | SDA | 18 |
| 15 | INT | 29 |
| 16 | BUSY | 45 |
| 17, 18 | GP1, GP2 | NC |

Drive all four chip selects HIGH before starting SPI traffic.

## Battery Measurement — `A0` (pin 14)

`BAT_SENSE` = `VIN_RAW` through R30 100 k / R31 27 k, filtered by C18 100 nF:

$$
V_{VIN\_RAW} = V_{ADC} \times \frac{127}{27} \approx V_{ADC} \times 4.7037
$$

At 13 V, A0 sees 2.764 V. There is no reverse-protection drop, so this is
the battery terminal voltage (minus wiring loss). On USB power alone A0 reads
≈ 0 V. After `analogReadResolution(12)` (Teensy default is 10-bit) with the
3.3 V reference:
`vbat = analogRead(A0) * 3.3f / 4095.0f * 127.0f / 27.0f;`

## NeoPixel — pin 2

D3 (`WS2812E-1313`) data via R29 33 Ω, powered from `+3V3`. 3.3 V is below
the WS2812E 3.5 V minimum VDD; confirm operation on the prototype. Single
pixel, DOUT unconnected.

## J9: Power + Expansion (1x10)

| Pin | Net | Teensy pin | Notes |
| ---: | --- | ---: | --- |
| 1 | GND | — | |
| 2 | `+3V3` | — | |
| 3 | `+5V_SYS` | — | Fused, muxed 5 V |
| 4 | `VIN_RAW` | — | Raw battery, up to 13 V, **unprotected** |
| 5 | `EXP_CAN_RX` | 30 | CAN1 RX; no transceiver fitted |
| 6 | `EXP_CAN_TX` | 31 | CAN1 TX; no transceiver fitted |
| 7 | `EXP_G8` | 26 | Also `A12` |
| 8 | `EXP_G7` | 9 | |
| 9 | `EXP_G6` | 6 | |
| 10 | `EXP_A1` | 15 (`A1`) | 3.3 V max |

MicroMod contacts 63, 65, 66, 68 and 70 are NC on V1.0 (no G9/G10/SDIO pins
on J9).

## Onboard Controls

| Item | Connection | Notes |
| --- | --- | --- |
| SW1 RESET | Contact 6, `RESET_N` (TP7) | Active low |
| SW2 BOOT | Contact 11, `BOOT_N` (TP8) | Active low; Teensy program button |

There is no servo-fault feedback signal and no hardware E-stop input on V1.0.

## Recommended Startup

```cpp
constexpr uint8_t PIN_DXL_PWR  = 43;  // G3: Q1/Q2 servo power FET
constexpr uint8_t PIN_DXL_DIR  = 42;  // G2: HIGH = TX, LOW = RX
constexpr uint8_t PIN_BAT      = A0;  // pin 14
constexpr uint8_t PIN_NEOPIXEL = 2;
constexpr uint8_t PIN_LITE     = 3;
constexpr uint8_t CS_DISP = 10, CS_SD = 40, CS_TOUCH = 41, CS_MEM = 44;
constexpr uint8_t PIN_DISP_DC = 4, PIN_DISP_RST = 5, PIN_BUSY = 45, PIN_TS_INT = 29;

void setup() {
  digitalWrite(PIN_DXL_PWR, LOW);  pinMode(PIN_DXL_PWR, OUTPUT);  // servo power off
  digitalWrite(PIN_DXL_DIR, LOW);  pinMode(PIN_DXL_DIR, OUTPUT);  // bus in receive
  for (uint8_t cs : {CS_DISP, CS_SD, CS_TOUCH, CS_MEM}) {
    digitalWrite(cs, HIGH); pinMode(cs, OUTPUT);                  // all SPI CS inactive
  }
  digitalWrite(PIN_DISP_RST, HIGH); pinMode(PIN_DISP_RST, OUTPUT);
  pinMode(PIN_BUSY, INPUT);
  pinMode(PIN_TS_INT, INPUT_PULLUP);
  Wire.begin();                    // SDA 18 / SCL 19
  SPI.begin();                     // SCK 13 / MOSI 11 / MISO 12
  Serial1.begin(115200);           // J8
  // Serial2 / Dynamixel2Arduino(Serial2, PIN_DXL_DIR) for the servo bus
}
```

Arming sequence (JP1 1-2):

1. Check battery voltage on A0 is within the servos' rated range.
2. Drive **pin 43 HIGH**; wait for the servos to boot (model-specific,
   use a bounded ping/retry loop rather than a fixed delay).
3. Ping the expected IDs, read status/hardware-error registers, command
   torque off, configure modes/limits.
4. Set a safe goal (e.g. current position), then enable torque per servo.

Disarm: stop motion, torque off, `Serial2.flush()`, pin 42 LOW, then pin 43
LOW. With JP1 2-3, pin 43 does not remove servo power. Removing power during
regenerative braking can overvoltage the servo rail; V1.0 has no OVLO or
dump load.

## Power Architecture

```mermaid
flowchart TD
    BAT["J3: 6-13 V battery / VIN_RAW (no reverse protection)"] --> BUCK["U1 MPM3610 buck → BUCK_5V"]
    BAT --> Q1["Q1 P-FET, gate via Q2 ← pin 43 (G3)"]
    BAT --> ADC["R30/R31 divider → A0"]
    BAT --> J9P4["J9 pin 4"]
    Q1 --> BUS["POWER_BUS / JP1 pad 1"]
    BUCK --> MUX["U2 TPS2116, priority: VIN1 = BUCK_5V"]
    USB["USB-C VBUS → FB1"] --> MUX
    MUX --> F1["+5V_MUX → F1 PTC"]
    F1 --> SYS["+5V_SYS"]
    SYS --> J1V["J1 USB_VIN (contact 9)"]
    SYS --> LDO["U3 TLV75733, always on"]
    LDO --> V33["+3V3"]
    SYS --> U4["U4 DXL transmitter VCC"]
    SYS --> JPAD3["JP1 pad 3"]
    BUS -. "1-2 default" .-> DXL["DXL_VDD / J4-J5 pin 2"]
    JPAD3 -. "2-3 bench, bypasses Q1" .-> DXL
```

U2 is in priority mode (MODE tied to VIN1, PR1 divider R35/R36 → ≈ 4.03 V
switchover): battery-derived `BUCK_5V` wins when valid; USB VBUS is the
backup. Both sources may be connected at once.

## Source Schematics

| Schematic | Coverage |
| --- | --- |
| [01_MicroMod_USB.kicad_sch](01_MicroMod_USB.kicad_sch) | J1, USB-C, ESD, RESET, BOOT |
| [02_Power.kicad_sch](02_Power.kicad_sch) | Battery input, buck, mux, fuse, LDO, A0 divider |
| [03_Dynamixel.kicad_sch](03_Dynamixel.kicad_sch) | Q1/Q2 servo switch, JP1, U4/U5 half-duplex |
| [04_EYESPI.kicad_sch](04_EYESPI.kicad_sch) | J6 EYESPI, series resistors, CS/RESET pull-ups |
| [05_IO_Status.kicad_sch](05_IO_Status.kicad_sch) | J7, J8, J9, NeoPixel, test pads, mounting holes |
| [MicroModCarrierV1.0.kicad_pcb](MicroModCarrierV1.0.kicad_pcb) | Physical pad numbering and placement |

- [SparkFun MicroMod Teensy hookup guide](https://learn.sparkfun.com/tutorials/micromod-teensy-processor-hookup-guide/all)
