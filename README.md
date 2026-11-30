# VolumeControl — Relay Attenuator system reference

**Owner / intended Matter manufacturer:** Justin Lewis  
**Intended Matter model:** Relay Attenuator  
**Application version:** `1.0` · **Internal firmware baseline:** `VC4.1` (Matter Fan Multi-Speed)  
**Reference date:** 2026-11-30

This document explains the system-level contract behind `main/app_driver.cpp` and `main/app_main.cpp`: how the analogue hardware, relay encoding, Matter state, physical knob, startup safety and diagnostic evidence fit together. Read it before changing the firmware, PCB wiring or Matter configuration. It is intended for both human maintainers and AI coding agents.

> **Status and evidence:** VC4.1 is the current working firmware as reported by the owner on 2026-11-30, after raising the physical potentiometer from zero. The supplied VC4.1 log excerpt confirms successful idle I²C readbacks on both boards and a 0% pot ceiling; the later successful operation is owner-reported, not a complete captured regression sweep. The current drop-in has verbose diagnostics enabled (`VC_VERBOSE_DIAGNOSTICS=1` in both files). VC3 remains the historical, extensively digitally validated dimmable-light fallback. The resistor-ladder model and hardware tables are unchanged. Register verification does **not** measure relay contacts, analogue attenuation, channel matching, switching transients or ground isolation. The final SDK identification values, reduced-logging VC4.1 flash and exhaustive fan command/restore tests are not independently evidenced.

## Contents

1. [System architecture and invariants](#1-system-architecture-and-invariants)
2. [Hardware and wiring](#2-hardware-and-wiring)
3. [Schematic and BOM](#3-schematic-and-bom)
4. [Resistor ladder, relay encoding and attenuation](#4-resistor-ladder-relay-encoding-and-attenuation)
5. [Matter interface and commands](#5-matter-interface-and-commands)
6. [Volume calculation and control state](#6-volume-calculation-and-control-state)
7. [Potentiometer signal processing](#7-potentiometer-signal-processing)
8. [Startup, mute and state transitions](#8-startup-mute-and-state-transitions)
9. [I²C implementation, synchronization and error handling](#9-i²c-implementation-synchronization-and-error-handling)
10. [Source map and operational configuration](#10-source-map-and-operational-configuration)
11. [Build, flashing and commissioning](#11-build-flashing-and-commissioning)
12. [Validation, troubleshooting and maintenance](#12-validation-troubleshooting-and-maintenance)
13. [Source provenance and scope](#13-source-provenance-and-scope)

14. [Appendix A — complete schematic netlist](#appendix-a--complete-schematic-netlist)
15. [Appendix B — complete component BOM](#appendix-b--complete-component-bom)
16. [Appendix C — complete hardware state table](#appendix-c--complete-hardware-state-table)
17. [Appendix D — Home percentage mapping](#appendix-d--home-percentage-mapping)
18. [Appendix E — reproducible resistor network model](#appendix-e--reproducible-resistor-network-model)

## 1. System architecture and invariants

The device is a passive, balanced, stereo line-level relay attenuator with an ESP32-C6 controller. It is represented to Apple Home as a Matter fan for percentage control without participating in general lighting commands; it is not a physical fan. The controller operates two identical relay PCBs, one per stereo channel. The analogue signal never passes through the microcontroller or ADC; only the potentiometer control voltage is digitized.

```mermaid
flowchart LR
    Home[Apple Home / Matter controller] -->|FanMode / PercentSetting / SpeedSetting| Matter[ESP-Matter fan endpoint]
    Matter --> State[VC4.1 control state and safety gates]
    State <-->|Last nonzero request| NVS[Application NVS]
    Pot[Physical volume ceiling] --> ADC[ADC median, taper correction, buckets]
    ADC --> State
    State --> Encode[0..127 relay code to GPIO byte]
    Encode -->|I2C 0x20| R[Right channel PCB]
    Encode -->|I2C 0x21| L[Left channel PCB]
    R -->|IODIR / GPIO / OLAT| Verify[Digital verification]
    L -->|IODIR / GPIO / OLAT| Verify
    Verify --> State
    RI[Balanced right input] --> R --> RO[Balanced right output]
    LI[Balanced left input] --> L --> LO[Balanced left output]
```

The channel-address assignment is from the owner's hardware handoff; both addresses receive identical bytes regardless of which physical board is right/left. The local variable names `left` and `right` inside `setVolume()` are not a physical wiring reference.

**Behavioral contract (do not regress):**

- Home fan percentage is a requested fraction of the available *relay-code range*. The physical knob is a ceiling, not a second Home percentage controller. Moving it must never move the Home slider or turn an Off device On.
- There are 128 logical hardware states: `0` is hard mute, `1..127` are progressively louder settings. `127` is the minimum available loss, not a gain stage or guaranteed zero insertion loss under load.
- Off and an effective code of zero both command K16 released on each board. At nonzero codes K16 stays energized. Do not insert mute commands between ordinary nonzero changes.
- On restores the previous requested nonzero percentage, subject to the current knob limit. A positive fan percentage or speed request explicitly enables output; mode-only On is intended to restore the saved request.
- Every boot starts muted and Off, even if the last fan state was On. Retain the last nonzero percentage in application NVS (25% if absent or invalid); do not force full output.
- Only a verified two-board command enters the output cache. Unchanged verified targets do not cause further relay writes. Errors must remain visible in production.
- BOOT press/release requests a Matter factory reset after startup; hardware RESET is a normal reboot. Routine firmware updates must not erase commissioning data.

## 2. Hardware and wiring

### Controller, supply and I²C

| Function | Hardware / setting |
|---|---|
| MCU | Adafruit ESP32-C6 Feather |
| I²C controller | `I2C_NUM_0`, legacy ESP-IDF master API, 100 kHz |
| SDA / SCL | GPIO19 / GPIO18 |
| I²C power enable | GPIO20, driven high by `enable_i2c_power()`; not the relay coil supply |
| Relay expanders | IC1: MCP23008-E/SO, 7-bit addresses `0x20`, `0x21` |
| Coil drivers | IC2: ULN2803A, eight low-side Darlington channels |
| Relays | K9–K16: Omron G6K-2P-DC5, eight dual-pole changeover relays per board |
| Power | External 5 V supply for relay boards; USB-powered Feather alone is not evidence that relays have power |
| Knob ADC | ADC unit 1, channel 1, `ADC_ATTEN_DB_12`, default bit width |
| Factory reset | BOOT / GPIO9, active low; normal RESET is separate |

The MCP23008 outputs drive the ULN2803A inputs; a high input turns on its low-side coil driver. The relay coils have their positive ends on +5 V; J1–J8 connect the sinks to K9–K16 respectively. IC2 COM is tied to +5 V for its clamp diodes. ADDR is a three-position switch: A0/A1/A2 have 10 kΩ pulldowns, and the switches can pull each address input high. The address is `0x20 | (A2<<2) | (A1<<1) | A0`. Thus the two boards differ in A0 only (verify actual switch orientation rather than guessing from the mechanical markings). R4 pulls `/RST` high. C1/C2 decouple supply. ON and RLED are the board's power indicator, not a relay-state indicator.

**Important schematic naming trap:** the Eagle net named `ATT_SCL` actually connects to **IC1.SDA**, I2C connector pin 2 and R6. The net named `ATT_SDA` actually connects to **IC1.SCL**, connector pin 1 and R5. Follow the IC pin functions rather than the misleading net names.

| PCB I2C header pin | Actual schematic connection |
|---:|---|
| 1 | IC1.SCL, firmware GPIO18 |
| 2 | IC1.SDA, firmware GPIO19 |
| 3 | +5 V |
| 4 | DGND |

The schematic shows IC1 powered at +5 V and R5/R6 pulling the bus up to +5 V. This is **not** proof that the assembled Feather-facing bus is voltage-safe: the exact installed level shifting and power interconnect were not supplied. Before replicating the hardware, verify compatible I²C voltage levels and a suitable bidirectional interface; do not assume ESP32-C6 GPIOs are 5 V tolerant or connect the board's +5 V header to an arbitrary Feather pin. The firmware GPIO20 enable and internal pull-ups do not provide level translation. Do not change the wiring of an already functioning assembly merely because a schematic net name is misleading.

### Balanced analogue connections

Each PCB's A/B resistor networks are the hot and cold legs **of one balanced channel**, not the left/right stereo channels. Eagle's `ATT_INL`/`ATT_OUTL` and `ATT_INR`/`ATT_OUTR` likewise name the two networks on a board, not two separate stereo channels. Both poles of each relay move the two legs together. There are two PCBs and four analogue signal legs in the complete stereo unit.

| XLR signal | IN schematic pin | Path | OUT schematic pin | Physical wiring on the owner's assembly |
|---|---:|---|---:|---|
| Pin 2, hot (+) | 3 | A / `ATT_INL` → `ATT_OUTL` | 1 | Upper input → upper output |
| Pin 3, cold (−) | 1 | B / `ATT_INR` → `ATT_OUTR` | 3 | Lower input → lower output |
| Pin 1 / shield reference | 2 | AGND | 2 | Middle input/output (owner's common ground/chassis network) |

This mapping comes from the supplied schematic and the owner's observed connector orientation. IN/OUT connector numbering reverses. **Do not swap the two signal legs to make the schematic pin numbers match.** For new hardware, inspect the actual connector orientation and verify continuity unpowered. Never confuse XLR pin 2 with PCB connector pin 2.

AGND ties the shunts in both analogue networks, both middle connector pins, and K16's normally closed contacts together. JG is the drawn AGND-to-DGND jumper. The installed jumper/chassis bonding and ground-loop behavior need separate confirmation; the schematic alone does not establish a fault or dictate a particular enclosure bonding strategy. The unit was reported to pass audio after the firmware fixes, without changing the analogue wiring.

## 3. Schematic and BOM

### Schematic (embedded electrical connectivity)

These diagrams are generated from the original Eagle pin-to-net connections and BOM resistance values, not a generic attenuator illustration. Each node is a named Eagle net; solid edges are resistors, dotted arrows are **alternative** relay contacts (arrows only show common-to-throw labeling, not current direction). For each relay, exactly one of its NC or NO edges is closed in a settled state; both poles operate together. NC is selected when the GPIO is low, NO when high. Do not interpret both dotted edges as permanently connected. AGND is the same node throughout both legs. For the complete digital, power, and analogue connections, see [Appendix A](#appendix-a--complete-schematic-netlist). These diagrams reproduce electrical topology, not Eagle symbol placement, PCB geometry or footprints.

**A leg (hot):**

```mermaid
flowchart LR
    n0["AGND"]
    n1["ATT_INL (input)"]
    n2["ATT_OUTL (output)"]
    n3["N$100"]
    n4["N$101"]
    n5["N$114"]
    n6["N$115"]
    n7["N$116"]
    n8["N$117"]
    n9["N$41"]
    n10["N$52"]
    n11["N$55"]
    n12["N$75"]
    n13["N$76"]
    n14["N$78"]
    n15["N$80"]
    n16["N$92"]
    n17["N$96"]
    n18["N$97"]
    n1 ---|R1A 768 ohm| n13
    n0 ---|R21A 768 ohm| n4
    n13 ---|R2A 13000 ohm| n12
    n15 ---|R4A 90.9 ohm| n13
    n0 ---|R6A 6810 ohm| n14
    n5 ---|R7A 200 ohm| n15
    n0 ---|R9A 3740 ohm| n16
    n6 ---|R10A 442 ohm| n5
    n0 ---|R12A 2000 ohm| n17
    n7 ---|R13A 1100 ohm| n6
    n10 ---|R19SA 1100 ohm| n9
    n0 ---|R15A 1210 ohm| n18
    n11 ---|R16A 2430 ohm| n7
    n8 ---|R16SA 1620 ohm| n11
    n0 ---|R18A 909 ohm| n3
    n9 ---|R19A 28000 ohm| n8
    n12 -. K9 NC .-> n0
    n12 -. K9 NO .-> n1
    n15 -. K10 NC .-> n14
    n15 -. K10 NO .-> n13
    n5 -. K11 NC .-> n16
    n5 -. K11 NO .-> n15
    n6 -. K12 NC .-> n17
    n6 -. K12 NO .-> n5
    n7 -. K13 NC .-> n18
    n7 -. K13 NO .-> n6
    n8 -. K14 NC .-> n3
    n8 -. K14 NO .-> n7
    n10 -. K15 NC .-> n4
    n10 -. K15 NO .-> n8
    n2 -. K16 NC .-> n0
    n2 -. K16 NO .-> n10
```

**B leg (cold):**

```mermaid
flowchart LR
    n0["AGND"]
    n1["ATT_INR (input)"]
    n2["ATT_OUTR (output)"]
    n3["N$102"]
    n4["N$103"]
    n5["N$104"]
    n6["N$107"]
    n7["N$108"]
    n8["N$109"]
    n9["N$120"]
    n10["N$121"]
    n11["N$122"]
    n12["N$123"]
    n13["N$40"]
    n14["N$50"]
    n15["N$57"]
    n16["N$61"]
    n17["N$77"]
    n18["N$82"]
    n18 ---|R1B 768 ohm| n1
    n3 ---|R21B 768 ohm| n0
    n17 ---|R2B 13000 ohm| n18
    n9 ---|R4B 90.9 ohm| n18
    n8 ---|R6B 6810 ohm| n0
    n10 ---|R7B 200 ohm| n9
    n7 ---|R9B 3740 ohm| n0
    n11 ---|R10B 442 ohm| n10
    n6 ---|R12B 2000 ohm| n0
    n12 ---|R13B 1100 ohm| n11
    n14 ---|R19SB 1100 ohm| n13
    n5 ---|R15B 1210 ohm| n0
    n15 ---|R16B 2430 ohm| n12
    n16 ---|R16SB 1620 ohm| n15
    n4 ---|R18B 909 ohm| n0
    n13 ---|R19B 28000 ohm| n16
    n17 -. K9 NC .-> n0
    n17 -. K9 NO .-> n1
    n9 -. K10 NC .-> n8
    n9 -. K10 NO .-> n18
    n10 -. K11 NC .-> n7
    n10 -. K11 NO .-> n9
    n11 -. K12 NC .-> n6
    n11 -. K12 NO .-> n10
    n12 -. K13 NC .-> n5
    n12 -. K13 NO .-> n11
    n16 -. K14 NC .-> n4
    n16 -. K14 NO .-> n12
    n14 -. K15 NC .-> n3
    n14 -. K15 NO .-> n16
    n2 -. K16 NC .-> n0
    n2 -. K16 NO .-> n14
```

**Digital control and coil supply (one board):**

```mermaid
flowchart LR
    SDA["Header 2 / SDA"] --- IC1["IC1 MCP23008"]
    SCL["Header 1 / SCL"] --- IC1
    V["Header 3 / +5 V"] --- IC1
    G["Header 4 / DGND"] --- IC1
    V --- PU["R5/R6 10k pull-ups to SCL/SDA"]
    PU --- SDA
    PU --- SCL
    ADDR["ADDR switch and R1-R3 pulldowns"] --- IC1
    IC1 -->|GP7..GP0| IC2["IC2 ULN2803A"]
    V --- IC2
    G --- IC2
    IC2 -->|J1..J8 low-side sinks| COILS["K9..K16 coils"]
    V --- COILS
    V --- DECOUPLE["C1/C2 decoupling"] --- G
    V --- RESET["R4 10k /RST pull-up"] --- IC1
    V --- LED["RLED and ON indicator"] --- G
    G --- JG["JG ground jumper"] --- AGND
```

The power/control view is functional; the pull-ups are two separate resistors, not a short between bus lines. The exact pin-by-pin netlist in Appendix A is authoritative for connectivity. Physical layout and original CAD editing still require the Eagle file; the entire electrical connectivity and nominal component data are embedded below.

### Bill of materials

[Complete machine-readable BOM (Appendix B)](#appendix-b--complete-component-bom)

Quantities below are per PCB, consistent with the designator counts in the supplied BOM. Two boards require twice the quantities. The table reproduces all 26 component groups; Appendix B preserves the manufacturer, footprint, mounting type and notes. Resistance values are decoded from the Vishay part numbers (nominal, not measured). The original quotation and workbook formatting are not reproduced here; all 26 normalized electrical BOM groups are included. The BOM is for the relay PCB, not a complete enclosure-level purchase list: the Feather, potentiometer, external supply, XLR connectors, cables and enclosure are not itemized in it.

| Designators | Qty/PCB | Manufacturer | Part number | Nominal / purpose |
|---|---:|---|---|---|
| ADDR | 1 | Omron Electronics | `A6E-3104-N` | DIL/CODE SWITCH |
| C1 C2 | 2 | Vishay Beyschlag/Draloric/BC Components | `K104Z15Y5VE5TL2` | CAPACITOR |
| I2C | 1 | JST Sales America Inc. | `B4B-XH-A` | 4p header |
| IC1 | 1 | Microchip Technology | `MCP23008-E/SO` | MCP23008 |
| IC2 | 1 | UMW | `ULN2803A` | Darlington Driver |
| IN OUT | 2 | JST Sales America Inc. | `B3B-XH-A` | 3p header |
| J1 J2 J3 J4 J5 J6 J7 J8 JG | 9 | YAGEO | `JPW-05-R-52-` | Bridge |
| K9 K10 K11 K12 K13 K14 K15 K16 | 8 | Omron Electronics | `G6K-2P-DC5` | Low Signal Relay |
| ON | 1 | Vishay Semiconductor | `TLHA44R1S2` | LED |
| R1 R2 R3 R4 R5 R6 | 6 | Vishay Dale | `CMF5510K000FHEB` | 10000 Ω; Resistor 1/2W |
| R1A R1B R21A R21B | 4 | Vishay Dale | `CMF55768R00FHEB` | 768 Ω; Resistor 1/2W |
| R2A R2B | 2 | Vishay Dale | `CMF5513K000FHEB` | 13000 Ω; Resistor 1/2W |
| R4A R4B | 2 | Vishay Dale | `CMF5590R900FHEB` | 90.9 Ω; Resistor 1/2W |
| R6A R6B | 2 | Vishay Dale | `CMF556K8100FHEB` | 6810 Ω; Resistor 1/2W |
| R7A R7B | 2 | Vishay Dale | `CMF55200R00FHEB` | 200 Ω; Resistor 1/2W |
| R9A | 1 | Vishay Dale | `CMF553K7400FHEK` | 3740 Ω; Resistor 1/2W |
| R9B | 1 | Vishay Dale | `CMF553K7400FHEB` | 3740 Ω; Resistor 1/2W |
| R10A R10B | 2 | Vishay Dale | `CMF55442R00FHEB` | 442 Ω; Resistor 1/2W |
| R12A R12B | 2 | Vishay Dale | `CMF552K0000FHEB` | 2000 Ω; Resistor 1/2W |
| R13A R13B R19SA R19SB | 4 | Vishay Dale | `CMF551K1000FHEB` | 1100 Ω; Resistor 1/2W |
| R15A R15B | 2 | Vishay Dale | `CMF551K2100FHEB` | 1210 Ω; Resistor 1/2W |
| R16A R16B | 2 | Vishay Dale | `CMF552K4300FHEB` | 2430 Ω; Resistor 1/2W |
| R16SA R16SB | 2 | Vishay Dale | `CMF551K6200FHEB` | 1620 Ω; Resistor 1/2W |
| R18A R18B | 2 | Vishay Dale | `CMF55909R00FHEB` | 909 Ω; Resistor 1/2W |
| R19A R19B | 2 | Vishay Dale | `CMF5528K000FHEB` | 28000 Ω; Resistor 1/2W |
| RLED | 1 | Vishay Dale | `CMF55150R00FHEB` | 150 Ω; Resistor 1/2W |

## 4. Resistor ladder, relay encoding and attenuation

### Why this is not a simple variable series resistor

The analogue network is a switched series/shunt attenuator. In each leg there is a chain of series resistors and switched paths to either the preceding signal node or a shunt resistor. The changeover contacts reconfigure the network; they do not simply add a set of independent series resistances. For example, K9 switches the R2A/B branch between AGND and the input node, while R1A/B remains a path from input to the next node. K10–K15 switch their common contacts between the preceding signal node and ground through their shunt resistor. K16 then selects either the final ladder output or AGND. R16SA/B and R19SA/B are additional series elements in the two largest stages. Read the netlist and solve the interconnected resistances rather than multiplying standalone voltage-divider ratios.

The schematic relay contact names are `P` (common), `O` (normally closed/de-energized) and `S` (normally open/energized). In the calculation, each energized contact shorts P to S and each released contact shorts P to O. Each relay controls both balanced legs.

### Relay table

The logical code is a seven-bit **volume** code (larger = louder). The seven relay stages are nominally binary-weighted in attenuation; turning a stage **on** removes its nominal loss. K16 is separate from the seven-bit code. The table's calculated loss is the loss from maximum when only the corresponding stage is released, under the nominal unloaded model. It is not an assertion that its contribution is identical in every possible relay combination.

| Relay | MCP23008 GPIO | Logical bit | Coil jumper | Nominal loss when released | Calculated loss from max |
|---|---|---:|---|---:|---:|
| K9 | GP7 | 0 | J1 | 0.5 dB | 0.499 dB |
| K10 | GP6 | 1 | J2 | 1 dB | 0.983 dB |
| K11 | GP5 | 2 | J3 | 2 dB | 1.920 dB |
| K12 | GP4 | 3 | J4 | 4 dB | 3.993 dB |
| K13 | GP3 | 4 | J5 | 8 dB | 7.988 dB |
| K14 | GP2 | 5 | J6 | 16 dB | 15.922 dB |
| K15 | GP1 | 6 | J7 | 32 dB | 32.005 dB |
| K16 | GP0 | none | J8 | Hard mute | Both output legs to AGND (ideal) |

For a nonzero code `c`, approximate positive attenuation is `0.5 * (127 - c)` dB, or signed voltage gain `-0.5 * (127 - c)` dB. These are approximations, not calibration constants used by VC3 or VC4.1. At code zero, K16 releases and the output is hard-muted; **zero is not the next 0.5 dB step**. At code 127, all eight GPIO bits are high and the seven stages are in their lowest-loss positions. Code 127 does not mechanically short input to output or eliminate all series impedance.

### Encoding: why `nibbleShift()` must be preserved

Despite its name, `nibbleShift()` reverses all eight bits, not the two four-bit nibbles. `relayByte()` clamps the requested code to `0..127`, reverses the bits, then sets GP0 **only** if the code is nonzero:

```text
b = reverse_bits_8(clamp(c, 0, 127)) OR (1 if c > 0 else 0)
```

GP7 ← code bit 0, GP6 ← code bit 1, …, GP1 ← code bit 6; GP0 ← nonzero enable. Example: code 64 (`01000000`) reverses to `00000010`, then OR 1 gives `0x03`, energizing K15 and K16. Reversing the meaning of the code or changing the byte mapping would invert or scramble attenuation; forcing GP0 high at zero would defeat the hard mute.

| Code | GPIO hex | Energized relays | Calculated gain (unloaded) |
|---:|---|---|---:|
| 0 | `0x00` | none | hard mute |
| 1 | `0x81` | K9, K16 | −62.944 dB |
| 2 | `0x41` | K10, K16 | −62.443 dB |
| 32 | `0x05` | K14, K16 | −47.502 dB |
| 64 | `0x03` | K15, K16 | −31.426 dB |
| 96 | `0x07` | K14, K15, K16 | −15.496 dB |
| 100 | `0x27` | K11, K14, K15, K16 | −13.510 dB |
| 102 | `0x67` | K10, K11, K14, K15, K16 | −12.513 dB |
| 127 | `0xFF` | K9–K16 | 0.000 dB |

**Complete reference:** [all 128 hardware states (Appendix C)](#appendix-c--complete-hardware-state-table), including energized relays, output gain for open-circuit and 10/20/100 kΩ differential loads, incremental gain, and which codes appear in the two VC3 logs. [Home percentage mapping (Appendix D)](#appendix-d--home-percentage-mapping) contains all 101 integer requests for VC4.1, with the historical VC3 conversion alongside for comparison.

### Circuit calculation and uniformity

The embedded [reproducible model (Appendix E)](#appendix-e--reproducible-resistor-network-model) reads the schematic netlist and BOM nominal resistances, unifies the nets joined by ideal relay contacts, and solves Kirchhoff's current law for the two legs. It assumes an ideal balanced differential source (+0.5 V and −0.5 V relative to AGND), no contact resistance, and no output load unless specified. The output is the differential voltage between the two K16 common contacts. The signed gain is `20*log10(abs(Vout_diff / Vin_diff))` dB. A negative number means attenuation. Zero code produces zero differential voltage in this ideal model and is listed as `mute` instead of attempting `log10(0)`.

The independently calculated 127 nonzero codes have **126/126 strictly increasing gain transitions**, with a minimum step of 0.4265 dB and maximum of 0.5846 dB. The approximation is very close to a uniform 0.5 dB hardware ladder. For historical VC3 at full pot, using nearest-integer Matter conversion `m = round(254*percent/100)`, the 1–100% Home sequence has 73 one-code and 26 two-code steps; mean step about 0.631 dB, smallest 0.436 dB, largest 1.083 dB. Maximum departure from a straight line in dB between its endpoints is about 0.425 dB. Controller conversion and transient levels can vary, so the historical mapping is a deterministic example, not an assertion about all Home implementations. VC4.1 instead uses the direct integer percentage mapping in Appendix D.

With a fixed 100% ceiling there are only 100 integer nonzero Home requests for 127 nonzero hardware codes. Skipped hardware codes are expected; historical VC3 raw Matter levels `2*c` for `c=1..127` reach each code at full pot. VC4.1 exposes only 100 positive integer percentage requests, so it cannot address every nonzero code at full pot through that interface. A resistor-specific lookup table could refine the ideal dB curve, but would add complexity for little practical benefit and would not eliminate the one/two-code quantization. VC3 and VC4.1 intentionally use integer arithmetic rather than a LUT or audio voltage computation.

At code 127, the calculated unloaded gain is 0 dB, but a 10 kΩ differential load yields −1.176 dB, 20 kΩ yields −0.608 dB, and 100 kΩ yields −0.125 dB. The equivalent differential output resistance at that code is about 1.45 kΩ for the ideal source (roughly 725 Ω per symmetric leg). Actual amplifier impedance, source impedance, tolerances, contact resistance and wiring determine real gain. The nominal 13.51 dB difference between VC2 maximum (code 100) and VC3/VC4.1 maximum (127) corresponds to approximately 4.7× voltage unloaded. Use care with connected amplifiers after upgrading.

## 5. Matter interface and commands

VC4.1 replaces the VC3 `dimmable_light` endpoint with `fan::create()` and explicitly adds `cluster::fan_control::feature::multi_speed`. The root node is unchanged. `light_endpoint_id`, `app_driver_light_init()` and `app_driver_light_set_defaults()` retain their legacy names for compatibility with `app_priv.h`; they now refer to the fan. There is no lighting endpoint created by these two source files. The purpose is to avoid Siri's general lighting commands while retaining a native Apple Home percentage slider without Home Assistant. Generic fan commands may now affect the device. HVAC commands targeting a thermostat are expected to remain separate, but actual Siri classification and household automations should be tested.

### Fan Control cluster (`0x0202`)

| Attribute | ID | Configuration / application meaning |
|---|---|---|
| FanMode | `0x0000` | Off=0, High=3; High means enabled, not 100% volume |
| FanModeSequence | `0x0001` | 5 (Off/High sequence) |
| PercentSetting | `0x0002` | 0..100; 0 mutes, positive value requests On and volume |
| PercentCurrent | `0x0003` | Published requested percentage while On, zero while Off |
| SpeedMax | `0x0004` | 100 (Multi-Speed feature) |
| SpeedSetting | `0x0005` | 0..100, one speed unit equals one percentage point |
| SpeedCurrent | `0x0006` | Published requested speed while On, zero while Off |

The Matter stack handles network access, reporting and subscriptions. `app_attribute_update_cb()` dispatches `PRE_UPDATE` to `app_driver_attribute_update()`. The driver filters by endpoint and FanControl cluster, ignores its own publication callbacks, accepts `PercentSetting` and `SpeedSetting` equally, rejects values above 100 (including the nullable sentinel 255), and handles mode Off, High and compatibility values 4 and 6. Other mode values are rejected. The SDK may normalize modes or generate related attribute writes before or after the application callback; the code does not distinguish their original source. There is no custom raw Matter command parser or lighting OnOff/LevelControl handler in VC4.1.

`publishFanState()` updates mode, percent setting, speed setting, percent current and speed current, in that order, using the existing attribute value type. It writes only changed values and guards the physical callback with `publishingFanState`. `syncFanStateIfNeeded()` runs after the ADC task releases `controlMutex`, waits until On settling completes, acquires the CHIP stack lock, snapshots state under `controlMutex` and publishes. Failed publication remains dirty and is retried after about 1 s. These public current/setting attributes describe the **requested controller state**, not the actual knob-limited output, measured contact state or analogue gain. Pot movement never changes the requested percent.

VC4 (initial fan version) lacked Multi-Speed. Its log contained `Failed to get SpeedMax with error: 0x86` (unsupported attribute). VC4.1 adds the feature and its three speed attributes. A later VC4.1 log excerpt did not show that error; it showed both expanders correctly at mute with the knob at zero. After raising the knob the owner reported the system working. Do not remove Multi-Speed merely because percentage-only control looks sufficient.

### Historical VC3 interface (fallback only)

VC3 created a dimmable light using OnOff (`0x0006`) and LevelControl (`0x0008`). `CurrentLevel` 1..254 represented brightness; raw 0/1 muted, 254 was maximum, and `0xFF` was a nullable sentinel. Startup policy forced StartUpOnOff=0 and nullable OnLevel/StartUpCurrentLevel, preserving CurrentLevel. The SDK handled On/Off/Toggle and MoveToLevel, Move, Step, Stop and corresponding WithOnOff commands. General Siri lighting requests could mute it because it advertised a light. Those clusters and startup attributes are not the VC4.1 control interface. Switching back requires a device-type migration/recommissioning review.

## 6. Volume calculation and control state

| Quantity | Range | Meaning |
|---|---|---|
| `requestedPercent` | 1..100 | Last nonzero network request; retained while Off |
| `potLimit` | 0, 10, …, 100 | Filtered physical ceiling expressed in percent |
| Hardware relay code | 0..127 | Physical command to resistor ladder |

`scaledRequestedTargetLocked()` in VC4.1 uses nearest-integer half-up rounding:

```cpp
return clampInt(((int)requestedPercent * potLimit * MAX_VOLUME + 5000)
                / 10000, MUTE, MAX_VOLUME);
```

The knob scales the **relay code**, not analogue voltage or dB. Code zero means hard mute. A positive percentage with a low ceiling can round to zero; multiple slider values can map to the same relay code. This is normal quantization. VC3 used a 25400 denominator with a raw Matter level and treated raw levels 0 and 1 as mute; do not reuse that formula for fan percentages. See Appendix D for both mappings.

| Home request | Pot limit | Target if active | GPIO |
|---:|---:|---:|---|
| 1% | 100% | 1 | `0x81` |
| 10% | 100% | 13 | `0xB1` |
| 25% | 100% | 32 | `0x05` |
| 50% | 100% | 64 | `0x03` |
| 75% | 100% | 95 | `0xFB` |
| 79% | 100% | 100 | `0x27` |
| 80% | 50% | 51 | `0xCD` |
| 100% | 50% | 64 | `0x03` |
| 100% | 100% | 127 | `0xFF` |
| 100% | 0% | 0 | `0x00` |
| Off / 0% | any | 0 | `0x00` |

`scaledRelayTargetLocked()` returns zero unless **all** of `controlsReady`, `matterOn`, `armed`, `potReady`, and `!onPending` are true. ADC motion never arms the device. The target is desired, not necessarily physically measured state.

| State variable | Purpose |
|---|---|
| `controlsReady` | Ignore physical control callbacks before boot synchronization |
| `matterOn`, `armed` | Desired enable and post-boot authorization |
| `potReady` | Valid stable ADC bucket obtained; cleared on repeated ADC failure |
| `onPending`, `onChangedAt` | Hold mute while On-related writes settle |
| `lastAppliedRelayLevel` | Last verified two-board code; -1 unknown |
| `lastWriteAttempt`, `writeAttempted` | Retry gating |
| `relaySequence` | Per-boot diagnostic attempt counter |
| `requestedPercent`, `savedPercent` | Retained request and last persisted nonzero percentage |
| `persistDirty`, `persistEnabled`, `percentChangedAt` | Debounced NVS write state |
| `fanStateDirty`, `fanSyncFailed`, `fanSyncAttemptAt` | Publication and retry state |
| `publishingFanState` | Own-write callback guard, protected by CHIP stack lock |

## 7. Potentiometer signal processing

The knob is a maximum-code control deliberately restricted to **eleven 10% buckets**, limiting relay wear and preventing chatter. It is not read as an analogue audio gain element. The fixed calibration is from the VC2 troubleshooting process and retained in VC3 and VC4.1. It is a practical approximation, not a measured full-range electrical calibration.

| Constant | Value / purpose |
|---|---|
| `kPotAdcMin`, `kPotAdcMax` | 0, 3296 (raw ADC counts) |
| `kPotReverseDirection` | false |
| `kPotMidpointFraction` | 0.85, approximate raw fraction at half rotation |
| `kPotHysteresis` | 0.015 of corrected rotation |
| `kPotFullScaleEnter`, `kPotFullScaleExit` | 0.990 / 0.980 of normalized ADC range |
| `kAdcSamples` | 9, median of time-spaced readings |
| `kStableBucketSamples` | 3 eligible successive observations |
| `kPotPollMs` | 100 ms delay after each pass, plus time for ADC samples and any I²C work |

`readPotMedian()` takes nine ADC readings (nominal 5 ms delay between samples, at least one RTOS tick), sorts them, and returns the middle sample and min/max span. It fails the observation if any ADC call fails. `adcToNormalizedFraction()` clamps `(raw - min)/(max - min)` to `[0,1]`, reversing it if configured. `adcToKnobFraction()` inverts a smooth exponential taper:

```text
x = normalized ADC fraction
midpoint = 0.85
k = 2 * ln(midpoint / (1 - midpoint))
span = 1 - exp(-k)
rotation = clamp(-ln(1 - x*span) / k, 0, 1)
bucket = round(rotation * 10)  // 0..10
potLimit = 10 * bucket
```

The inverse maps x≈0.85 to rotation≈0.5. Near-linear or invalid midpoint settings fall back to linear mapping. The endpoints are special: once normalized ADC reaches 0.990, a full-scale latch forces rotation to 1.0 until the ADC drops to 0.980 or lower. Raw 3296 is treated as full scale, and counts around 3280–3313 in the validation captures no longer cause the old 90↔100% chatter.

An ordinary bucket transition is eligible only after passing the previous bucket's half-step boundary plus/minus 1.5 percentage points of corrected rotation. Example: from 50% toward 60%, the nominal boundary is 55%, accepted eligibility begins at 56.5%; from 60% toward 50%, it begins at 53.5% or below. Three consecutive eligible observations of the same candidate are required. Once the knob is initialized, an eligible transition to bucket zero takes effect after a single valid median observation, favoring mute. A first sample still needs three consistent observations. No intermediate buckets are forced when the knob jumps directly to a different stable bucket.

The `PotentiometerTask` handles both bucket processing and the pending-On/retry/idle verification state machine. Three consecutive failed median observations invalidate `potReady`, reset the bucket initialization and full-scale latch, and request mute. Recovery needs stable valid readings. One or two failed observations retain the previous ceiling. A disconnected or electrically faulty pot that still returns a plausible valid ADC reading is not guaranteed to be detected. The ADC cannot arm or power On the system; it can resume the scaled target after recovery if the unit was already armed and On.

## 8. Startup, mute and state transitions

### Cold boot / ordinary RESET

1. `app_main()` initializes NVS and log levels. `app_driver_light_init()` creates mutexes, enables I²C and power, writes OLAT=0 then IODIR=0 on each expander and verifies `setVolume(0)` before Matter starts. Startup I²C failure is fatal (`ESP_ERROR_CHECK`).
2. Create root node and fan endpoint with mode Off, mode sequence 5, percent setting/current zero. Add Multi-Speed with SpeedMax=100 and speed setting/current zero.
3. Start Matter. Under CHIP stack lock, `app_driver_light_set_defaults()` explicitly publishes Off and zero public settings, then loads the private retained percentage, clears arming/pending, enables `controlsReady` and applies mute. No old VC3 CurrentLevel is migrated to the new NVS key.
4. Start ADC and BOOT tasks only after synchronization. A stable pot reading sets `potReady` but never arms. Stay muted even with full pot and saved 100%.

The design mitigates retained expander outputs after Feather-only reset but cannot guarantee silence before successful startup mute writes. An independently powered expander can retain its latch during MCU reboot. A firmware hard-mute command is not an independent hardware safety interlock.

### On / Off / percentage

```mermaid
stateDiagram-v2
    [*] --> BootMute
    BootMute --> Off: initialized, saved percent retained
    Off --> OnPending: nonzero percent or accepted On mode
    OnPending --> Active: settle elapsed, valid pot, nonzero target
    OnPending --> OnMuted: settle elapsed, zero target or pot not ready
    Active --> OnMuted: pot zero / rounded zero / ADC failure
    OnMuted --> Active: valid pot and nonzero target
    Active --> Off: mode Off or setting zero
    OnMuted --> Off: mode Off or setting zero
    OnPending --> Off: Off cancels settle
    Active --> Active: changed nonzero code, direct write
    Off --> Off: knob changes
```

`setFanRequestLocked()` accepts a positive percentage/speed as explicit On; mode-only On retains the requested percentage. From Off it sets `matterOn=armed=true`, starts the 300 ms settle timer and initially requests mute. While pending, a positive percentage/speed write restarts the timer (even if unchanged). `finishOnIfSettledLocked()` clears pending once the ADC task observes the elapsed time. Actual latency includes polling and I²C. An Off/zero request immediately clears enable, arming and pending without replacing the remembered nonzero request. Repeated requests to an already verified code do not rewrite relays. SDK-generated attribute sequencing may affect the final accepted request: verify actual Off/On restoration with Apple Home before treating it as exhaustively proven.

The physical pot at zero does not change FanMode or the slider. Raising it again while still On can restore nonzero output; ADC recovery can do the same. This is precisely why the owner initially heard no clicks on VC4.1 and why raising the knob resolved the issue.

### Last-volume persistence

VC4.1 uses application NVS namespace `vc4_fan`, key `last_percent`, as an unsigned 8-bit value. `loadFanPercent()` defaults to 25 if missing, invalid or unreadable. The last nonzero request is saved by `persistFanPercentIfDueLocked()` after at least 3000 ms of stability; failed saves log a warning and are retried after the interval. Zero is never stored. A reboot before the debounce/commit completes can restore the previous saved value. `app_driver_prepare_factory_reset()` disables persistence, requests mute, disables controls, and erases/commits this key before invoking SDK factory reset. Normal RESET does not intentionally clear the key.

### Hard mute is a physical routing choice

At code zero, all expander outputs go low and K16's two poles connect the PCB OUT signal legs to AGND rather than the attenuator output. At nonzero codes, K16 connects the two OUT legs to the last nodes of the ladder. The previous all-level GP0=1 behavior was incorrect for zero. The schematic and reported unpowered continuity support the intended contact routing; serial readback only confirms GP0 state, not the contacts themselves.

For ordinary nonzero changes, `setVolume()` writes the new GPIO byte directly with GP0 still high. **No deliberate intermediate zero command is inserted.** Physical relays have finite and unequal travel times and the two expanders are written sequentially, so direct writes do not guarantee simultaneous analogue switching or no momentary glitches. This is the intentional compromise chosen to avoid audible mute/unmute gaps and excess relay operations.

## 9. I²C implementation, synchronization and error handling

`mcp23008_write_register()` builds a standard I²C write: START, `(7bit_address<<1)|WRITE`, register byte, data byte, STOP. The API uses a 50 ms timeout per transaction, not a 50 ms total bound for a multi-register operation. `verifyExpander()` uses the SDK write/read helper with repeated register-pointer selection for each of these registers:

| Register | Address | Use |
|---|---|---|
| IODIR | `0x00` | `0x00` means all eight pins outputs; initialize and verify |
| GPIO | `0x09` | Write desired byte; read actual pin state |
| OLAT | `0x0A` | Preload zero before IODIR; read output latch during verification |

Startup writes OLAT=0 before IODIR=0 so output pins are not enabled with stale high latch values. For a target change, `setVolume()` holds `relayMutex`, writes GPIO to 0x20 and 0x21, then checks both devices independently even if a write failed. A verified success requires both writes OK and both devices returning `IODIR=0`, `GPIO=expected`, `OLAT=expected`. The first encountered error is returned; errors log the per-board write/verify result. No claim of physical coil or contact motion is made by `MATCH`.

`applyVolumeLocked()` runs with `controlMutex` held. It computes the gated desired target and compares to the last verified code. If different or unknown, it attempts a write; only success updates the cache. Failed attempts set the cache to `-1`. Periodic calls retry after approximately 1 s; explicit state changes or settling can bypass that retry interval for responsiveness. The two-board transaction is not atomic and a partial failure may leave channels at different physical levels until retry succeeds. In particular, an I²C failure cannot guarantee a successful hard mute. The fan callback returns `ESP_OK` after accepting valid desired state even if a hardware write fails; this avoids rolling back an Off request and preserves the desired state for retry. The Home UI can therefore say Off despite an unresolved hardware fault. Always investigate a logged I²C error.

The ADC task periodically reads back both expanders even when idle (every 30 s production or 5 s verbose). A failed check invalidates the cache and triggers a target rewrite on a later pass. It does **not** routinely cycle relays as a health check. If IODIR was lost after an expander reset, repeated GPIO writes alone may not restore IODIR; VC4.1 (like VC3) does not reinitialize the expander automatically in this error path. That is a documented recovery limitation, not a demonstrated field failure. Do not add untested bus recovery loops casually. Power-cycle/diagnose with the amplifier disabled if needed.

`controlMutex` serializes desired state, timing and cache; `relayMutex` serializes hardware transactions and attempt sequence. Runtime ordering is control mutex → relay mutex. The boot-only initialization sets the first relay state before any ADC task starts. The Matter stack lock is held during boot synchronization and runtime fan attribute publication. The ADC task calls `syncFanStateIfNeeded()` only after releasing `controlMutex`; publication uses CHIP lock → control mutex for snapshots, releases the control mutex before calling attribute APIs, and guards its own callbacks. Knob movement itself does not publish changes. Avoid acquiring locks in reverse order or calling CHIP attribute APIs under the control mutex. Normal writes are synchronous in the attribute callback / ADC task; timeouts can temporarily delay those tasks. There is no need for new writes on every ADC poll.

## 10. Source map and operational configuration

| Source / function | Responsibility |
|---|---|
| `main/app_main.cpp` | NVS initialization, fan and Multi-Speed endpoint creation, event callbacks, reset button and optional OTA/shell setup |
| `app_attribute_update_cb()` | PRE_UPDATE dispatch; do not duplicate physical work on POST_UPDATE |
| `publishFanAttribute()` / `publishFanState()` / `syncFanStateIfNeeded()` | Publish fan state under CHIP lock; guard own writes; retry failure |
| `app_event_cb()` | Commissioning/network/fabric events; if last fabric removed, may open a 300 s DNS-SD commissioning window without deleting Wi-Fi credentials |
| `boot_factory_reset_task()` | Debounced active-low BOOT release requests driver mute/key erase, then `esp_matter::factory_reset()` |
| `main/app_driver.cpp` | ADC, state, relay code, register I/O, readback and retry |
| `app_driver_light_init()` / `app_driver_light_set_defaults()` | Pre-Matter hardware mute; post-Matter retained percentage / safe Off synchronization |
| `app_driver_attribute_update()` / `setFanRequestLocked()` | Validate fan mode/setting writes and manage state |
| `loadFanPercent()` / `storeFanPercent()` / `persistFanPercentIfDueLocked()` | Application-owned last nonzero volume persistence |
| `app_driver_prepare_factory_reset()` | Request mute, disable controls/persistence and clear saved key |
| `scaledRequestedTargetLocked()` / `scaledRelayTargetLocked()` | Integer scaling and safety gates |
| `readPotMedian()` / `updatePotBucketLocked()` / `PotentiometerTask()` | ADC filtering, bucket state, settling, retry, idle diagnostics, persistence and fan sync |
| `nibbleShift()` / `relayByte()` / `setVolume()` | Wire encoding and verified two-board command |

### Build-time options

- `MAX_VOLUME 127` is a hardware code limit, never a percentage. `kPercentMax=100` is a separate control unit.
- `RELAY_TEST_MODE 0` is physical hardware mode. Set to 1 only to test Matter/ADC with relay boards disconnected. It bypasses I²C initialization, writes and readbacks; simulated success is not hardware evidence. Confirm `simulation=0` in the boot banner before validating a real unit.
- `VC_VERBOSE_DIAGNOSTICS 1` in **both** files is the actual VC4.1 archive default. For a future quiet production build, set both to 0 (unless overridden by a build definition); rebuild and smoke-test. No quiet VC4.1 archive is supplied by this documentation update. Verbose mode enables incoming fan attribute logs, state/ADC logs, successful detailed readbacks and more frequent idle verification.

Production retains a boot banner, startup/pot calibration notices, warnings/errors and one concise success line for each new verified relay write. It suppresses repetitive successful Matter logs for `esp_matter_attribute`, `esp_matter_command`, `chip[EM]`, `chip[ZCL]` and `esp_matter_core` by setting those tags to WARN; it does not globally silence the SDK. No periodic ADC telemetry in production. In verbose mode, periodic ADC and readbacks are nominally five seconds apart; in production, idle verification is nominally 30 seconds and silent on success. Those intervals are scheduling targets, not real-time guarantees.

### Log interpretation

```text
VolumeControl VC4.1: Matter Fan Multi-Speed, 0..127 ladder, boot Off, quiet verified writes; simulation=0
Fan Multi-Speed enabled: SpeedMax=100
Fan PRE_UPDATE attr=0x0002 value=100
RELAY #2 code=127/127 GPIO=0xFF 0x20=MATCH 0x21=MATCH Fan=100/100 pot=100% power=1
READBACK command addr=0x20 expected=0xFF IODIR=0x00 GPIO=0xFF OLAT=0xFF MATCH
```

These are illustrative source-derived messages, not a captured full-scale VC4.1 test. The banner identifies revision/mode (the word quiet is present even with verbose enabled). `Fan PRE_UPDATE` records the incoming attribute ID/value. `RELAY` reports the successful command sequence, physical code, GPIO byte, both expander results, retained percent, ceiling and desired power. `READBACK` is verbose-only on success. `POT_RAW` reports median ADC, min/max sample span, normalized fraction, taper-corrected rotation, current accepted bucket and pending/candidate state. `Fan request`, `Fan Off`, `Fan On settled`, `Pot initialized` and `Pot moved` explain why a target was evaluated; a reason line alone is not a physical write. `READBACK ... MISMATCH` or `failed` means digital state cannot be trusted; don't confuse an unrelated network warning with a relay error. `ADC=-1` in a state message means no fresh median value was supplied to that log call, not necessarily a failed ADC.

## 11. Build, flashing and commissioning

The observed working environment is Apple Silicon macOS, ESP-IDF v5.2.3, ESP-Matter v1.3, target ESP32-C6. Validation logs used the ESP-IDF `idf5.2_py3.12_env` Python environment. Earlier setup involved Python/Pigweed/dependency problems; do not gratuitously change working SDK/Python versions. The VC3 and VC4.1 drop-ins replace only `main/app_driver.cpp` and `main/app_main.cpp`, not the complete ESP-Matter project. `attribute::get()` in this v1.3 code takes `(cluster_handle, attribute_id)`, not three numeric IDs.

```bash
source ~/esp/esp-idf-v5.2.3/export.sh
source ~/esp/esp-matter-v1.3/export.sh
cd ~/VolumeControl
# Optional when installing the firmware, not needed for a docs-only update:
# unzip -o ~/Downloads/VolumeControl_VC4_1_fan_validation_drop_in.zip -d .
# Inspect the real source before building.
grep -nE 'define MAX_VOLUME|define RELAY_TEST_MODE|define VC_VERBOSE_DIAGNOSTICS' main/app_driver.cpp main/app_main.cpp
idf.py fullclean
idf.py build
strings build/light.bin | grep -E 'VolumeControl VC4.1|Justin Lewis|Relay Attenuator'
# With amplifier off; verify your actual serial port first.
ls /dev/cu.usb*
# Example port observed on 2026-11-30; replace if it changes.
idf.py -p /dev/cu.usbmodem101 app-flash
idf.py -p /dev/cu.usbmodem101 monitor 2>&1 | tee ~/Desktop/VolumeControl_VC4_1_validation.log
```

Exit monitor with Ctrl+]. Use `app-flash` for the existing compatible project/partition layout to preserve Matter NVS. Full builds/partition changes need their own migration review. Do not run `erase-flash` for routine firmware updates. If the monitor reports a checksum mismatch, confirm the selected serial port, successful flash and matching build before trusting symbolized backtraces. The build target may still be named `light.bin`; this is a project name, not evidence of the advertised Matter device type. The actual project version in the owner's CMakeLists.txt was `set(PROJECT_VER "1.0")` and `set(PROJECT_VER_NUMBER 1)`; boot logs showed app version 1.0. Keep the existing version unless intentionally releasing a new one. `CONFIG_DEVICE_SOFTWARE_VERSION_NUMBER=0` was observed in sdkconfig; this is a separate SDK setting and is not proof of the Basic Information cluster's effective version.

### Product identification

The owner's observed sdkconfig selected `CONFIG_EXAMPLE_DEVICE_INSTANCE_INFO_PROVIDER=y`, with both factory and custom device-info providers disabled. The example provider used `TEST_VENDOR` and `TEST_PRODUCT`. The chosen human-readable values are `Justin Lewis`, `Relay Attenuator` and firmware version `1.0`. Preserve the numeric vendor ID, product ID, attestation credentials and commissioning data; a descriptive string is not a new Matter certification or vendor allocation.

The local SDK header located by the owner was:

```text
~/esp/esp-matter-v1.3/connectedhomeip/connectedhomeip/src/include/platform/CHIPDeviceConfig.h
```

The previously proposed local procedure was to back up that header, replace the default string literals with the desired names, clean/build, and check `strings build/light.bin` for the two new names. This SDK-local modification is **outside the two application source files** and can affect other projects using the SDK. Prefer a project-scoped override/provider if supported and verified with the exact SDK revision. Binary string presence is necessary evidence for this approach but not sufficient to prove the effective Basic Information attributes. Verify those in the controller after flashing. The supplied files do not contain the owner's modified SDK or a final identification readback; do not claim the final strings have already been installed. Document any local SDK patch in version control if replicating this build.

### Pairing, reset and commissioning

The BOOT task polls GPIO9 every 20 ms, requires four stable samples (about 80 ms) for press and release, and arms only after an initial stable release so a button held at startup is not interpreted as a reset request. A subsequent debounced press/release calls `app_driver_prepare_factory_reset()` before `esp_matter::factory_reset()`. The task stops after the request. Normal hardware RESET reboots without intentionally clearing pairing. Removing the last fabric through Matter may open a new DNS-SD-only commissioning window while retaining Wi-Fi; that is distinct from a factory reset.

When switching VC3 light to VC4.1 fan (or back), or if the controller caches old fan features, clean recommissioning may be necessary. Routine same-type firmware updates do not automatically require it. If Home caches identification after a verified firmware update, first check actual Basic Information attributes if possible. For intentional clean recommissioning, switch the amplifier off, ensure the original setup code is available, remove the accessory from Apple Home, press/release BOOT while the running firmware is ready, and add it again once commissioning opens. A Matter factory reset clears pairing state and can affect Wi-Fi, saved fan percentage (returns to 25%), automations and other controllers; both fabrics appeared in the validation logs. Do not erase the entire flash or discard attestation/factory partition data. The button's end-to-end factory reset and the post-commissioning state have not been specifically demonstrated in the supplied VC4.1 excerpt. Do not press BOOT during normal operation unless intending to reset Matter.

## 12. Validation, troubleshooting and maintenance

### What has actually been checked

**Current VC4.1 — 2026-11-30:** The supplied log shows nine pairs of successful idle readbacks from about 7.8 s to 48.3 s, `IODIR=0x00`, `GPIO=0x00`, `OLAT=0x00` on both addresses. It also shows nine ADC observations with raw 0 or 1, `bucket=0%`; no nonzero command is shown. With zero ceiling, every requested percentage maps to hard mute. There were stale-session and mDNS/CASE discovery warnings, followed by a new CASE handshake progressing through Sigma3/status response. The owner subsequently confirmed that increasing the pot level restored operation and that everything is working. This supports normal user operation, not independent confirmation of every fan command, Siri/HVAC exclusion, reboot persistence or factory reset. No complete post-fix capture was supplied with that confirmation.

**Source comparison:** The VC4.1 archive was inspected against VC3; hardware I²C functions, relay-byte mapping, ADC calibration/filter functions and core safety gates are retained. `setVolume()` changes its successful log fields from raw Matter level to fan percent; `PotentiometerTask()` adds NVS persistence and fan synchronization. The adapter, startup configuration and input scaling are changed. The current validation build's two logging defaults are 1. No firmware is modified by this documentation update.

### Historical VC3 digital validation (retained baseline)

The prior reference records an independent parse of both supplied VC3 captures (build SHA prefix `5b5b0ba4b`, simulation=0) confirmed:

| Capture | Successful relay command lines | Matching detailed readbacks | Distinct nonzero codes |
|---|---:|---:|---:|
| Initial `VolumeControl_VC3_validation.log` | 103 | 284 | 94 |
| Follow-up `Pasted markdown(6).md` | 52 | 162 | 42 |
| Combined | 155 | 446 | 100 (union, not sum) |

All 155 logged commands match the bit encoding and expected active scaling/mute for the logged input state; all 446 readback records have matching GPIO/OLAT and zero IODIR. There are 310 command readbacks and 136 idle readbacks, with no logged app_driver errors in these captures. Both boots begin with code zero. The first capture reaches `127/0xFF`, then at about 195.48 s the knob reaches zero and command `#103` goes to `0/0x00` with Matter still `254/254` and power=1. Subsequent Home brightness changes do not cause another relay write at zero pot. The second capture restores a persisted raw level 203 (about 80%) while remaining Off at boot; On settles at code 102/`0x67`. The first capture also retained level 254 at boot. Across the two logs 66 periodic full-pot readings remain in bucket 100%, and two minimum-pot readings remain in bucket 0%. The full-pot chatter observed in the older firmware did not recur.

The 100 distinct nonzero codes are **not** equivalent to every Home percentage having been verified. Using nearest displayed-percent conversion of full-pot, active nonzero command lines, 96 distinct integer percentages appear; 1, 3, 5, 18 do not appear under this particular rounding convention. The missing nonzero hardware codes are 1, 4, 9, 14, 19, 23, 28, 33, 38, 43, 47, 52, 57, 62, 66, 71, 76, 81, 85, 90, 95, 100, 105, 109, 114, 119, 124. That is a coverage statement, not a failure. The complete table includes all theoretical codes. At the end of the VC3 testing phase the owner chose to finish after digital tests; do not misrepresent intermediate knob, full raw code sweep, exact analogue dB, long-duration listening or fault injection as measured passes.

These captures contain normal transient networking/session warnings; their subsequent successful commands demonstrate that networking worked in the recorded control session, not that all network warnings are harmless forever. Raw logs are not included in this document because they contain local machine paths, network information, Matter node/fabric/session identifiers and other device-specific details. If future audit evidence is committed, sanitize identifiers and credentials first.

### Historical design lessons

- VC3's dimmable-light representation worked well for volume but included the attenuator in general lighting commands. VC4 changes the endpoint to Fan; VC4.1 adds Multi-Speed after the unsupported SpeedMax warning. A native Matter speaker / Home Assistant bridge was considered but not implemented; the owner chose native Fan for now.
- Original firmware compatibility/startup experiments failed at `attenuator_init(0x20)` even after retries despite board power LEDs. Those experiments are not the current firmware. Later VC4.1 idle readbacks prove both expanders responded at the recorded time; the earlier failure's root cause was not established.
- When VC4.1 initially appeared unresponsive, the log showed `POT_RAW=0/1` and a zero bucket; increasing the knob restored operation per the owner. Do not bypass the zero-pot gate to address this symptom.
- Older firmware clamped raw Matter levels above 100 to 100 (saturated most of the Home slider). Correct approach: scale the full 254 range into relay codes. VC2 used only codes 0..100 and therefore topped out around −13.51 dB nominal. VC3 uses 0..127 without intermediate percent rounding; VC4.1 uses the same hardware range with direct fan percent input.
- Prior `nibbleShift(level) | 1` for all levels left K16 energized even at zero. The GP0 condition is essential.
- An older simulation build accidentally left hardware disabled; it appeared to work in software while no relay outputs changed. Always verify the boot banner.
- Older pot calibration near the full end-stop oscillated between 90 and 100% because ADC counts fluctuated. The current calibrated max, median, hysteresis, stable samples and full-scale latch solve distinct parts of that problem. Do not merely remove the quantization or filtering to make the knob feel faster.
- A persisted StartUpCurrentLevel of 64 once overrode the retained level at reboot (appeared as 25%). VC3 explicitly migrated those attributes. VC4.1 instead forces public fan Off and retains a private percentage.
- A transient level 1 from the Matter On sequence can otherwise cause unexpected mute or low-volume commands. Keep On settling and the distinction between requested state, desired target and verified output.
- Some small Home adjustments previously caused no click because rounded target codes were identical. That is a quantization effect; a click alone is not proof of correct attenuation. VC3's full range improves coverage at full pot. The owner rejected intermediate mute cycles between ordinary levels.

### Troubleshooting by symptom

| Symptom | First checks / interpretation |
|---|---|
| No sound, but Home shows On | Verify `simulation=0`, valid nonzero pot and requested level, `onPending` settled, nonzero relay command, GP0=1 and both boards matched. Then check actual relay supply, coils/contacts and audio connections. Digital state alone cannot prove audio path. |
| Home Off yet audio remains | Look for failed writes or mismatched readbacks, especially GP0 and IODIR; check whether a later valid Matter command re-enabled On. If unresolved, disconnect/disable amplifier and investigate hardware K16 routing. |
| Unwanted clicks at stationary knob | Enable verbose in both files; compare accepted buckets, ADC median/span, incoming commands and retries. Full scale should remain latched through small ADC excursions. |
| No click on slider movement | Compare incoming fan attribute, pot limit, target code and last verified code. Same target means no write by design. At zero pot every request stays muted; positive speed/percent explicitly turns the fan On, unlike a light level-only request. |
| Startup resets or I²C timeouts | External 5 V supply, address switches, SDA/SCL actual pin mapping, power-enable, pull-up voltage/level shifter, wiring and both expander connections. Startup fails fast if physical hardware absent; use intentional simulation mode only for disconnected testing. |
| One channel differs | Both boards should receive identical bytes. Check both addresses/readback, board power and ULN/relay/contact/resistor/connector path. Do not change stereo/leg mapping based on local variable names. |
| Home unexpectedly changes power/percentage | Inspect `Fan PRE_UPDATE` mode, speed and percent writes; a controller, automation or SDK-generated companion write may change requested state. Pot motion does not publish changes. |
| `Failed to get SpeedMax` / `0x86` | Verify VC4.1 banner, Multi-Speed enabled and SpeedMax=100; confirm correct flash and controller capabilities. |
| Unknown sessions / mDNS timeout | Check Wi-Fi and fresh CASE connection, look for actual `Fan PRE_UPDATE` lines. Register MATCH alone does not prove Home requests arrived. |
| Siri still includes device with lights | Confirm Apple Home shows a fan, not a cached light endpoint; review room/scene membership and recommission if migrating type. |
| Model/manufacturer unchanged | Check effective SDK provider and compiled binary/Basic Information, then consider cached Home metadata; do not unnecessarily erase flash. |

### Regression checklist for future modifications

With amplifier disabled for sweeps, capture boot and use verbose diagnostics. Check fan identification and continuous percentage control, Siri lighting exclusion, HVAC command isolation, Off/0% hard mute, positive percent/SpeedSetting and mode-only On behavior, previous-volume restoration (not an unintended 100%), reboot muted with saved request after waiting >3 s, full pot/code 127/0xFF, zero pot with Home On/100% (code 0), Off while moving knob, intermediate pot buckets, no writes at unchanged verified target, no chatter, and both readbacks. Compare against Appendix D. Exercise both Home and any additional Matter controller. If a quiet build is made by setting both logging defaults to 0, repeat representative smoke/listening tests. A full analogue/relay-contact validation is separate. A raw code sweep is not available through integer fan percentage alone and would require an isolated test harness. Never assume software mute succeeds during I²C failure.

For analogue verification, use a suitable low-voltage AC meter/audio analyser or balanced line interface. With amplifier disconnected, apply a fixed balanced line-level test signal and compare differential voltage between XLR pins 2/3 at input and output for each selected code, both channels; use the intended load or state the test load explicitly. Calculate gain with `20 log10(Vout/Vin)`. Do not use resistance mode on powered/signal-carrying circuits, and do not accidentally short signal legs with grounded probe equipment. An ordinary coarse-resolution AC meter may not resolve the low-level settings. Relay GPIO matches do not prove monotonic actual output, low distortion, noise, isolation, or contact life.

## 13. Source provenance and scope

The following are the current revision inputs and historical sources retained from the prior reference. The current update inspected the original Markdown and both firmware archives directly; prior schematic/BOM and VC3 log analyses are retained rather than re-measured. The repository code may evolve; compare the relevant functions before using this document as a contract for a later revision.

| Source | Scope |
|---|---|
| `SYSTEM_REFERENCE.md` (2026-11-29) | Original complete hardware/system reference, updated in place |
| `VolumeControl_VC4_1_fan_validation_drop_in.zip` | Current two-file fan firmware (verbose=1, simulation=0), directly inspected |
| Owner's VC4/VC4.1 log excerpts and 2026-11-30 confirmation | SpeedMax error, zero-pot readbacks, subsequent working operation reported |
| `VolumeControl_VC3_drop_in.zip` | Historical production `main/app_driver.cpp` and `main/app_main.cpp` (verbose=0, simulation=0) |
| `VolumeControl_VC3_validation_drop_in.zip` | Same files with verbose=1; independently compared against production |
| `Relayatt(PTH)-12(2).sch` | Original Eagle 6.6 XML schematic (connectivity reproduced in Appendix A) |
| `PCB_BOM_FINAL(1).xlsx` | Original PCBWay workbook (component data reproduced in Appendix B) |
| `VolumeControl_AI_handoff_2026-11-28(1).md` | Owner's hardware orientation and behavioral requirements; superseded where VC3 source differs |
| `VolumeControl_VC3_validation.log`, `Pasted markdown(6).md` | Actual two VC3 validation captures; not included in this document |
| Owner's configuration output | Example device-info provider, CMake project version and local SDK header path |

SHA-256 of the current inspected VC4.1 validation sources (not necessarily the final local Git working tree):

```text
c4f32309d15bd128c7d051dd746c04a4c54109d8ce2b29aab19b27ddc3113bee  main/app_driver.cpp
0218311e6e3e1e087ca088a778623cb80b0bfc0d7b2ef569bd38ec6739e6a794  main/app_main.cpp
```

This is a standalone Markdown reference. The embedded schematics, complete netlist, full component BOM, state tables and executable model require no separate documentation assets. The original editable Eagle CAD drawing and native Excel quotation workbook are not embedded as binary blobs; keep those originals separately if CAD editing or procurement provenance is required. This reference does not replace the firmware code or establish PCB routing, mechanical details, complete enclosure wiring, measured analogue performance or final local SDK changes. Those limitations are unchanged.

## Appendix A — complete schematic netlist

All named-net / part / gate / pin rows extracted from the original Eagle schematic. Relay contact nomenclature: `P` common, `O` NC, `S` NO; gate 1 coil, gates 2 and 3 contacts. Net names beginning `N$` are original Eagle identifiers. Supply-symbol rows are retained. The CSV below is both human-readable and the exact input for Appendix E.

<!-- BEGIN NETLIST -->
```csv
net,part,gate,pin
+5V,ADDR,1,4
+5V,ADDR,1,5
+5V,ADDR,1,6
+5V,C1,G$1,1
+5V,C2,G$1,1
+5V,I2C,A,3
+5V,IC1,G$1,VCC
+5V,IC2,G$1,10
+5V,K10,1,+
+5V,K11,1,+
+5V,K12,1,+
+5V,K13,1,+
+5V,K14,1,+
+5V,K15,1,+
+5V,K16,1,+
+5V,K9,1,+
+5V,R4,G$1,2
+5V,R5,G$1,2
+5V,R6,G$1,2
+5V,RLED,G$1,2
+5V,SUPPLY1,+5V,+5V
+5V,SUPPLY16,+5V,+5V
+5V,SUPPLY17,+5V,+5V
+5V,SUPPLY18,+5V,+5V
+5V,SUPPLY19,+5V,+5V
+5V,SUPPLY20,+5V,+5V
+5V,SUPPLY21,+5V,+5V
+5V,SUPPLY22,+5V,+5V
+5V,SUPPLY23,+5V,+5V
+5V,SUPPLY3,+5V,+5V
AGND,IN,A,2
AGND,JG,1,1
AGND,K16,2,O
AGND,K16,3,O
AGND,K9,2,O
AGND,K9,3,O
AGND,OUT,A,2
AGND,R12A,G$1,1
AGND,R12B,G$1,2
AGND,R15A,G$1,1
AGND,R15B,G$1,2
AGND,R18A,G$1,1
AGND,R18B,G$1,2
AGND,R21A,G$1,1
AGND,R21B,G$1,2
AGND,R6A,G$1,1
AGND,R6B,G$1,2
AGND,R9A,G$1,1
AGND,R9B,G$1,2
ATT_INL,IN,A,3
ATT_INL,K9,2,S
ATT_INL,R1A,G$1,1
ATT_INR,IN,A,1
ATT_INR,K9,3,S
ATT_INR,R1B,G$1,2
ATT_OUTL,K16,2,P
ATT_OUTL,OUT,A,1
ATT_OUTR,K16,3,P
ATT_OUTR,OUT,A,3
ATT_SCL,I2C,A,2
ATT_SCL,IC1,G$1,SDA
ATT_SCL,R6,G$1,1
ATT_SDA,I2C,A,1
ATT_SDA,IC1,G$1,SCL
ATT_SDA,R5,G$1,1
DGND,C1,G$1,2
DGND,C2,G$1,2
DGND,I2C,A,4
DGND,IC1,G$1,GND
DGND,IC2,G$1,9
DGND,JG,1,2
DGND,ON,G$1,C
DGND,R1,G$1,1
DGND,R2,G$1,1
DGND,R3,G$1,1
DGND,SUPPLY13,G$1,DGND
DGND,SUPPLY14,G$1,DGND
DGND,SUPPLY15,G$1,DGND
DGND,SUPPLY2,G$1,DGND
DGND,SUPPLY24,G$1,DGND
DGND,SUPPLY4,G$1,DGND
DGND,SUPPLY5,G$1,DGND
N$1,IC2,G$1,11
N$1,J8,1,1
N$10,ON,G$1,A
N$10,RLED,G$1,1
N$100,K14,2,O
N$100,R18A,G$1,2
N$101,K15,2,O
N$101,R21A,G$1,2
N$102,K15,3,O
N$102,R21B,G$1,1
N$103,K14,3,O
N$103,R18B,G$1,1
N$104,K13,3,O
N$104,R15B,G$1,1
N$105,J8,1,2
N$105,K16,1,-
N$106,J7,1,2
N$106,K15,1,-
N$107,K12,3,O
N$107,R12B,G$1,1
N$108,K11,3,O
N$108,R9B,G$1,1
N$109,K10,3,O
N$109,R6B,G$1,1
N$11,ADDR,1,1
N$11,IC1,G$1,A0
N$11,R1,G$1,2
N$114,K11,2,P
N$114,K12,2,S
N$114,R10A,G$1,2
N$114,R7A,G$1,1
N$115,K12,2,P
N$115,K13,2,S
N$115,R10A,G$1,1
N$115,R13A,G$1,2
N$116,K13,2,P
N$116,K14,2,S
N$116,R13A,G$1,1
N$116,R16A,G$1,2
N$117,K14,2,P
N$117,K15,2,S
N$117,R16SA,G$1,1
N$117,R19A,G$1,2
N$12,ADDR,1,3
N$12,IC1,G$1,A2
N$12,R3,G$1,2
N$120,K10,3,P
N$120,K11,3,S
N$120,R4B,G$1,1
N$120,R7B,G$1,2
N$121,K11,3,P
N$121,K12,3,S
N$121,R10B,G$1,2
N$121,R7B,G$1,1
N$122,K12,3,P
N$122,K13,3,S
N$122,R10B,G$1,1
N$122,R13B,G$1,2
N$123,K13,3,P
N$123,K14,3,S
N$123,R13B,G$1,1
N$123,R16B,G$1,2
N$13,ADDR,1,2
N$13,IC1,G$1,A1
N$13,R2,G$1,2
N$15,IC1,G$1,GP3
N$15,IC2,G$1,5
N$2,IC2,G$1,12
N$2,J7,1,1
N$3,IC2,G$1,13
N$3,J6,1,1
N$4,IC2,G$1,14
N$4,J5,1,1
N$40,R19B,G$1,1
N$40,R19SB,G$1,2
N$41,R19A,G$1,1
N$41,R19SA,G$1,2
N$42,J1,1,2
N$42,K9,1,-
N$43,J6,1,2
N$43,K14,1,-
N$45,J5,1,2
N$45,K13,1,-
N$47,J4,1,2
N$47,K12,1,-
N$48,J3,1,2
N$48,K11,1,-
N$49,J2,1,2
N$49,K10,1,-
N$5,IC2,G$1,15
N$5,J4,1,1
N$50,K15,3,P
N$50,K16,3,S
N$50,R19SB,G$1,1
N$52,K15,2,P
N$52,K16,2,S
N$52,R19SA,G$1,1
N$55,R16A,G$1,1
N$55,R16SA,G$1,2
N$56,IC1,G$1,GP7
N$56,IC2,G$1,1
N$57,R16B,G$1,1
N$57,R16SB,G$1,2
N$58,IC1,G$1,GP6
N$58,IC2,G$1,2
N$6,IC2,G$1,16
N$6,J3,1,1
N$61,K14,3,P
N$61,K15,3,S
N$61,R16SB,G$1,1
N$61,R19B,G$1,2
N$62,IC1,G$1,GP5
N$62,IC2,G$1,3
N$63,IC1,G$1,GP4
N$63,IC2,G$1,4
N$65,IC1,G$1,GP2
N$65,IC2,G$1,6
N$66,IC1,G$1,GP1
N$66,IC2,G$1,7
N$68,IC1,G$1,GP0
N$68,IC2,G$1,8
N$7,IC2,G$1,17
N$7,J2,1,1
N$75,K9,2,P
N$75,R2A,G$1,2
N$76,K10,2,S
N$76,R1A,G$1,2
N$76,R2A,G$1,1
N$76,R4A,G$1,2
N$77,K9,3,P
N$77,R2B,G$1,1
N$78,K10,2,O
N$78,R6A,G$1,2
N$8,IC2,G$1,18
N$8,J1,1,1
N$80,K10,2,P
N$80,K11,2,S
N$80,R4A,G$1,1
N$80,R7A,G$1,2
N$82,K10,3,S
N$82,R1B,G$1,1
N$82,R2B,G$1,2
N$82,R4B,G$1,2
N$9,IC1,G$1,/RST
N$9,R4,G$1,1
N$92,K11,2,O
N$92,R9A,G$1,2
N$96,K12,2,O
N$96,R12A,G$1,2
N$97,K13,2,O
N$97,R15A,G$1,2
```
<!-- END NETLIST -->

## Appendix B — complete component BOM

All 26 normalized BOM component groups, quantities per PCB, footprints, mounting and manufacturer part numbers. Quotation metadata is excluded. This block is the exact component input for Appendix E.

<!-- BEGIN BOM -->
```csv
Item,Designators,Qty per PCB,Manufacturer,Manufacturer part number,Footprint,Mounting,Notes
1,ADDR,1,Omron Electronics,A6E-3104-N,DIP03YL,thru-hole,DIL/CODE SWITCH
2,C1 C2,2,Vishay Beyschlag/Draloric/BC Components,K104Z15Y5VE5TL2,C025-025X050,thru-hole,CAPACITOR
3,I2C,1,JST Sales America Inc.,B4B-XH-A,1X04,thru-hole,4p header
4,IC1,1,Microchip Technology,MCP23008-E/SO,SO18W,SMD,MCP23008
5,IC2,1,UMW,ULN2803A,SO18L,SMD,Darlington Driver
6,IN OUT,2,JST Sales America Inc.,B3B-XH-A,1X03,thru-hole,3p header
7,J1 J2 J3 J4 J5 J6 J7 J8 JG,9,YAGEO,JPW-05-R-52-,12,thru-hole,Bridge
8,K9 K10 K11 K12 K13 K14 K15 K16,8,Omron Electronics,G6K-2P-DC5,G6K-2P DC5,thru-hole,Low Signal Relay
9,ON,1,Vishay Semiconductor,TLHA44R1S2,LED3MM,thru-hole,LED
10,R1 R2 R3 R4 R5 R6,6,Vishay Dale,CMF5510K000FHEB,0207/10,thru-hole,Resistor 1/2W
11,R1A R1B R21A R21B,4,Vishay Dale,CMF55768R00FHEB,0207/10,thru-hole,Resistor 1/2W
12,R2A R2B,2,Vishay Dale,CMF5513K000FHEB,0207/10,thru-hole,Resistor 1/2W
13,R4A R4B,2,Vishay Dale,CMF5590R900FHEB,0207/10,thru-hole,Resistor 1/2W
14,R6A R6B,2,Vishay Dale,CMF556K8100FHEB,0207/10,thru-hole,Resistor 1/2W
15,R7A R7B,2,Vishay Dale,CMF55200R00FHEB,0207/10,thru-hole,Resistor 1/2W
16,R9A,1,Vishay Dale,CMF553K7400FHEK,0207/10,thru-hole,Resistor 1/2W
17,R9B,1,Vishay Dale,CMF553K7400FHEB,0207/10,thru-hole,Resistor 1/2W
18,R10A R10B,2,Vishay Dale,CMF55442R00FHEB,0207/10,thru-hole,Resistor 1/2W
19,R12A R12B,2,Vishay Dale,CMF552K0000FHEB,0207/10,thru-hole,Resistor 1/2W
20,R13A R13B R19SA R19SB,4,Vishay Dale,CMF551K1000FHEB,0207/10,thru-hole,Resistor 1/2W
21,R15A R15B,2,Vishay Dale,CMF551K2100FHEB,0207/10,thru-hole,Resistor 1/2W
22,R16A R16B,2,Vishay Dale,CMF552K4300FHEB,0207/10,thru-hole,Resistor 1/2W
23,R16SA R16SB,2,Vishay Dale,CMF551K6200FHEB,0207/10,thru-hole,Resistor 1/2W
24,R18A R18B,2,Vishay Dale,CMF55909R00FHEB,0207/10,thru-hole,Resistor 1/2W
25,R19A R19B,2,Vishay Dale,CMF5528K000FHEB,0207/10,thru-hole,Resistor 1/2W
26,RLED,1,Vishay Dale,CMF55150R00FHEB,0207/10,thru-hole,Resistor 1/2W
```
<!-- END BOM -->

## Appendix C — complete hardware state table

Signed nominal differential gain (dB); more negative means more attenuation. `mute` is zero output in the ideal network. The three load columns assume the stated differential input impedance; `Step` compares adjacent nonzero codes in the unloaded model. `Observed` means the code appeared in the two VC3 relay-command captures, not that analogue gain was measured.

| Code | GPIO | Energized relays | Unloaded dB | 10k dB | 20k dB | 100k dB | Step dB | Observed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | 0x00 | — | mute | mute | mute | mute | — | True |
| 1 | 0x81 | K9 K16 | -62.943672 | -64.155733 | -63.570827 | -63.072778 | — | False |
| 2 | 0x41 | K10 K16 | -62.443457 | -63.655517 | -63.070612 | -62.572563 | 0.500215 | True |
| 3 | 0xC1 | K9 K10 K16 | -61.944907 | -63.156967 | -62.572062 | -62.074013 | 0.498550 | True |
| 4 | 0x21 | K11 K16 | -61.455350 | -62.667411 | -62.082505 | -61.584456 | 0.489557 | False |
| 5 | 0xA1 | K9 K11 K16 | -60.956800 | -62.168860 | -61.583955 | -61.085906 | 0.498550 | True |
| 6 | 0x61 | K10 K11 K16 | -60.458091 | -61.670151 | -61.085246 | -60.587197 | 0.498709 | True |
| 7 | 0xE1 | K9 K10 K11 K16 | -59.959541 | -61.171601 | -60.586696 | -60.088647 | 0.498550 | True |
| 8 | 0x11 | K12 K16 | -59.396356 | -60.608416 | -60.023511 | -59.525462 | 0.563185 | True |
| 9 | 0x91 | K9 K12 K16 | -58.897806 | -60.109866 | -59.524961 | -59.026912 | 0.498550 | False |
| 10 | 0x51 | K10 K12 K16 | -58.399559 | -59.611619 | -59.026714 | -58.528665 | 0.498247 | True |
| 11 | 0xD1 | K9 K10 K12 K16 | -57.901009 | -59.113069 | -58.528164 | -58.030115 | 0.498550 | True |
| 12 | 0x31 | K11 K12 K16 | -57.422632 | -58.634692 | -58.049787 | -57.551738 | 0.478377 | True |
| 13 | 0xB1 | K9 K11 K12 K16 | -56.924082 | -58.136142 | -57.551237 | -57.053188 | 0.498550 | True |
| 14 | 0x71 | K10 K11 K12 K16 | -56.428477 | -57.640538 | -57.055632 | -56.557583 | 0.495604 | False |
| 15 | 0xF1 | K9 K10 K11 K12 K16 | -55.929927 | -57.141988 | -56.557082 | -56.059033 | 0.498550 | True |
| 16 | 0x09 | K13 K16 | -55.420306 | -56.632367 | -56.047461 | -55.549412 | 0.509621 | True |
| 17 | 0x89 | K9 K13 K16 | -54.921756 | -56.133817 | -55.548911 | -55.050862 | 0.498550 | True |
| 18 | 0x49 | K10 K13 K16 | -54.422948 | -55.635008 | -55.050103 | -54.552054 | 0.498808 | True |
| 19 | 0xC9 | K9 K10 K13 K16 | -53.924398 | -55.136458 | -54.551553 | -54.053504 | 0.498550 | False |
| 20 | 0x29 | K11 K13 K16 | -53.442834 | -54.654895 | -54.069990 | -53.571940 | 0.481563 | True |
| 21 | 0xA9 | K9 K11 K13 K16 | -52.944284 | -54.156345 | -53.571439 | -53.073390 | 0.498550 | True |
| 22 | 0x69 | K10 K11 K13 K16 | -52.447796 | -53.659856 | -53.074951 | -52.576902 | 0.496489 | True |
| 23 | 0xE9 | K9 K10 K11 K13 K16 | -51.949246 | -53.161306 | -52.576401 | -52.078352 | 0.498550 | False |
| 24 | 0x19 | K12 K13 K16 | -51.375243 | -52.587304 | -52.002398 | -51.504349 | 0.574003 | True |
| 25 | 0x99 | K9 K12 K13 K16 | -50.876693 | -52.088753 | -51.503848 | -51.005799 | 0.498550 | True |
| 26 | 0x59 | K10 K12 K13 K16 | -50.382016 | -51.594077 | -51.009171 | -50.511122 | 0.494676 | True |
| 27 | 0xD9 | K9 K10 K12 K13 K16 | -49.883466 | -51.095527 | -50.510621 | -50.012572 | 0.498550 | True |
| 28 | 0x39 | K11 K12 K13 K16 | -49.425324 | -50.637385 | -50.052479 | -49.554430 | 0.458142 | False |
| 29 | 0xB9 | K9 K11 K12 K13 K16 | -48.926774 | -50.138835 | -49.553929 | -49.055880 | 0.498550 | True |
| 30 | 0x79 | K10 K11 K12 K13 K16 | -48.436777 | -49.648837 | -49.063932 | -48.565883 | 0.489997 | True |
| 31 | 0xF9 | K9 K10 K11 K12 K13 K16 | -47.938227 | -49.150287 | -48.565382 | -48.067333 | 0.498550 | True |
| 32 | 0x05 | K14 K16 | -47.502361 | -48.714389 | -48.129499 | -47.631463 | 0.435866 | True |
| 33 | 0x85 | K9 K14 K16 | -47.003810 | -48.215839 | -47.630949 | -47.132913 | 0.498550 | False |
| 34 | 0x45 | K10 K14 K16 | -46.503773 | -47.715801 | -47.130911 | -46.632875 | 0.500038 | True |
| 35 | 0xC5 | K9 K10 K14 K16 | -46.005223 | -47.217251 | -46.632361 | -46.134325 | 0.498550 | True |
| 36 | 0x25 | K11 K14 K16 | -45.516675 | -46.728703 | -46.143813 | -45.645778 | 0.488547 | True |
| 37 | 0xA5 | K9 K11 K14 K16 | -45.018125 | -46.230153 | -45.645263 | -45.147227 | 0.498550 | True |
| 38 | 0x65 | K10 K11 K14 K16 | -44.519697 | -45.731724 | -45.146834 | -44.648799 | 0.498429 | False |
| 39 | 0xE5 | K9 K10 K11 K14 K16 | -44.021146 | -45.233174 | -44.648284 | -44.150249 | 0.498550 | True |
| 40 | 0x15 | K12 K14 K16 | -43.456595 | -44.668624 | -44.083733 | -43.585698 | 0.564551 | True |
| 41 | 0x95 | K9 K12 K14 K16 | -42.958045 | -44.170074 | -43.585183 | -43.087148 | 0.498550 | True |
| 42 | 0x55 | K10 K12 K14 K16 | -42.460249 | -43.672278 | -43.087387 | -42.589351 | 0.497796 | True |
| 43 | 0xD5 | K9 K10 K12 K14 K16 | -41.961699 | -43.173727 | -42.588837 | -42.090801 | 0.498550 | False |
| 44 | 0x35 | K11 K12 K14 K16 | -41.485879 | -42.697906 | -42.113016 | -41.614982 | 0.475819 | True |
| 45 | 0xB5 | K9 K11 K12 K14 K16 | -40.987329 | -42.199356 | -41.614466 | -41.116432 | 0.498550 | True |
| 46 | 0x75 | K10 K11 K12 K14 K16 | -40.492435 | -41.704461 | -41.119571 | -40.621537 | 0.494895 | True |
| 47 | 0xF5 | K9 K10 K11 K12 K14 K16 | -39.993885 | -41.205911 | -40.621021 | -40.122987 | 0.498550 | False |
| 48 | 0x0D | K13 K14 K16 | -39.463186 | -40.675228 | -40.090332 | -39.592290 | 0.530698 | True |
| 49 | 0x8D | K9 K13 K14 K16 | -38.964636 | -40.176678 | -39.591781 | -39.093740 | 0.498550 | True |
| 50 | 0x4D | K10 K13 K14 K16 | -38.466956 | -39.678998 | -39.094101 | -38.596060 | 0.497680 | True |
| 51 | 0xCD | K9 K10 K13 K14 K16 | -37.968406 | -39.180447 | -38.595551 | -38.097510 | 0.498550 | True |
| 52 | 0x2D | K11 K13 K14 K16 | -37.493246 | -38.705282 | -38.120388 | -37.622349 | 0.475160 | False |
| 53 | 0xAD | K9 K11 K13 K14 K16 | -36.994696 | -38.206732 | -37.621838 | -37.123799 | 0.498550 | True |
| 54 | 0x6D | K10 K11 K13 K14 K16 | -36.499984 | -37.712019 | -37.127125 | -36.629087 | 0.494712 | True |
| 55 | 0xED | K9 K10 K11 K13 K14 K16 | -36.001434 | -37.213469 | -36.628575 | -36.130537 | 0.498550 | True |
| 56 | 0x1D | K12 K13 K14 K16 | -35.418767 | -36.630809 | -36.045912 | -35.547871 | 0.582667 | True |
| 57 | 0x9D | K9 K12 K13 K14 K16 | -34.920217 | -36.132259 | -35.547362 | -35.049321 | 0.498550 | False |
| 58 | 0x5D | K10 K12 K13 K14 K16 | -34.428402 | -35.640442 | -35.055546 | -34.557506 | 0.491815 | True |
| 59 | 0xDD | K9 K10 K12 K13 K14 K16 | -33.929852 | -35.141892 | -34.556996 | -34.058956 | 0.498550 | True |
| 60 | 0x3D | K11 K12 K13 K14 K16 | -33.487889 | -34.699916 | -34.115026 | -33.616991 | 0.441963 | True |
| 61 | 0xBD | K9 K11 K12 K13 K14 K16 | -32.989339 | -34.201366 | -33.616476 | -33.118441 | 0.498550 | True |
| 62 | 0x7D | K10 K11 K12 K13 K14 K16 | -32.503812 | -33.715836 | -33.130948 | -32.632914 | 0.485526 | False |
| 63 | 0xFD | K9 K10 K11 K12 K13 K14 K16 | -32.005262 | -33.217286 | -32.632398 | -32.134364 | 0.498550 | True |
| 64 | 0x03 | K15 K16 | -31.426003 | -32.660744 | -32.065296 | -31.557682 | 0.579259 | True |
| 65 | 0x83 | K9 K15 K16 | -30.927453 | -32.162194 | -31.566746 | -31.059132 | 0.498550 | True |
| 66 | 0x43 | K10 K15 K16 | -30.427239 | -31.661974 | -31.066529 | -30.558917 | 0.500214 | False |
| 67 | 0xC3 | K9 K10 K15 K16 | -29.928689 | -31.163424 | -30.567979 | -30.060367 | 0.498550 | True |
| 68 | 0x23 | K11 K15 K16 | -29.439138 | -30.673842 | -30.078411 | -29.570812 | 0.489551 | True |
| 69 | 0xA3 | K9 K11 K15 K16 | -28.940588 | -30.175292 | -29.579861 | -29.072262 | 0.498550 | True |
| 70 | 0x63 | K10 K11 K15 K16 | -28.441881 | -29.676576 | -29.081149 | -28.573554 | 0.498707 | True |
| 71 | 0xE3 | K9 K10 K11 K15 K16 | -27.943330 | -29.178026 | -28.582599 | -28.075004 | 0.498550 | False |
| 72 | 0x13 | K12 K15 K16 | -27.380138 | -28.614875 | -28.019428 | -27.511815 | 0.563193 | True |
| 73 | 0x93 | K9 K12 K15 K16 | -26.881587 | -28.116325 | -27.520878 | -27.013265 | 0.498550 | True |
| 74 | 0x53 | K10 K12 K15 K16 | -26.383343 | -27.618067 | -27.022627 | -26.515019 | 0.498244 | True |
| 75 | 0xD3 | K9 K10 K12 K15 K16 | -25.884793 | -27.119517 | -26.524076 | -26.016469 | 0.498550 | True |
| 76 | 0x33 | K11 K12 K15 K16 | -25.406431 | -26.641076 | -26.045672 | -25.538098 | 0.478362 | False |
| 77 | 0xB3 | K9 K11 K12 K15 K16 | -24.907881 | -26.142526 | -25.547122 | -25.039548 | 0.498550 | True |
| 78 | 0x73 | K10 K11 K12 K15 K16 | -24.412281 | -25.646904 | -25.051510 | -24.543945 | 0.495600 | True |
| 79 | 0xF3 | K9 K10 K11 K12 K15 K16 | -23.913730 | -25.148354 | -24.552960 | -24.045395 | 0.498550 | True |
| 80 | 0x0B | K13 K15 K16 | -23.403987 | -24.639259 | -24.043564 | -23.535726 | 0.509743 | True |
| 81 | 0x8B | K9 K13 K15 K16 | -22.905437 | -24.140709 | -23.545014 | -23.037176 | 0.498550 | False |
| 82 | 0x4B | K10 K13 K15 K16 | -22.406636 | -23.641872 | -23.046194 | -22.538370 | 0.498802 | True |
| 83 | 0xCB | K9 K10 K13 K15 K16 | -21.908085 | -23.143322 | -22.547643 | -22.039820 | 0.498550 | True |
| 84 | 0x2B | K11 K13 K15 K16 | -21.426559 | -22.661599 | -22.066012 | -21.558271 | 0.481526 | True |
| 85 | 0xAB | K9 K11 K13 K15 K16 | -20.928009 | -22.163049 | -21.567462 | -21.059721 | 0.498550 | False |
| 86 | 0x6B | K10 K11 K13 K15 K16 | -20.431531 | -21.666516 | -21.070954 | -20.563237 | 0.496478 | True |
| 87 | 0xEB | K9 K10 K11 K13 K15 K16 | -19.932981 | -21.167966 | -20.572404 | -20.064687 | 0.498550 | True |
| 88 | 0x1B | K12 K13 K15 K16 | -19.358928 | -20.594179 | -19.998494 | -19.490664 | 0.574053 | True |
| 89 | 0x9B | K9 K12 K13 K15 K16 | -18.860378 | -20.095629 | -19.499944 | -18.992114 | 0.498550 | True |
| 90 | 0x5B | K10 K12 K13 K15 K16 | -18.365718 | -19.600881 | -19.005237 | -18.497444 | 0.494660 | False |
| 91 | 0xDB | K9 K10 K12 K13 K15 K16 | -17.867168 | -19.102331 | -18.506687 | -17.998894 | 0.498550 | True |
| 92 | 0x3B | K11 K12 K13 K15 K16 | -17.409119 | -18.643786 | -18.048372 | -17.540789 | 0.458048 | True |
| 93 | 0xBB | K9 K11 K12 K13 K15 K16 | -16.910569 | -18.145236 | -17.549822 | -17.042239 | 0.498550 | True |
| 94 | 0x7B | K10 K11 K12 K13 K15 K16 | -16.420598 | -17.655126 | -17.059777 | -16.552252 | 0.489971 | True |
| 95 | 0xFB | K9 K10 K11 K12 K13 K15 K16 | -15.922048 | -17.156576 | -16.561227 | -16.053702 | 0.498550 | False |
| 96 | 0x07 | K14 K15 K16 | -15.495533 | -16.680247 | -16.108073 | -15.621545 | 0.426515 | True |
| 97 | 0x87 | K9 K14 K15 K16 | -14.996983 | -16.181697 | -15.609523 | -15.122995 | 0.498550 | True |
| 98 | 0x47 | K10 K14 K15 K16 | -14.496985 | -15.681485 | -15.109411 | -14.622973 | 0.499997 | True |
| 99 | 0xC7 | K9 K10 K14 K15 K16 | -13.998435 | -15.182934 | -14.610860 | -14.124423 | 0.498550 | True |
| 100 | 0x27 | K11 K14 K15 K16 | -13.510117 | -14.693393 | -14.121889 | -13.635967 | 0.488318 | False |
| 101 | 0xA7 | K9 K11 K14 K15 K16 | -13.011567 | -14.194842 | -13.623339 | -13.137417 | 0.498550 | True |
| 102 | 0x67 | K10 K11 K14 K15 K16 | -12.513202 | -13.696137 | -13.124792 | -12.639014 | 0.498365 | True |
| 103 | 0xE7 | K9 K10 K11 K14 K15 K16 | -12.014652 | -13.197587 | -12.626242 | -12.140463 | 0.498550 | True |
| 104 | 0x17 | K12 K14 K15 K16 | -11.449790 | -12.634382 | -12.062265 | -11.575789 | 0.564861 | True |
| 105 | 0x97 | K9 K12 K14 K15 K16 | -10.951240 | -12.135832 | -11.563715 | -11.077239 | 0.498550 | False |
| 106 | 0x57 | K10 K12 K14 K15 K16 | -10.453547 | -11.637592 | -11.065729 | -10.579484 | 0.497694 | True |
| 107 | 0xD7 | K9 K10 K12 K14 K15 K16 | -9.954996 | -11.139042 | -10.567179 | -10.080933 | 0.498550 | True |
| 108 | 0x37 | K11 K12 K14 K15 K16 | -9.479758 | -10.660702 | -10.090285 | -9.605344 | 0.475239 | True |
| 109 | 0xB7 | K9 K11 K12 K14 K15 K16 | -8.981207 | -10.162152 | -9.591735 | -9.106794 | 0.498550 | False |
| 110 | 0x77 | K10 K11 K12 K14 K15 K16 | -8.486474 | -9.666558 | -9.096542 | -8.611964 | 0.494734 | True |
| 111 | 0xF7 | K9 K10 K11 K12 K14 K15 K16 | -7.987924 | -9.168008 | -8.597992 | -8.113413 | 0.498550 | True |
| 112 | 0x0F | K13 K14 K15 K16 | -7.452435 | -8.658081 | -8.076160 | -7.580814 | 0.535489 | True |
| 113 | 0x8F | K9 K13 K14 K15 K16 | -6.953884 | -8.159531 | -7.577610 | -7.082264 | 0.498550 | True |
| 114 | 0x4F | K10 K13 K14 K15 K16 | -6.456461 | -7.660739 | -7.079455 | -6.584686 | 0.497423 | False |
| 115 | 0xCF | K9 K10 K13 K14 K15 K16 | -5.957911 | -7.162189 | -6.580904 | -6.086136 | 0.498550 | True |
| 116 | 0x2F | K11 K13 K14 K15 K16 | -5.484208 | -6.680718 | -6.103050 | -5.611554 | 0.473704 | True |
| 117 | 0xAF | K9 K11 K13 K14 K15 K16 | -4.985657 | -6.182168 | -5.604499 | -5.113003 | 0.498550 | True |
| 118 | 0x6F | K10 K11 K13 K14 K15 K16 | -4.491350 | -5.685705 | -5.109040 | -4.618452 | 0.494308 | True |
| 119 | 0xEF | K9 K10 K11 K13 K14 K15 K16 | -3.992800 | -5.187155 | -4.610490 | -4.119902 | 0.498550 | False |
| 120 | 0x1F | K12 K13 K14 K15 K16 | -3.408162 | -4.613027 | -4.031469 | -3.536453 | 0.584637 | True |
| 121 | 0x9F | K9 K12 K13 K14 K15 K16 | -2.909612 | -4.114477 | -3.532919 | -3.037903 | 0.498550 | True |
| 122 | 0x5F | K10 K12 K13 K14 K15 K16 | -2.418449 | -3.619842 | -3.039900 | -2.546347 | 0.491163 | True |
| 123 | 0xDF | K9 K10 K12 K13 K14 K15 K16 | -1.919898 | -3.121292 | -2.541350 | -2.047797 | 0.498550 | True |
| 124 | 0x3F | K11 K12 K13 K14 K15 K16 | -1.481612 | -2.663385 | -2.092581 | -1.607292 | 0.438286 | False |
| 125 | 0xBF | K9 K11 K12 K13 K14 K15 K16 | -0.983062 | -2.164835 | -1.594031 | -1.108742 | 0.498550 | True |
| 126 | 0x7F | K10 K11 K12 K13 K14 K15 K16 | -0.498550 | -1.674902 | -1.106626 | -0.623618 | 0.484512 | True |
| 127 | 0xFF | K9 K10 K11 K12 K13 K14 K15 K16 | 0.000000 | -1.176352 | -0.608075 | -0.125068 | 0.498550 | True |

## Appendix D — Home percentage mapping

VC4.1 at full pot with active/armed/settled state: `code=(percent*127+50)/100` using integer division; 0 is Off/hard mute. Fan SpeedSetting uses the same mapping because SpeedMax=100. Historical VC3 columns use nearest raw Matter level and the original scaling. The separate readiness and power gates still apply. Gain is from Appendix C, not a measured value.

| Home % | VC4.1 code | GPIO | Unloaded dB | VC3 raw (historical) | VC3 code (historical) |
| --- | --- | --- | --- | --- | --- |
| 0 | 0 | 0x00 | mute | 0 | 0 |
| 1 | 1 | 0x81 | -62.943672 | 3 | 2 |
| 2 | 3 | 0xC1 | -61.944907 | 5 | 3 |
| 3 | 4 | 0x21 | -61.455350 | 8 | 4 |
| 4 | 5 | 0xA1 | -60.956800 | 10 | 5 |
| 5 | 6 | 0x61 | -60.458091 | 13 | 7 |
| 6 | 8 | 0x11 | -59.396356 | 15 | 8 |
| 7 | 9 | 0x91 | -58.897806 | 18 | 9 |
| 8 | 10 | 0x51 | -58.399559 | 20 | 10 |
| 9 | 11 | 0xD1 | -57.901009 | 23 | 12 |
| 10 | 13 | 0xB1 | -56.924082 | 25 | 13 |
| 11 | 14 | 0x71 | -56.428477 | 28 | 14 |
| 12 | 15 | 0xF1 | -55.929927 | 30 | 15 |
| 13 | 17 | 0x89 | -54.921756 | 33 | 17 |
| 14 | 18 | 0x49 | -54.422948 | 36 | 18 |
| 15 | 19 | 0xC9 | -53.924398 | 38 | 19 |
| 16 | 20 | 0x29 | -53.442834 | 41 | 21 |
| 17 | 22 | 0x69 | -52.447796 | 43 | 22 |
| 18 | 23 | 0xE9 | -51.949246 | 46 | 23 |
| 19 | 24 | 0x19 | -51.375243 | 48 | 24 |
| 20 | 25 | 0x99 | -50.876693 | 51 | 26 |
| 21 | 27 | 0xD9 | -49.883466 | 53 | 27 |
| 22 | 28 | 0x39 | -49.425324 | 56 | 28 |
| 23 | 29 | 0xB9 | -48.926774 | 58 | 29 |
| 24 | 30 | 0x79 | -48.436777 | 61 | 31 |
| 25 | 32 | 0x05 | -47.502361 | 64 | 32 |
| 26 | 33 | 0x85 | -47.003810 | 66 | 33 |
| 27 | 34 | 0x45 | -46.503773 | 69 | 35 |
| 28 | 36 | 0x25 | -45.516675 | 71 | 36 |
| 29 | 37 | 0xA5 | -45.018125 | 74 | 37 |
| 30 | 38 | 0x65 | -44.519697 | 76 | 38 |
| 31 | 39 | 0xE5 | -44.021146 | 79 | 40 |
| 32 | 41 | 0x95 | -42.958045 | 81 | 41 |
| 33 | 42 | 0x55 | -42.460249 | 84 | 42 |
| 34 | 43 | 0xD5 | -41.961699 | 86 | 43 |
| 35 | 44 | 0x35 | -41.485879 | 89 | 45 |
| 36 | 46 | 0x75 | -40.492435 | 91 | 46 |
| 37 | 47 | 0xF5 | -39.993885 | 94 | 47 |
| 38 | 48 | 0x0D | -39.463186 | 97 | 49 |
| 39 | 50 | 0x4D | -38.466956 | 99 | 50 |
| 40 | 51 | 0xCD | -37.968406 | 102 | 51 |
| 41 | 52 | 0x2D | -37.493246 | 104 | 52 |
| 42 | 53 | 0xAD | -36.994696 | 107 | 54 |
| 43 | 55 | 0xED | -36.001434 | 109 | 55 |
| 44 | 56 | 0x1D | -35.418767 | 112 | 56 |
| 45 | 57 | 0x9D | -34.920217 | 114 | 57 |
| 46 | 58 | 0x5D | -34.428402 | 117 | 59 |
| 47 | 60 | 0x3D | -33.487889 | 119 | 60 |
| 48 | 61 | 0xBD | -32.989339 | 122 | 61 |
| 49 | 62 | 0x7D | -32.503812 | 124 | 62 |
| 50 | 64 | 0x03 | -31.426003 | 127 | 64 |
| 51 | 65 | 0x83 | -30.927453 | 130 | 65 |
| 52 | 66 | 0x43 | -30.427239 | 132 | 66 |
| 53 | 67 | 0xC3 | -29.928689 | 135 | 68 |
| 54 | 69 | 0xA3 | -28.940588 | 137 | 69 |
| 55 | 70 | 0x63 | -28.441881 | 140 | 70 |
| 56 | 71 | 0xE3 | -27.943330 | 142 | 71 |
| 57 | 72 | 0x13 | -27.380138 | 145 | 73 |
| 58 | 74 | 0x53 | -26.383343 | 147 | 74 |
| 59 | 75 | 0xD3 | -25.884793 | 150 | 75 |
| 60 | 76 | 0x33 | -25.406431 | 152 | 76 |
| 61 | 77 | 0xB3 | -24.907881 | 155 | 78 |
| 62 | 79 | 0xF3 | -23.913730 | 157 | 79 |
| 63 | 80 | 0x0B | -23.403987 | 160 | 80 |
| 64 | 81 | 0x8B | -22.905437 | 163 | 82 |
| 65 | 83 | 0xCB | -21.908085 | 165 | 83 |
| 66 | 84 | 0x2B | -21.426559 | 168 | 84 |
| 67 | 85 | 0xAB | -20.928009 | 170 | 85 |
| 68 | 86 | 0x6B | -20.431531 | 173 | 87 |
| 69 | 88 | 0x1B | -19.358928 | 175 | 88 |
| 70 | 89 | 0x9B | -18.860378 | 178 | 89 |
| 71 | 90 | 0x5B | -18.365718 | 180 | 90 |
| 72 | 91 | 0xDB | -17.867168 | 183 | 92 |
| 73 | 93 | 0xBB | -16.910569 | 185 | 93 |
| 74 | 94 | 0x7B | -16.420598 | 188 | 94 |
| 75 | 95 | 0xFB | -15.922048 | 191 | 96 |
| 76 | 97 | 0x87 | -14.996983 | 193 | 97 |
| 77 | 98 | 0x47 | -14.496985 | 196 | 98 |
| 78 | 99 | 0xC7 | -13.998435 | 198 | 99 |
| 79 | 100 | 0x27 | -13.510117 | 201 | 101 |
| 80 | 102 | 0x67 | -12.513202 | 203 | 102 |
| 81 | 103 | 0xE7 | -12.014652 | 206 | 103 |
| 82 | 104 | 0x17 | -11.449790 | 208 | 104 |
| 83 | 105 | 0x97 | -10.951240 | 211 | 106 |
| 84 | 107 | 0xD7 | -9.954996 | 213 | 107 |
| 85 | 108 | 0x37 | -9.479758 | 216 | 108 |
| 86 | 109 | 0xB7 | -8.981207 | 218 | 109 |
| 87 | 110 | 0x77 | -8.486474 | 221 | 111 |
| 88 | 112 | 0x0F | -7.452435 | 224 | 112 |
| 89 | 113 | 0x8F | -6.953884 | 226 | 113 |
| 90 | 114 | 0x4F | -6.456461 | 229 | 115 |
| 91 | 116 | 0x2F | -5.484208 | 231 | 116 |
| 92 | 117 | 0xAF | -4.985657 | 234 | 117 |
| 93 | 118 | 0x6F | -4.491350 | 236 | 118 |
| 94 | 119 | 0xEF | -3.992800 | 239 | 120 |
| 95 | 121 | 0x9F | -2.909612 | 241 | 121 |
| 96 | 122 | 0x5F | -2.418449 | 244 | 122 |
| 97 | 123 | 0xDF | -1.919898 | 246 | 123 |
| 98 | 124 | 0x3F | -1.481612 | 249 | 125 |
| 99 | 126 | 0x7F | -0.498550 | 251 | 126 |
| 100 | 127 | 0xFF | 0.000000 | 254 | 127 |

## Appendix E — reproducible resistor network model

Requires Python 3 and NumPy. The model consumes the two CSV blocks embedded in this file (no separate input files). From the repository root, run the following command to execute the embedded Python directly and optionally redirect its CSV output. As with any code copied from documentation, review it before executing.

```bash
python3 - SYSTEM_REFERENCE.md <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
source = p.read_text(encoding='utf-8').split('<!-- BEGIN MODEL -->\n```python\n', 1)[1].split('\n```\n<!-- END MODEL -->', 1)[0]
exec(compile(source, str(p) + ':model', 'exec'), {'__name__': '__main__'})
PY
```

The program prints all 128 calculated states and the monotonicity summary. The observed-in-logs column is historical evidence in Appendix C and is intentionally not generated by the nominal circuit model.

<!-- BEGIN MODEL -->
```python
#!/usr/bin/env python3
"""Nominal differential gain model; inputs embedded in SYSTEM_REFERENCE.md.
Requires Python 3 and NumPy. Writes CSV to stdout and summary to stderr.
Accepts the path to the Markdown reference as its first argument.
"""
import csv
import math
from pathlib import Path
import re
import sys
import io

import numpy as np

REFERENCE = Path(sys.argv[1] if len(sys.argv) > 1 else 'SYSTEM_REFERENCE.md')

def embedded_csv(key):
    text = REFERENCE.read_text(encoding='utf-8')
    begin = '<!-- BEGIN ' + key + ' -->\n```csv\n'
    end = '\n```\n<!-- END ' + key + ' -->'
    return io.StringIO(text.split(begin, 1)[1].split(end, 1)[0])

def read_inputs():
    nets = {(row['part'], row['gate'], row['pin']): row['net']
            for row in csv.DictReader(embedded_csv('NETLIST'))}
    resistors = {}
    with embedded_csv('BOM') as f:
        for row in csv.DictReader(f):
            mpn = row['Manufacturer part number']
            if not mpn.startswith('CMF55'):
                continue
            match = re.fullmatch(r'(\d+)([RK])(\d+)', mpn[5:11])
            if not match:
                raise ValueError(f'Cannot decode resistor: {mpn}')
            value = float(f'{match[1]}.{match[3]}') * (1000 if match[2] == 'K' else 1)
            for part in row['Designators'].split():
                if part.endswith(('A', 'B')):
                    resistors[part] = value
    return nets, resistors

NET, R = read_inputs()

def gpio(code):
    if not 0 <= code <= 127:
        raise ValueError('Code must be 0..127')
    return int(f'{code:08b}'[::-1], 2) | int(code > 0)

def solve(code, load=None):
    """1 V differential ideal source, ideal relay contacts, optional differential load in ohms."""
    if load is not None and load <= 0:
        raise ValueError('Load must be positive')
    byte = gpio(code)
    parent = {n: n for n in set(NET.values())}
    def root(n):
        while parent[n] != n:
            n = parent[n]
        return n
    def join(a, b):
        parent[root(a)] = root(b)
    # O is normally closed, S normally open, P common. Gate 2/3 are the two poles.
    for k in range(9, 17):
        contact = 'S' if byte & (1 << (16-k)) else 'O'
        for gate in ('2', '3'):
            join(NET[f'K{k}', gate, 'P'], NET[f'K{k}', gate, contact])
    fixed = {root('AGND'): 0., root('ATT_INL'): .5, root('ATT_INR'): -.5}
    edges = [(root(NET[p,'G$1','1']), root(NET[p,'G$1','2']), r) for p,r in R.items()]
    out_hot, out_cold = root('ATT_OUTL'), root('ATT_OUTR')
    if load is not None:
        edges.append((out_hot, out_cold, load))
    nodes = sorted({x for a,b,_ in edges for x in (a,b)} - fixed.keys())
    ix = {n:i for i,n in enumerate(nodes)}
    matrix = np.zeros((len(nodes),len(nodes)))
    rhs = np.zeros(len(nodes))
    for a,b,r in edges:
        if a == b:
            continue
        for x,z in ((a,b),(b,a)):
            if x not in ix:
                continue
            matrix[ix[x],ix[x]] += 1/r
            if z in ix:
                matrix[ix[x],ix[z]] -= 1/r
            else:
                rhs[ix[x]] += fixed[z]/r
    volt = dict(fixed)
    volt.update(zip(nodes, np.linalg.solve(matrix,rhs)))
    return volt[out_hot] - volt[out_cold]

def gain(code, load=None):
    v = abs(solve(code,load))
    return 20*math.log10(v) if v else None

def main():
    w = csv.writer(sys.stdout)
    w.writerow(['code','gpio_hex','energized_relays','nominal_dB_unloaded','nominal_dB_10k_differential','nominal_dB_20k_differential','nominal_dB_100k_differential','step_dB_unloaded'])
    prev = None
    steps = []
    assert solve(0) == 0
    for code in range(128):
        db = gain(code)
        step = db-prev if db is not None and prev is not None else None
        if step is not None:
            steps.append(step)
        fmt = lambda v: 'mute' if v is None else f'{v:.6f}'
        w.writerow([code,f'0x{gpio(code):02X}', ' '.join(f'K{k}' for k in range(9,17) if gpio(code)&(1<<(16-k))), *(fmt(gain(code,l)) for l in (None,10000,20000,100000)), '' if step is None else f'{step:.6f}'])
        prev = db
    print(f'{sum(s>0 for s in steps)}/{len(steps)} increasing transitions; {min(steps):.6f}..{max(steps):.6f} dB',file=sys.stderr)

if __name__ == '__main__':
    main()
```
<!-- END MODEL -->
