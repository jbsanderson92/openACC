# openACC — 2003–2006 Saab 9-3 (9440) Automatic Climate Control Protocol & Specification

[![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

Open-source, clean-room technical specification for the **Automatic Climate Control (ACC)** module on the **2003–2006 Saab 9-3 (9440)** (`SW Rev. 12758248 CA`, Valeo `VALEO04`, Freescale `MC9S12DG128`), documented from bench diagnostics and observable I-Bus telemetry. Defines ACC's 7 I-Bus transmit frames, 29 receive handles, A/C compressor & cooling-fan request flags (`0x400`), and the complete 63-entry GMLAN `0xAE` (`DeviceControl`) CPID table for commanding blower fan voltage and stepper dampers over I-Bus.

> [!CAUTION]
> **Safety & Hardware Note:** This specification is provided "as is" without warranty of any kind; use at your own risk. Unplugging the ACC opens the I-Bus pass-through loop (`Pin 29 ↔ Pin 28`), and GMLAN `0xAE` (`DeviceControl`) commands override automatic cabin temperature and windshield defrost regulation. Always release active overrides (`CPID 0x00`) or halt `0x3E` keep-alives so the ACC returns to `AUTO` operation.

---

## Table of Contents

- [1. System Architecture & Node Identity](#1-system-architecture--node-identity)
- [2. MCU Architecture & Memory Map (`12758248 CA`)](#2-mcu-architecture--memory-map-12758248-ca)
- [3. CAN Protocol Specification (TX & RX Matrices)](#3-can-protocol-specification-tx--rx-matrices)
  - [3.1 Transmit Matrix — ACC → I-Bus (`0x7940D`, 7 Handles)](#31-transmit-matrix--acc--i-bus-0x7940d-7-handles)
  - [3.2 Receive Matrix — I-Bus → ACC (`0x79486`, 29 Handles)](#32-receive-matrix--i-bus--acc-0x79486-29-handles)
- [4. Bit-Level Frame & Signal Definitions](#4-bit-level-frame--signal-definitions)
  - [4.1 `0x400` — A/C Compressor & Cooling Fan Request (`DLC = 3`)](#41-0x400--ac-compressor--cooling-fan-request-dlc--3)
  - [4.2 `0x575` — Node-Alive & Mode Status (`DLC = 1`)](#42-0x575--node-alive--mode-status-dlc--1)
- [5. Remote Climate Control Over I-Bus (GMLAN `0xAE`)](#5-remote-climate-control-over-i-bus-gmlan-0xae)
  - [5.1 Session & Keep-Alive Protocol (`0x245` → `0x645`)](#51-session--keep-alive-protocol-0x245--0x645)
  - [5.2 Decoded CPID Control Table (`0x3BDE0` / `0x3BEDB`)](#52-decoded-cpid-control-table-0x3bde0--0x3bedb)
  - [5.3 Ready-to-Send I-Bus Hex Command Examples](#53-ready-to-send-i-bus-hex-command-examples)
  - [5.4 Behavioral & Power State Matrix](#54-behavioral--power-state-matrix)
- [6. Platform-Agnostic C99 Reference Implementation](#6-platform-agnostic-c99-reference-implementation)
- [7. Saab 9-3 (9440) Open-Source Ecosystem](#7-saab-9-3-9440-open-source-ecosystem)
- [8. Support, Legal Notice & Disclaimer](#8-support-legal-notice--disclaimer)

---

## 1. System Architecture & Node Identity

The Saab 9-3 ACC is an **I-Bus-only** dual-zone climate controller (`33.333 kbps` SWCAN) that drives the cabin blower regulator (`0–13V`), dual-zone air-mix and distribution stepper motors, and recirculation damper, while requesting A/C clutch and radiator fan staging via `0x400` (bridged by CIM to UEC `0x160` and Trionic 8 `0x330`).

| Parameter | Value |
| :--- | :--- |
| **Component Reference** | `216` (ACC — I-Bus pass-through on `Pin 29` ↔ `Pin 28`) |
| **Supplier / Hardware** | Valeo (`VALEO04`) |
| **MCU** | **Freescale `MC9S12DG128`** (`HCS-12`, 16-bit Big-Endian, `PPAGE` banked flash, MSCAN) |
| **Software Revision** | **`12758248 CA`** |
| **Physical Bus** | **I-Bus** (`33.333 kbps` GMLAN SWCAN + HVWU, 11-bit standard IDs) |
| **VNMF Node ID** | `0x05` (`0x625` heartbeat) |
| **Node-Alive ID** | `0x575` (`DLC = 1`, `0x20` healthy) |
| **GMLAN Diagnostics** | Physical RX **`0x245`** → USDT **`0x645`**, UUDT **`0x545`**, Ext **`0x745`**; Functional **`0x101`** |

> [!NOTE]
> **Local Knobs vs. Remote Bus Control:** The rotary temperature encoders and fan `+/-` buttons are wired directly to the ACC's internal PCB and are **not** controllable via normal `0x310` / `0x330` broadcast frames. Full remote control over I-Bus is supported natively through **GMLAN Service `0xAE` (`DeviceControl`)** on `0x245` (see [Section 5](#5-remote-climate-control-over-i-bus-gmlan-0xae)).

---

## 2. MCU Architecture & Memory Map (`12758248 CA`)

On the `MC9S12DG128` (`HCS-12`), paged flash addresses map linearly via `linear_offset = (ppage << 16) + cpu_addr`, and 11-bit standard CAN IDs are stored left-shifted by 5 bits (`sh5BE = can_id << 5`):

| Structure | Memory / Flash Address | Entries / Layout |
| :--- | :---: | :--- |
| **I-Bus TX Table** | `0x7940D` | `7` `sh5BE` IDs (`0x745`, `0x575`, `0x545`, `0x400`, `0x645`, `0x625`, `0x100`) + RAM buffers (`0x2379`–`0x2409`) |
| **I-Bus RX Table** | `0x79486` | `29` `sh5BE` IDs (`0x740`..`0x060`), DLCs (`0x794C0`), flags (`0x794DD`), RAM ptrs (`0x794FA` → `0x2391`–`0x23F2`) |
| **GMLAN Service Table** | `0x1BC4A`–`0x1BC8E` | `5-byte` entries `(SID, addr16, flags)`: `0x10`, `0x1A`, `0x20`, `0x28`, `0x3B`, `0x3E`, `0xA2`, `0xA5`, `0xA9`, `0xAA`, `0xAE` |
| **Service `0xAE` Engine** | `0x1A2B6` → `0x38051` | Trampoline `CALL $8051, PPAGE 0x03` into `DeviceControl` dispatcher |
| **`0xAE` CPID Table** | `0x3BDE0`–`0x3BEDC` | `63 × 4-byte` entries `(CPID, param_idx, handler_addr16)`, `0xFF`-terminated |
| **CPID Bounds Table** | `0x3BEDB` | `5-byte` entries `(type, min_u16, max_u16)` (`type == 1` → `u8`, `type == 0` → `u16`) |

---

## 3. CAN Protocol Specification (TX & RX Matrices)

### 3.1 Transmit Matrix — ACC → I-Bus (`0x7940D`, 7 Handles)

| CAN ID | `sh5BE` | DLC | RAM Buffer | Role & Consumers | Example Payload (Hex) |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **`0x100`** | `0x2000` | 0 | — | **SWCAN High-Voltage Wake-Up (`HVWU`)** empty frame | *(empty, DLC 0)* |
| **`0x400`** | `0x8000` | 3 | `0x23FD`–`0x23FF` | **A/C Compressor (`b0[1]`) & Cooling Fan (`b0[2]`) Request** | `06 00 00` |
| **`0x545`** | `0xA8A0` | 8 | `0x2400`–`0x2407` | **GMLAN UUDT Diagnostic & Climate Telemetry Stream** (`0x1996D`) | `81 00 00 00 7E 00 00 00` |
| **`0x575`** | `0xAEA0` | 1 | `0x2408` | **ACC Node-Alive & 3-Bit Mode Enum** (`b0[7:5]`, `0x20` healthy) | `20` |
| **`0x625`** | `0xC4A0` | 8 | `0x2379`–`0x2380` | **VNMF Network Management Heartbeat** — Node `0x05` (`3000 ms`) | `00 00 00 00 00 00 00 00` |
| **`0x645`** | `0xC8A0` | 8 | `0x23F5`–`0x23FC` | **GMLAN USDT Diagnostic Response** (replies to `0x245`) | `02 EE 04 00 00 00 00 00` |
| `0x745` | `0xE8A0` | 8 | `0x2409`–`0x2410` | Extended calibration / status broadcast (consumed by ICM2) | `00 00 00 00 00 00 00 00` |

### 3.2 Receive Matrix — I-Bus → ACC (`0x79486`, 29 Handles)

| Idx | CAN IDs | DLCs | RAM Range | Source & Decoded Role |
| :---: | :--- | :--- | :---: | :--- |
| `00`–`02` | `0x740`, `0x700`, `0x690` | `6, 8, 8` | `0x23DD`–`0x23F2` | ICM2 config (`0x740`) & ASCII VIN halves (`0x690`, `0x700`) |
| `03`–`06` | `0x520`, `0x500`, `0x490`, `0x470` | `4, 4, 2, 1` | `0x23D2`–`0x23DC` | BCM clock (`0x520`), door ajar (`0x490`), SRM roof state (`0x470`) |
| `07` | **`0x460`** | `5` | `0x23CD`–`0x23D1` | ICM2 Night Panel, switch backlight (`b2`) & LCD dimmer (`b4`) |
| `08` | **`0x445`** | `4` | `0x23C9`–`0x23CC` | BCM **Ambient Outside Temperature** (`(b1 / 2) - 40 °C`) |
| `09`–`15` | `0x440`, `0x430`, `0x380`, `0x350`, `0x340`, `0x330`, `0x320` | `1`–`6` | `0x23B6`–`0x23C8` | Body, rear defrost/seat-heat coordination & 4-door module states |
| `16`–`17` | **`0x310`**, `0x290` | `7, 4` | `0x23AB`–`0x23B5` | ICM2 metric/imperial units (`0x310` `b0[5:4]`), customizations & CIM stalks |
| `18` | **`0x245`** | `8` | ISO-TP RX | Tester — **Physical GMLAN Diagnostic & `0xAE` Control Request** |
| `19`–`21` | `0x230`, `0x210`, **`0x170`** | `1, 6, 2` | `0x23A2`–`0x23AA` | Gear state, LHD/RHD (`0x210` `b5[7]`), **Engine Coolant Temp (`0x170` `b1 - 40 °C`)** |
| `22`–`24` | `0x143`, **`0x108`**, `0x101` | `1, 6, 8` | `0x239B`–`0x23A1` | Engine RPM & vehicle speed (`0x108` ram-air compensation) & functional diag (`0x101`, `b0 = 0xFE`) |
| `25`–`28` | `0x091`, `0x090`, `0x070`, **`0x060`** | `3, 1, 4, 2` | `0x2391`–`0x239A` | Brake, ISM, SRS airbag & **Master Ignition / Sleep (`0x060`)** |

---

## 4. Bit-Level Frame & Signal Definitions

### 4.1 `0x400` — A/C Compressor & Cooling Fan Request (`DLC = 3`)

| Byte | Bits | Mask | Field | Notes |
| :---: | :---: | :---: | :--- | :--- |
| **0** | `1` | `0x02` | `AC_CompressorReq` | `1` = engage A/C clutch (overridable via `0xAE` `CPID 0x0D`) |
| **0** | `2` | `0x04` | `CoolingFanReq` | `1` = request condenser fan (overridable via `0xAE` `CPID 0x0E`) |
| **1–2** | `7:0` | `0xFF` | `AC_LoadParams` | Evaporator / condenser load & pressure telemetry (`0x23FE`–`0x23FF`) |

### 4.2 `0x575` — Node-Alive & Mode Status (`DLC = 1`)
- **`b0[7:5]` (`0xE0`):** 3-bit node-alive / mode enum (`0x20` nominal healthy, updated at `0x48574`–`0x4859A`).
- **`b0[4:0]` (`0x1F`):** Secondary climate status flags.

---

## 5. Remote Climate Control Over I-Bus (GMLAN `0xAE`)

### 5.1 Session & Keep-Alive Protocol (`0x245` → `0x645`)
- Send ISO-TP Single Frames on I-Bus **`0x245`**: `[SF_Len] [0xAE] [CPID] [Val...]` (zero-padded to 8 bytes).
- Positive reply on **`0x645`**: `02 EE [CPID] 00 00 00 00 00` (negative: `03 7F AE [NRC]`).
- Transmit `TesterPresent` (`01 3E 00 ...` or silent `02 3E 80 ...`) on physical `0x245` (or `FE 01 3E ...` / `FE 02 3E 80 ...` on functional `0x101`) every **`< 2000 ms`** while holding any override.

### 5.2 Decoded CPID Control Table (`0x3BDE0` / `0x3BEDB`)

| CPID | Type | Valid Range (Hex) | Physical Scaling / Units | Handler | Function |
| :---: | :---: | :--- | :--- | :---: | :--- |
| **`0x00`** | `none` | — | — | `0x30000` | **Release All Active Overrides** (return to `AUTO`) |
| **`0x04`** | `u16` | `0x0000`–`0x07D0` | `0.01 V/LSB`, capped at `0x0514` (`13.00 V`) | `0x38209` | **Blower Motor Voltage / Fan Speed** (`$2CC9`) |
| **`0x05`** | `u16` | `0x0000`–`0x03E8` | `0`–`1000` (`0.0%`–`100.0%`, `0.1%/LSB`) | `0x38293` | **Stepper Motor #2** (Distribution Flap) |
| **`0x06`** | `u16` | `0x0000`–`0x03E8` | `0`–`1000` (`0.0%`–`100.0%`, `0.1%/LSB`) | `0x38299` | **Stepper Motor #3** (Distribution Flap) |
| **`0x07`** | `u16` | `0x0000`–`0x03E8` | `0`–`1000` (`0.0%`–`100.0%`, `0.1%/LSB`) | `0x3829F` | **Stepper Motor #5** (Distribution Flap) |
| **`0x08`** | `u16` | `0x0000`–`0x03E8` | `0`–`1000` (`0.0%`–`100.0%`, `0.1%/LSB`) | `0x382A5` | **Stepper Motor #0** (Left / Driver Temp Air-Mix) |
| **`0x09`** | `u16` | `0x0000`–`0x03E8` | `0`–`1000` (`0.0%`–`100.0%`, `0.1%/LSB`) | `0x382B0` | **Stepper Motor #4** (Recirculation / Defrost Flap) |
| **`0x39`** | `u16` | `0x0000`–`0x03E8` | `0`–`1000` (`0.0%`–`100.0%`, `0.1%/LSB`) | `0x382AA` | **Stepper Motor #1** (Right / Passenger Temp Air-Mix) |
| `0x0C` | `u16` | `0x0000`–`0x03E8` | `0`–`1000` (`0.0%`–`100.0%`) | `0x383C0` | Auxiliary 16-bit PWM / valve output (`$2D84`) |
| **`0x0D`** | `u8` | `0x00`–`0x01` | `0` = OFF, `1` = ON | `0x3840B` | **A/C Compressor Request** (`0x400` `b0[1]`) |
| **`0x0E`** | `u8` | `0x00`–`0x01` | `0` = OFF, `1` = ON | `0x38421` | **Cooling Fan Request** (`0x400` `b0[2]`) |
| `0x0F`, `0x10`, `0x35` | `u8` | `0x00`–`0x64` | `0`–`100%` (`1%/LSB`) | `0x38437`+ | Percentage output channels `#0`–`#2` |
| `0x02`, `0x23`–`0x27`, `0x2E`–`0x2F` | `s16` | `0xFE70`–`0x0320` | `-40.0 °C` to `+80.0 °C` (`0.1 °C/LSB`) | `0x381ED`+ | Sensor & left/right temperature setpoint overrides |

### 5.3 Ready-to-Send I-Bus Hex Command Examples

| Action | Send on I-Bus `0x245` (8 Bytes) | Expected Reply on `0x645` |
| :--- | :--- | :--- |
| **Keep Session Alive** (every `1.5 s`) | `01 3E 00 00 00 00 00 00` | `01 7E 00 00 00 00 00 00` |
| **Blower Fan OFF (`0.00 V`)** | `04 AE 04 00 00 00 00 00` | `02 EE 04 00 00 00 00 00` |
| **Blower Fan Low (`4.00 V` = `0x0190`)** | `04 AE 04 01 90 00 00 00` | `02 EE 04 00 00 00 00 00` |
| **Blower Fan Med (`7.50 V` = `0x02EE`)** | `04 AE 04 02 EE 00 00 00` | `02 EE 04 00 00 00 00 00` |
| **Blower Fan Max (`12.50 V` = `0x04E2`)** | `04 AE 04 04 E2 00 00 00` | `02 EE 04 00 00 00 00 00` |
| **Driver Air-Mix Full Cold (`0.0%`)** | `04 AE 08 00 00 00 00 00` | `02 EE 08 00 00 00 00 00` |
| **Driver Air-Mix 50% (`0x01F4`)** | `04 AE 08 01 F4 00 00 00` | `02 EE 08 00 00 00 00 00` |
| **Driver Air-Mix Full Hot (`100.0%` = `0x03E8`)** | `04 AE 08 03 E8 00 00 00` | `02 EE 08 00 00 00 00 00` |
| **Passenger Air-Mix Full Hot (`0x03E8`)** | `04 AE 39 03 E8 00 00 00` | `02 EE 39 00 00 00 00 00` |
| **A/C Compressor Request ON** | `03 AE 0D 01 00 00 00 00` | `02 EE 0D 00 00 00 00 00` |
| **Release All Overrides (Return to `AUTO`)** | `02 AE 00 00 00 00 00 00` | `02 EE 00 00 00 00 00 00` |

### 5.4 Behavioral & Power State Matrix

| State | Entry Condition | I-Bus TX | Physical Outputs | Exit Condition |
| :--- | :--- | :--- | :--- | :--- |
| **Bus Sleep** | `0x060 == 00 00`, bus idle | Silent | Blower OFF; dampers parked | `0x060` wake or `0x245` diag |
| **Normal `AUTO`/Manual** | `0x060` Ignition ON | `0x400`, `0x545`, `0x575`, `0x625` | Closed-loop regulation from panel setpoints | `0x245` `0xAE` or Ignition OFF |
| **GMLAN `0xAE` Override** | Valid `0xAE [CPID]` on `0x245` | `0x645` (`EE [CPID]`) + periodic TX | Drives commanded blower voltage / damper / A/C | `CPID 0x00`, `0x3E` timeout (`> 2 s`), or key-OFF |

---

## 6. Platform-Agnostic C99 Reference Implementation

```c
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define IBUS_ID_ACC_DIAG_RX  0x245u
#define IBUS_ID_ACC_AC_REQ   0x400u
#define IBUS_ID_ACC_STATUS   0x545u
#define IBUS_ID_ACC_MODE     0x575u
#define IBUS_ID_ACC_VNMF     0x625u
#define IBUS_ID_ACC_DIAG_TX  0x645u

#define ACC_CPID_RELEASE_ALL 0x00u
#define ACC_CPID_BLOWER_CV   0x04u /* u16: 0..1300 (0.00V..13.00V) */
#define ACC_CPID_STEPPER_2   0x05u /* u16: 0..1000 (0.0%..100.0%)  */
#define ACC_CPID_STEPPER_3   0x06u
#define ACC_CPID_STEPPER_5   0x07u
#define ACC_CPID_STEPPER_0   0x08u /* Left / Driver Temp Air-Mix   */
#define ACC_CPID_STEPPER_4   0x09u
#define ACC_CPID_STEPPER_1   0x39u /* Right / Passenger Air-Mix    */
#define ACC_CPID_AC_CLUTCH   0x0Du /* u8:  0=OFF, 1=ON             */
#define ACC_CPID_COOL_FAN    0x0Eu /* u8:  0=OFF, 1=ON             */

typedef struct {
    uint16_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} ibus_frame_t;

static inline void acc_build_tester_present(ibus_frame_t *out, bool suppress_reply) {
    out->id  = IBUS_ID_ACC_DIAG_RX;
    out->dlc = 8u;
    memset(out->data, 0, 8);
    out->data[0] = suppress_reply ? 0x02u : 0x01u;
    out->data[1] = 0x3Eu;
    out->data[2] = suppress_reply ? 0x80u : 0x00u;
}

static inline void acc_build_set_blower_cv(ibus_frame_t *out, uint16_t centivolts) {
    if (centivolts > 1300u) centivolts = 1300u;
    out->id  = IBUS_ID_ACC_DIAG_RX;
    out->dlc = 8u;
    memset(out->data, 0, 8);
    out->data[0] = 0x04u;
    out->data[1] = 0xAEu;
    out->data[2] = ACC_CPID_BLOWER_CV;
    out->data[3] = (uint8_t)(centivolts >> 8);
    out->data[4] = (uint8_t)(centivolts & 0xFFu);
}

static inline void acc_build_set_stepper(ibus_frame_t *out, uint8_t cpid, uint16_t permille) {
    if (permille > 1000u) permille = 1000u;
    out->id  = IBUS_ID_ACC_DIAG_RX;
    out->dlc = 8u;
    memset(out->data, 0, 8);
    out->data[0] = 0x04u;
    out->data[1] = 0xAEu;
    out->data[2] = cpid;
    out->data[3] = (uint8_t)(permille >> 8);
    out->data[4] = (uint8_t)(permille & 0xFFu);
}

static inline void acc_build_set_ac_clutch(ibus_frame_t *out, bool enable) {
    out->id  = IBUS_ID_ACC_DIAG_RX;
    out->dlc = 8u;
    memset(out->data, 0, 8);
    out->data[0] = 0x03u;
    out->data[1] = 0xAEu;
    out->data[2] = ACC_CPID_AC_CLUTCH;
    out->data[3] = enable ? 0x01u : 0x00u;
}

static inline void acc_build_release_all(ibus_frame_t *out) {
    out->id  = IBUS_ID_ACC_DIAG_RX;
    out->dlc = 8u;
    memset(out->data, 0, 8);
    out->data[0] = 0x02u;
    out->data[1] = 0xAEu;
    out->data[2] = ACC_CPID_RELEASE_ALL;
}
```

---

## 7. Saab 9-3 (9440) Open-Source Ecosystem

This specification is part of the **openLAN93ng** clean-room vehicle network documentation suite:

| Repository | Target Module / Tool | Bus(es) | Focus |
| :--- | :--- | :---: | :--- |
| **[`openLAN93ng`](https://github.com/jbsanderson92/openLAN93ng)** | **Master Vehicle Network & DIY Guide** | P + I + O + HPD | Topology, complete CAN ID directory & clean-room analysis / memory-map guide |
| **[`openICM2`](https://github.com/jbsanderson92/openICM2)** | Infotainment Control Module 2 (`12782531 AA`) | P + I + O + HPD | Dual-bus gateway, `SID-HPD` UART protocol & Virtual O-Bus emulation |
| **[`openCIM`](https://github.com/jbsanderson92/openCIM)** | Column Integration Module (`12842079 AA`) | P + I | P↔I gateway, `SAS` (`0x130`), stalks (`0x290`/`0x2B0`/`0x2F0`) & ignition (`0x060`) |
| **[`openECU`](https://github.com/jbsanderson92/openECU)** | Trionic 8 ECM (`55569581`) | P-Bus | Dual-`MC68332` architecture, powertrain telemetry & GMLAN diagnostics |
| **[`openTCM`](https://github.com/jbsanderson92/openTCM)** | Aisin `AW55-50SN` TCM (`55560822 AA`) | P-Bus | `SH7055` CAN tables, Sentronic `+/-` shifting & manual-swap emulation |
| **[`openBCM`](https://github.com/jbsanderson92/openBCM)** | Body Control Module (`12779988 AA`) | I-Bus | Exterior lights (`0x300`), blink master (`0x211`), chimes (`0x490`) & RTC (`0x520`) |
| **[`openMIU`](https://github.com/jbsanderson92/openMIU)** | Main Instrument Unit (`12763132 AA`) | I-Bus | Cluster gauges, odometer (`0x450`), telltales & `openmiu.h` reference |
| **[`openUEC`](https://github.com/jbsanderson92/openEUC)** | Underhood Electrical Center (`12783250 BE`) | I-Bus | Front lights (`0x370`), 4-stage `78K0` output pipeline & underhood relays |
| **[`openREC`](https://github.com/jbsanderson92/openREC)** | Rear Electrical Center (`12772126 AE`) | I-Bus | Rear lamps/brake (`0x380`), `PROFET` PWM banks & `0xAE` CPID bitmaps |
| **[`openACC`](https://github.com/jbsanderson92/openACC)** | Automatic Climate Control (`12758248 CA`) | I-Bus | *(This repository)* Climate requests (`0x400`) & 63-entry `0xAE` CPID table |
| **[`openDDM`](https://github.com/jbsanderson92/openDDM)** | Driver Door Module (`12772005 BA`) | I-Bus | Master door switches (`0x320`), LHD/RHD adaptation & `CPID 0x01` window control |
| **[`openPDM`](https://github.com/jbsanderson92/openPDM)** | Passenger Door Module (`12772004 BA`) | I-Bus | Passenger door (`0x330`), curb-tilt mirror & `CPID 0x01` window control |
| **[`Saab93miuPCemu`](https://github.com/jbsanderson92/Saab93miuPCemu)** | Standalone MIU Sim-Rig Controller | I-Bus | `ESP32-S3` + `TH8056` `SWCAN` bench wiring, Arduino `TWAI` & SimHub/Python |

---

## 8. Support, Legal Notice & Disclaimer

If you find this specification useful and want to fuel more 3AM clean-room builds, consider donating via PayPal:

[![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

### Legal Notice & Trademark Disclaimer
- **Independent Clean-Room Interoperability Specification:** Created solely for vehicle diagnostics, repair, education, bench testing, and aftermarket hardware interoperability (consistent with lawful interoperability analysis principles such as 17 U.S.C. § 1201(f) and right-to-repair).
- **No OEM Assets Distributed:** No OEM firmware images, calibration archives, copyrighted code, or proprietary diagnostic software tools are hosted, distributed, or linked in this repository.
- **Security Exclusion:** Anti-theft, vehicle security, key-authentication, and access-control protocols are intentionally excluded from this documentation.
- **Trademarks:** `Saab`, `General Motors`, `GMLAN`, `Tech 2`, `Trionic`, `Aisin`, `Valeo`, `Delphi`, `Freescale`/`NXP`, `Renesas`, `NEC`, `Motorola`, `ESP32`, and all referenced part numbers are trademarks or property of their respective owners and are used nominatively solely for compatibility identification. This project is independent and not affiliated with or endorsed by any manufacturer.
- **Warranty & Safety Disclaimer:** Provided strictly **"AS IS"** without warranty of any kind, express or implied. Users are solely responsible for verifying vehicle wiring, bus termination, fusing, safety interlocks, emissions compliance, lighting/odometer regulations, and off-road or bench validation before operation. Ensure windshield defrost and cabin visibility are never compromised while driving.
