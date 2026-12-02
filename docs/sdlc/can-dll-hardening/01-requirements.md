# Requirements Specification: CAN Data-Link Layer Hardening (`can-dll-hardening`)

- **Feature Slug**: `can-dll-hardening`
- **Owner**: `requirements-engineer`
- **Status**: `Approved`
- **Version**: `1.0`
- **Last Updated**: `2026-11-30`

---

## 1. Problem Statement & Goals

### Problem
The ESP32-OBD-VCI currently lacks four core CAN physical/data-link layer safeguards required for safe, standards-compliant vehicle operation across OBD-II, UDS, and KWP-on-CAN diagnostics:
1. **Bus safety on boot/offline (`SYS-002`)**: The CAN controller/transceiver interface does not enforce an explicit Safe Boot / Offline Standby state or optional transceiver standby control, nor are bit-timing parameters explicitly verified against ISO 11898-1 / ISO 15765-4 tolerances.
2. **Rigid frame padding (`SYS-007`)**: Outgoing ISO-TP frames are hardcoded to `DLC = 8` with padding, preventing UDS and KWP-on-CAN sessions from using ISO 22900-2 `CP_CanFillerByteHandling` to transmit unpadded variable-DLC (`1..8`) frames.
3. **Unfiltered CAN reception (`SYS-008`)**: The CAN interface accepts all bus traffic indiscriminately without rejecting Remote Transmission Request (`RTR = 1`) frames, enforcing active `IDE` mode, or supporting up to 16 concurrent dynamic pass-filter slots (`PDU_FLT_PASS`) alongside OBD-II acceptance ranges.
4. **Incomplete Bus-Off recovery (`SYS-009`)**: Bus-Off errors are not actively monitored, reported as `PDU_ERR_EVT_PROT_ERR`, or protected by a mandatory `>= 1,000 ms` recovery back-off delay before ISO 11898-1 bus recovery.

### Goals & Success Criteria
- **Zero bus disturbance at POR / offline**: The CAN interface remains in Standby / Listen-Only (high-impedance TX) state at power-on and whenever zero ComLogicalLinks (CLLs) are online.
- **100% ISO 11898-1 / ISO 15765-4 bit-timing compliance**: 250 kbps and 500 kbps (default) operate within 16–20 tq/bit, 75.0%–83.5% sample point (80.0% nominal), and SJW of 3–4 tq (`>= 2 tq`, `SJW <= Phase_Seg2`).
- **Dynamic per-CLL DLC/padding control**: Every CLL defaults to padded `DLC = 8` with `0xCC`, and supports runtime toggling between padded (`DLC = 8`, host-chosen filler byte) and unpadded variable DLC (`1..8`).
- **Deterministic RX filtering with 16-slot coexistence**: `RTR = 1` and mismatched-`IDE` frames are rejected 100% of the time; OBD-II 11-bit (`0x7E8`–`0x7EF`) and 29-bit (`0x18DAF100`–`0x18DAF1FF`) filters coexist with up to 16 dynamic `PDU_FLT_PASS` slots with zero mutual blocking.
- **Compliant Bus-Off handling & automated verification**: Bus-Off immediately disables TX, reports `PDU_ERR_EVT_PROT_ERR` (subcode `PDU_ERR_CAN_BUS_OFF`), enforces `>= 1,000 ms` back-off, automatically recovers without Host reconnect, and is 100% verifiable on live ESP32 hardware via loopback fault injection.

---

## 2. Scope

### In-Scope
- **`SYS-002`**: Safe Boot / Offline Standby (Listen-Only / stopped CAN controller with high-impedance TX) upon POR and when all CLLs are offline, plus an optional compile-time CAN transceiver Standby GPIO control hook (disabled by default on dev boards without a transceiver).
- **`SYS-002`**: Verified CAN bit-timing at 250 kbps and 500 kbps (default 500 kbps) meeting 16–20 tq/bit, 80.0% nominal (75.0%–83.5%) sample point, and SJW 3–4 tq (`>= 2 tq`, `SJW <= Phase_Seg2`), while retaining legacy 125 kbps / 1000 kbps support.
- **`SYS-007`**: Per-CLL ISO 22900-2 `CP_CanFillerByteHandling` (`0` = unpadded variable DLC `1..8`, `1` = padded `DLC = 8`, default `1`) and `CP_CanFillerByte` (default `0xCC`) via `SetComParam` / `GetComParam`, applied to outgoing ISO-TP Single Frames, Flow Control frames, and final Consecutive Frames.
- **`SYS-008`**: CAN RX acceptance filtering rejecting `RTR = 1` and mismatched `IDE` frames, enforcing OBD-II 11-bit (`0x7E8`–`0x7EF`) and 29-bit (`0x18DAF100`–`0x18DAF1FF`) ranges, auto-binding each online CLL's `CP_CAN_RESP_USDT_ID`, and providing explicit Host management (start/stop/clear/query) for up to 16 concurrent `PDU_FLT_PASS` filter slots (ID, mask, IDE) without mutual blocking.
- **`SYS-009`**: Active CAN Bus-Off detection, immediate TX disable, asynchronous `PDU_IT_ERROR` (`0x83`) reporting with `PDU_ERR_EVT_PROT_ERR` (`0x0002`) and vendor subcode `PDU_ERR_CAN_BUS_OFF` (`0x0003`), mandatory `>= 1,000 ms` back-off delay, and automatic ISO 11898-1 recovery without requiring Host CLL reconnect.
- **Hardware-in-the-loop verification support**: Loopback-mode (`VCI_BUS_MODE_SIM_LOOPBACK`) Bus-Off fault injection, variable-DLC / filler-byte observability, and custom/RTR/out-of-range frame injection for end-to-end live-board verification, plus matching PC client (`pc_app/dpdu_client.py`) support.

### Out-of-Scope
- Per-CLL protocol selector enforcing OBD-II vs. UDS (`ISO_14229_3_on_ISO_15765_2`) service whitelists or rejecting `CP_CanFillerByteHandling = 0` on OBD-II-typed links (deferred to Feature 2: `isotp-uds-complete`).
- Expansion of the Multi-Frame RX pool from 3 to 8 channels, ISO-TP Extended (`N_TA`) / Mixed (`N_AE`) addressing, and `FC.WAIT` / `CP_WftMax` (deferred to Feature 2: `isotp-uds-complete`).
- Autonomous TesterPresent (`0x3E 0x80`), ADC `VBATT` sampling, and `MOD_GET_VERSION` extensions (deferred to Feature 3: `dpdu-tester-present-and-info`).
- K-Line / KWP2000 physical layer on J1962 Pin 7 (deferred to Feature 6: `kline-kwp2000-iso9141`).
- CAN FD (ISO 11898-1:2015 flexible data-rate frames with `DLC > 8`).

---

## 3. Actors / Personas

| Actor | Description | Primary Goal |
| :--- | :--- | :--- |
| **Diagnostic Host Application** | PC or mobile client communicating over the 0xAA55 binary D-PDU wire protocol (USB-UART, BT Classic SPP, or BLE NUS). | Configure per-CLL bitrates, padding/DLC handling, and up to 16 dynamic RX pass filters; execute diagnostic primitives; receive timely Bus-Off error notifications. |
| **Vehicle CAN Bus / ECUs** | Physical automotive CAN network (or Virtual ECU Simulator in loopback mode) operating at 250 kbps or 500 kbps. | Remain undisturbed when the VCI boots or is offline; exchange valid ISO-TP Data Frames (`RTR = 0`) cleanly without bus contention during Bus-Off recovery. |
| **QA / Hardware Verification Engineer** | Automated or manual test suite running against a live ESP32-OBD-VCI dev board (with or without an external CAN transceiver). | Deterministically verify Safe Boot state, bit-timing compliance, padded/unpadded DLC framing, 16-slot RX filtering, and Bus-Off `>= 1,000 ms` recovery end-to-end. |

---

## 4. System Flow: CAN Bus & Bus-Off Recovery Lifecycle

```mermaid
stateDiagram-v2
    [*] --> OfflineStandby : Power-On Reset (POR)
    OfflineStandby --> OnlineNormal : First CLL Connects (can_hal_start)
    OnlineNormal --> OfflineStandby : Last CLL Disconnects / PDUDestruct

    OnlineNormal --> BusOffBackoff : Bus-Off Detected (Physical or Sim Fault)
    state BusOffBackoff {
        [*] --> TxDisabled : Disable TX & Emit PDU_ERR_EVT_PROT_ERR
        TxDisabled --> WaitBackoff : Enforce >= 1,000 ms Back-Off
    }

    BusOffBackoff --> Recovering : >= 1,000 ms Elapsed & >= 1 CLL Online
    BusOffBackoff --> OfflineStandby : All CLLs Disconnect / PDUDestruct
    Recovering --> OnlineNormal : ISO 11898-1 Recovery Succeeded
    Recovering --> BusOffBackoff : Bus-Off Recurs
    Recovering --> OfflineStandby : All CLLs Disconnect / PDUDestruct
```

---

## 5. Functional Requirements

### FR-001: Safe Boot and Offline CAN Bus Standby (`SYS-002`)
- **Priority**: `Must`
- **Statement**: WHEN the device completes Power-On Reset (POR), or WHILE zero ComLogicalLinks are in the `PDU_CLLST_ONLINE` state (including after the last CLL disconnects or an autonomous `PDUDestruct` executes), the system SHALL maintain the CAN controller in a non-transmitting Standby / Listen-Only (high-impedance TX) state and, when a transceiver Standby GPIO is enabled by build configuration, SHALL assert that pin to place the physical transceiver into Standby mode.
- **Acceptance Criteria**:
  - **AC-001.1**: **Given** the VCI has just booted (POR) with zero online CLLs, **When** CAN bus state is queried or any CAN TX is attempted internally, **Then** the CAN interface reports Offline/Standby state, drives no dominant bits on CAN TX, and rejects transmission.
  - **AC-001.2**: **Given** one or more CLLs are online and active, **When** the Host disconnects the last online CLL (`PDU_CMD_DISCONNECT`) or triggers `PDUDestruct` (including wireless disconnect), **Then** the CAN interface immediately transitions back to Offline Standby (and asserts the optional transceiver Standby GPIO if configured).
  - **AC-001.3**: **Given** the VCI is in Offline Standby, **When** the first CLL transitions to `PDU_CLLST_ONLINE` via `PDU_CMD_CONNECT`, **Then** the system de-asserts the optional transceiver Standby GPIO (if configured) and starts the CAN interface in active normal mode at the CLL's configured bitrate.

### FR-002: ISO-Compliant CAN Bit-Timing at 250 kbps and 500 kbps (`SYS-002`)
- **Priority**: `Must`
- **Statement**: WHEN the first CLL enters `PDU_CLLST_ONLINE` in physical CAN mode (`VCI_BUS_MODE_PHYSICAL_CAN`), the system SHALL configure CAN bit-timing for 500 kbps (default) or 250 kbps with 16–20 time quanta (tq) per bit, a sample point within 75.0%–83.5% (80.0% nominal), and SJW of 3 or 4 tq (`>= 2 tq` and `SJW <= Phase_Seg2`), while retaining support for legacy 125 kbps and 1000 kbps rates and rejecting conflicting bitrates on subsequent CLLs.
- **Acceptance Criteria**:
  - **AC-002.1**: **Given** a CLL with default `CP_BAUDRATE` (500,000 bps), **When** `PDU_CMD_CONNECT` starts physical CAN mode, **Then** the configured bit-timing satisfies `16 <= tq <= 20`, `75.0% <= sample_point <= 83.5%` (nominal 80.0%), and `SJW in {3, 4}` with `SJW <= Phase_Seg2`.
  - **AC-002.2**: **Given** a CLL with `CP_BAUDRATE = 250000`, **When** `PDU_CMD_CONNECT` starts physical CAN mode, **Then** the configured bit-timing satisfies `16 <= tq <= 20`, `75.0% <= sample_point <= 83.5%` (nominal 80.0%), and `SJW in {3, 4}` with `SJW <= Phase_Seg2`.
  - **AC-002.3**: **Given** CLL 1 is online at 500,000 bps, **When** CLL 2 attempts to connect with `CP_BAUDRATE = 250000`, **Then** the system rejects the request with synchronous NACK `PDU_ERR_BAUDRATE_CONFLICT` (`0x05`) and leaves CLL 1 unaffected.

### FR-003: Per-CLL `CP_CanFillerByteHandling` & `CP_CanFillerByte` Configuration (`SYS-007`)
- **Priority**: `Must`
- **Statement**: The system SHALL initialize every CLL with `CP_CanFillerByteHandling = 1` (padded `DLC = 8`) and `CP_CanFillerByte = 0xCC`, and WHEN the Host issues `PDU_CMD_SET_COMPARAM` or `PDU_CMD_GET_COMPARAM` for `CP_CanFillerByteHandling` or `CP_CanFillerByte`, the system SHALL store and return each parameter independently per CLL.
- **Acceptance Criteria**:
  - **AC-003.1**: **Given** a newly initialized or reset VCI, **When** the Host queries `CP_CanFillerByteHandling` and `CP_CanFillerByte` on any CLL (`1..8`), **Then** the VCI returns `1` and `0xCC` respectively.
  - **AC-003.2**: **Given** CLL 1 and CLL 2 are configured independently, **When** the Host sets `CP_CanFillerByteHandling = 0` on CLL 1 and `CP_CanFillerByteHandling = 1`, `CP_CanFillerByte = 0x55` on CLL 2, **Then** `GetComParam` confirms CLL 1 = `0` and CLL 2 = `1` / `0x55` without cross-CLL interference.
  - **AC-003.3**: **Given** any valid CLL, **When** the Host sends `SetComParam` with `CP_CanFillerByteHandling > 1` or `CP_CanFillerByte > 0xFF`, **Then** the system rejects the command with `PDU_STATUS_INVALID_ARG` (`0x01`) and preserves the previous parameter value.

### FR-004: Padded `DLC = 8` and Unpadded Variable DLC (`1..8`) ISO-TP Transmission (`SYS-007`)
- **Priority**: `Must`
- **Statement**: WHILE `CP_CanFillerByteHandling = 1` on a CLL, the system SHALL transmit outgoing ISO-TP Single Frames (SF), Flow Control (FC) frames, and final Consecutive Frames (CF) with `DLC = 8` and all unused trailing data bytes set to `CP_CanFillerByte`; WHILE `CP_CanFillerByteHandling = 0`, the system SHALL transmit outgoing SF (`DLC = 1 + SF_DL`), FC (`DLC = 3`), and final CF (`DLC = 1 + remaining_bytes`) with exact unpadded DLC (`2..8`) per ISO 15765-2 Section 10.4.2, while First Frames (FF) and non-final CFs always use `DLC = 8`.
- **Acceptance Criteria**:
  - **AC-004.1**: **Given** a CLL with `CP_CanFillerByteHandling = 1` and `CP_CanFillerByte = 0xAA`, **When** the Host transmits a 2-byte SF (`0x01 0x0C`), **Then** the transmitted CAN frame has `DLC = 8` with bytes `[0x02, 0x01, 0x0C, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA]`.
  - **AC-004.2**: **Given** a CLL with `CP_CanFillerByteHandling = 0`, **When** the Host transmits a 2-byte SF (`0x01 0x0C`), **Then** the transmitted CAN frame has `DLC = 3` with bytes `[0x02, 0x01, 0x0C]`.
  - **AC-004.3**: **Given** a CLL with `CP_CanFillerByteHandling = 0`, **When** the VCI transmits an ISO-TP Flow Control frame (during Multi-Frame RX), **Then** the transmitted FC CAN frame has `DLC = 3` (`[0x30, BS, STmin]`).
  - **AC-004.4**: **Given** a CLL with `CP_CanFillerByteHandling = 0`, **When** the Host transmits a 10-byte Multi-Frame PDU, **Then** the First Frame has `DLC = 8` (6 payload bytes) and the final Consecutive Frame has `DLC = 5` (1 PCI byte + 4 remaining payload bytes).
  - **AC-004.5**: **Given** either `CP_CanFillerByteHandling = 0` or `1`, **When** an ECU responds with an unpadded variable-DLC SF or final CF (valid per ISO 15765-2), **Then** the VCI reassembles and delivers the complete N-PDU to the Host without error.

### FR-005: Data-Frame-Only & OBD-II 11-Bit / 29-Bit RX Acceptance Filtering (`SYS-008`)
- **Priority**: `Must`
- **Statement**: WHILE the CAN interface is online, the system SHALL reject all Remote Transmission Request (`RTR = 1`) frames and all frames whose `IDE` bit does not match an active acceptance filter, and SHALL accept OBD-II Data Frames (`RTR = 0`) matching `0x7E8`–`0x7EF` (11-bit, `IDE = 0`, Base `0x7E8`, Mask `0x7F8`) when 11-bit OBD-II is active and `0x18DAF100`–`0x18DAF1FF` (29-bit, `IDE = 1`, Base `0x18DAF100`, Mask `0x1FFFFF00`) when 29-bit OBD-II is active.
- **Acceptance Criteria**:
  - **AC-005.1**: **Given** an online 11-bit OBD-II CLL, **When** a CAN frame arrives with `ID = 0x7E8`, `IDE = 0`, and `RTR = 1`, **Then** the frame is dropped at the RX filter stage and never passed to ISO-TP or the Host.
  - **AC-005.2**: **Given** an online 11-bit OBD-II CLL (`IDE = 0`), **When** a Data Frame arrives with `ID = 0x7E8` and `IDE = 1` (29-bit extended frame), **Then** the frame is rejected due to `IDE` mismatch.
  - **AC-005.3**: **Given** an online 11-bit OBD-II CLL, **When** Data Frames arrive on `0x7E8` and `0x7EF`, **Then** both are accepted; **When** Data Frames arrive on `0x7E7` or `0x7F0` (with no matching dynamic filter), **Then** both are dropped.
  - **AC-005.4**: **Given** an online 29-bit OBD-II CLL, **When** Data Frames arrive on `0x18DAF110` and `0x18DAF1FF`, **Then** both are accepted; **When** a Data Frame arrives on `0x18DAF210` (with no matching dynamic filter), **Then** it is dropped.

### FR-006: 16-Slot Dynamic `PDU_FLT_PASS` Filters & OBD-II Coexistence (`SYS-008`)
- **Priority**: `Must`
- **Statement**: The system SHALL maintain a dynamic pass-filter table of up to 16 `PDU_FLT_PASS` slots (each storing CAN ID pattern, CAN ID mask, `IDE` flag, and owner CLL / filter handle) that operates concurrently alongside active OBD-II 11-bit/29-bit acceptance ranges without mutual blocking. The system SHALL automatically register and update each online CLL's `CP_CAN_RESP_USDT_ID` in the filter table (removing it on CLL disconnect) AND SHALL expose Host commands/IOCTLs to explicitly add (`start`), remove (`stop`), clear, and query `PDU_FLT_PASS` slots.
- **Acceptance Criteria**:
  - **AC-006.1**: **Given** CLL 1 is online with OBD-II 11-bit (`0x7DF` -> `0x7E8`–`0x7EF`) and CLL 2 is online with custom UDS response ID `CP_CAN_RESP_USDT_ID = 0x612` (`IDE = 0`), **When** Data Frames arrive on both `0x7E8` and `0x612`, **Then** both frames are accepted and routed to their respective CLLs without mutual blocking.
  - **AC-006.2**: **Given** an online session, **When** the Host explicitly registers 16 distinct `PDU_FLT_PASS` filter slots (including a mix of 11-bit and 29-bit ID/mask pairs), **Then** all 16 registrations succeed with `PDU_STATUS_NOERROR` and Data Frames matching any of the 16 slots are accepted while non-matching IDs are rejected.
  - **AC-006.3**: **Given** all 16 dynamic `PDU_FLT_PASS` slots are occupied, **When** the Host attempts to register a 17th slot, **Then** the system rejects the request with a deterministic NACK status (`PDU_ERR_COMM_PC_TO_VCI_OVERRUN` or `PDU_STATUS_INVALID_ARG` — exact code defined in Design) and leaves existing 16 slots intact.
  - **AC-006.4**: **Given** a dynamically registered `PDU_FLT_PASS` slot accepting `0x612`, **When** the Host removes that filter slot (or clears filters / disconnects the owning CLL), **Then** subsequent frames on `0x612` are immediately rejected.

### FR-007: Bus-Off Detection, TX Disable, and `PDU_ERR_EVT_PROT_ERR` Reporting (`SYS-009`)
- **Priority**: `Must`
- **Statement**: WHEN the CAN controller enters the Bus-Off state, the system SHALL immediately disable all CAN frame transmission, terminate any in-flight ComPrimitive whose transmission is aborted by Bus-Off, and emit an asynchronous `PDU_IT_ERROR` (`0x83`) packet to the Host containing error code `PDU_ERR_EVT_PROT_ERR` (`0x0002`) and vendor subcode `PDU_ERR_CAN_BUS_OFF` (`0x0003`) with a hardware microsecond timestamp.
- **Acceptance Criteria**:
  - **AC-007.1**: **Given** at least one CLL is online, **When** a Bus-Off condition occurs, **Then** the VCI immediately disables CAN TX and emits `PDU_IT_ERROR` (`0x83`) with `error_code = 0x0002` (`PDU_ERR_EVT_PROT_ERR`) and `vendor_subcode = 0x0003` (`PDU_ERR_CAN_BUS_OFF`).
  - **AC-007.2**: **Given** the CAN interface is currently in Bus-Off state, **When** the Host starts a new ComPrimitive (`PDU_CMD_START_COP`), **Then** no CAN frame is transmitted onto the bus and the ComPrimitive fails cleanly with `PDU_IT_ERROR` (`PDU_ERR_EVT_PROT_ERR` / `PDU_ERR_CAN_BUS_OFF`) followed by `PDU_COPST_FINISHED`.

### FR-008: Mandatory `>= 1,000 ms` Bus-Off Back-Off and Automatic ISO 11898-1 Recovery (`SYS-009`)
- **Priority**: `Must`
- **Statement**: WHEN the CAN interface enters Bus-Off, the system SHALL enforce an application back-off delay of at least `1,000 ms` before attempting ISO 11898-1 bus recovery. WHEN the `>= 1,000 ms` back-off elapses while at least one CLL remains online, the system SHALL automatically initiate bus recovery and re-enable CAN transmission once recovery completes without requiring the Host to reconnect any CLL. IF Bus-Off recurs after recovery, THEN the system SHALL repeat the TX disable, `PDU_ERR_EVT_PROT_ERR` notification, and `>= 1,000 ms` back-off cycle.
- **Acceptance Criteria**:
  - **AC-008.1**: **Given** Bus-Off was entered at time `T0`, **When** elapsed time is `< 1,000 ms` (e.g., `T0 + 500 ms`), **Then** CAN TX remains disabled and no bus recovery has been initiated.
  - **AC-008.2**: **Given** Bus-Off was entered at time `T0` and at least one CLL remains online, **When** elapsed time reaches `>= 1,000 ms` and the bus fault is cleared, **Then** the VCI automatically completes recovery and subsequent diagnostic ComPrimitives succeed without re-issuing `PDU_CMD_CONNECT`.
  - **AC-008.3**: **Given** the VCI is in the `>= 1,000 ms` Bus-Off back-off window, **When** the Host disconnects all CLLs (or `PDUDestruct` triggers), **Then** pending recovery is cancelled and the CAN interface transitions to Offline Standby (`FR-001`).

### FR-009: Loopback Verification Hooks for Bus-Off, Variable DLC, and RX Filtering
- **Priority**: `Must`
- **Statement**: WHILE operating in Virtual ECU Simulator Loopback mode (`VCI_BUS_MODE_SIM_LOOPBACK`), the system SHALL provide Host-accessible diagnostic verification hooks to: (a) inject a simulated Bus-Off fault (exercising the exact `FR-007`/`FR-008` TX disable, `PDU_ERR_EVT_PROT_ERR` reporting, `>= 1,000 ms` back-off, and automatic recovery state machine), (b) observe the exact DLC and filler byte received by the Virtual ECU simulator, and (c) inject synthetic CAN frames with arbitrary ID, `IDE`, `RTR`, and payload into the RX filter path. IF a simulated Bus-Off or synthetic RX injection hook is invoked while in `VCI_BUS_MODE_PHYSICAL_CAN`, THEN the system SHALL reject it with `PDU_STATUS_INVALID_ARG` (`0x01`).
- **Acceptance Criteria**:
  - **AC-009.1**: **Given** a CLL is online in `VCI_BUS_MODE_SIM_LOOPBACK`, **When** the Host triggers simulated Bus-Off, **Then** the VCI emits `PDU_IT_ERROR` (`PDU_ERR_EVT_PROT_ERR` / `PDU_ERR_CAN_BUS_OFF`), blocks TX for `>= 1,000 ms`, and automatically resumes normal OBD-II/UDS TX/RX after `>= 1,000 ms`.
  - **AC-009.2**: **Given** a CLL is online in `VCI_BUS_MODE_PHYSICAL_CAN`, **When** the Host invokes a loopback-only fault-injection command, **Then** the VCI rejects it with `PDU_STATUS_INVALID_ARG` (`0x01`) and does not disturb physical CAN state.
  - **AC-009.3**: **Given** a CLL is online in `VCI_BUS_MODE_SIM_LOOPBACK`, **When** the Host queries the Virtual ECU's last-received frame metadata after sending padded (`DLC = 8`) and unpadded (`DLC = 3`) requests, **Then** the observed DLC and filler byte match the exact transmitted CAN frame.
  - **AC-009.4**: **Given** a CLL is online in `VCI_BUS_MODE_SIM_LOOPBACK`, **When** the Host injects synthetic RX frames with `RTR = 1`, mismatched `IDE`, out-of-range IDs, and matching `PDU_FLT_PASS` IDs, **Then** filter acceptance/rejection counters and delivered responses deterministically confirm `FR-005` and `FR-006`.

---

## 6. Non-Functional Requirements

| ID | Category | Priority | Requirement (Measurable) | Verification Method |
| :--- | :--- | :--- | :--- | :--- |
| `NFR-001` | Timing / Real-Time | `Must` | Bus-Off application recovery back-off delay shall be `>= 1,000 ms` and `<= 1,100 ms` from Bus-Off detection to recovery initiation under normal load. | Hardware timestamp delta test on ESP32 |
| `NFR-002` | Timing / Bus Safety | `Must` | Transition from `PDU_CLLST_ONLINE` to Offline Standby (and optional transceiver Standby GPIO assertion) on last-CLL disconnect or wireless `PDUDestruct` shall complete within `<= 100 ms`. | Hardware timing measurement |
| `NFR-003` | Resource / Determinism | `Must` | All filter tables (16 `PDU_FLT_PASS` slots), Bus-Off state, and per-CLL padding settings shall use deterministic static allocation (zero `malloc`/`free` in the CAN RX/TX hot path). | Code review & static analysis |
| `NFR-004` | Performance | `Must` | Synchronous `0x80` ACK/NACK latency for `SetComParam`, `GetComParam`, and filter management commands shall remain `< 20 ms` over UART and BLE/BT Classic. | Automated client benchmark |
| `NFR-005` | Compatibility | `Must` | Existing Host clients that do not set `CP_CanFillerByteHandling` or explicit `PDU_FLT_PASS` filters shall continue to pass 100% of existing OBD-II 11-bit/29-bit, Multi-Frame ISO-TP, 8-CLL, and OTA regression tests with zero breaking wire-protocol changes. | Full regression suite (`pc_app/dpdu_client.py`) |
| `NFR-006` | Reliability | `Must` | CAN RX filtering of `RTR = 1` and non-matching frames shall execute with `O(16)` worst-case bounded time per received frame and zero dropped valid frames during sustained 500 kbps burst traffic. | Unit & hardware loopback stress test |

---

## 7. Constraints, Assumptions & Dependencies

### Constraints
- **Target Hardware**: ESP32 (dual-core Xtensa, ESP-IDF TWAI peripheral) with `VCI_CAN_TX_GPIO` (GPIO 21) and `VCI_CAN_RX_GPIO` (GPIO 22), and optional compile-time transceiver Standby GPIO in `vci_config.h` (disabled by default on bare dev boards).
- **Wire Protocol**: Must preserve the existing `0xAA55` binary App-Device IF framing (`8B header + payload + 2B CRC16-CCITT`), 8-CLL model (`CLL_ID 1..8`), and existing ComParam / IOCTL / Error IDs in `src/dpdu_protocol.h`.
- **Standards**: ISO 11898-1 (CAN bit-timing & Bus-Off recovery), ISO 15765-2 Section 10.4.2 (unpadded DLC & padding), ISO 15765-4 (OBD-II 11-bit/29-bit IDs), ISO 22900-2:2022 (`CP_CanFillerByteHandling`, `CP_CanFillerByte`, `PDU_FLT_PASS`, `PDU_ERR_EVT_PROT_ERR`).
- **ESP32 TWAI Hardware Filter Note**: ESP32 TWAI provides a single hardware acceptance filter register pair; concurrent coexistence of OBD-II ranges and up to 16 arbitrary `PDU_FLT_PASS` slots (including mixed 11-bit/29-bit) must therefore guarantee zero mutual blocking across hardware + deterministic software filtering stages.

### Assumptions
- All 4 architectural scope decisions were explicitly confirmed by the stakeholder prior to drafting (zero unconfirmed assumptions remain).

### Dependencies
- Existing `src/can_hal.*`, `src/dpdu_protocol.*`, `src/isotp.*`, `src/ecu_sim.c`, `src/vci_config.h`, and `pc_app/dpdu_client.py`.
- Downstream Feature 2 (`isotp-uds-complete`) will build on `CP_CanFillerByteHandling` and the 16-slot `PDU_FLT_PASS` filter table introduced here.

---

## 8. Edge Cases & Risk Register

| Risk / Edge Case | Impact | Expected Handling / Mitigation |
| :--- | :--- | :--- |
| **Repeated Bus-Off on shorted bus** | High | Each Bus-Off entry disables TX, emits `PDU_ERR_EVT_PROT_ERR` (rate-limited to one event per Bus-Off transition, not flooding the Host), and enforces a fresh `>= 1,000 ms` back-off before the next recovery attempt. |
| **Disconnect / `PDUDestruct` during Bus-Off back-off** | Medium | Immediately cancels the pending recovery timer, resets Bus-Off state, and places CAN into Offline Standby (`FR-001`). |
| **Mixed 11-bit and 29-bit `PDU_FLT_PASS` coexistence** | High | Filter evaluation checks `IDE` bit strictly per slot so an 11-bit ID `0x7E8` never matches a 29-bit filter for `0x000007E8` and vice versa, without mutually blocking OBD-II ranges. |
| **Unpadded 1-byte or 7-byte Single Frame** | Medium | When `CP_CanFillerByteHandling = 0`: 1-byte SF -> `DLC = 2`; 7-byte SF -> `DLC = 8`. First Frames and non-final Consecutive Frames always remain `DLC = 8`. |
| **Filter slot exhaustion (> 16 slots)** | Medium | 17th `PDU_FLT_PASS` addition returns deterministic NACK; disconnecting a CLL automatically frees its auto-bound and owned slots. |
| **Stale `RTR = 1` frames on vehicle bus** | Medium | Rejected immediately before ISO-TP dispatch; never mistaken for a 0-length SF or FC frame. |
| **Unconfigured transceiver Standby GPIO on dev board** | Low | When Standby GPIO is disabled (`GPIO_NUM_NC` / not configured), all GPIO calls are safely no-oped while TWAI controller Standby/stopped state remains enforced. |

---

## 9. Open Questions

None — all stakeholder decisions have been confirmed. Ready for review and approval to hand off to **SW Designer (`sw-designer`)**.
