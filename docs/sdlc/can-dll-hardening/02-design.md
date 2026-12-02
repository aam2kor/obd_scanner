# Architecture & Design Specification: CAN Data-Link Layer Hardening (`can-dll-hardening`)

- **Feature Slug**: `can-dll-hardening`
- **Owner**: `sw-designer`
- **Status**: `Approved`
- **Version**: `1.0`
- **Last Updated**: `2026-11-30`
- **Upstream Spec**: [01-requirements.md](./01-requirements.md)

---

## 1. Design Overview

This specification defines the architecture and detailed design to harden the ESP32-OBD-VCI CAN physical and data-link layers (`SYS-002`, `SYS-007`, `SYS-008`, `SYS-009`) while preserving 100% wire-protocol backward compatibility (`NFR-005`) and deterministic static memory allocation (`NFR-003`). The feature is decomposed into eight cohesive sub-functionalities (`SF-001`–`SF-008`) realized across seven acyclically layered components (`COMP-001`–`COMP-007`). Key architectural pillars include: (1) extracting a pure-C, statically allocated 16-slot `can_filter` engine (`COMP-002`) behind TWAI `ACCEPT_ALL` intake to guarantee zero mutual blocking and zero driver restarts on live filter updates; (2) a non-blocking Core 1 `can_hal_poll()` Bus-Off recovery state machine (`COMP-003`) with `esp_timer_get_time()` `>= 1,000 ms` back-off; (3) per-CLL `CP_CAN_FILLER_BYTE_HANDLING` (`0x000E`) variable-DLC ISO-TP framing (`COMP-004`/`COMP-005`); and (4) loopback-only verification IOCTLs (`0xF001`–`0xF004`) enabling deterministic end-to-end testing on live ESP32 hardware.

---

## 2. Functional Decomposition (`FR`/`NFR` → `SF-xxx`)

| Sub-Func ID | Parent Req (`FR`/`NFR`) | Name | Granular Responsibility | Inputs → Outputs |
| :--- | :--- | :--- | :--- | :--- |
| `SF-001` | `FR-001`, `NFR-002`, `NFR-003` | Safe Boot & Offline CAN Standby + Optional Transceiver GPIO | Keep CAN controller uninstalled/stopped (high-Z TX) at POR and when 0 CLLs are online; reject TX while offline; drive optional compile-time `VCI_CAN_STBY_GPIO` (default `GPIO_NUM_NC`). | Boot / CLL Connect / Disconnect / `PDUDestruct` → `CAN_BUS_STATE_OFFLINE_STANDBY` / `ONLINE_NORMAL` + optional GPIO level |
| `SF-002` | `FR-002`, `NFR-005` | ISO 11898-1 / 15765-4 Verified CAN Bit-Timing | Configure compile-time-verified `twai_timing_config_t` for 500 kbps (default) and 250 kbps (20 tq/bit, 80.0% sample point, `SJW = 3 <= Phase_Seg2 = 4`), retain 125k/1M, enforce multi-CLL bitrate lock. | `baud_khz` + `online_cll_count` → Verified TWAI timing or `PDU_ERR_BAUDRATE_CONFLICT` |
| `SF-003` | `FR-003`, `NFR-003`, `NFR-004`, `NFR-005` | Per-CLL `CP_CanFillerByteHandling` & `CP_CanFillerByte` API | Store, validate (`0..1` and `0..0xFF`), and expose `CP_CAN_FILLER_BYTE_HANDLING` (`0x000E`, default `1`) and `CP_CAN_FILLER_BYTE` (`0x0005`, default `0xCC`) independently per CLL (`1..8`). | `SetComParam` / `GetComParam` → Per-CLL state + `0x80` ACK/NACK |
| `SF-004` | `FR-004`, `NFR-003`, `NFR-005` | ISO-TP Variable-DLC / Padded TX & Variable-DLC RX | Transmit SF, FC, and final CF with `DLC = 8` + filler when `handling = 1`, or exact unpadded `DLC` (`1+len` / `3`) when `handling = 0`; keep FF & non-final CF at `DLC = 8`; accept unpadded RX frames. | `isotp_config_t` + N-PDU → Classic CAN frames (`DLC 2..8`) |
| `SF-005` | `FR-005`, `FR-006`, `NFR-003`, `NFR-006` | Deterministic CAN RX Acceptance Filter Engine | Drop `RTR = 1` in `O(1)`; enforce strict `IDE`; accept OBD-II 11-bit (`0x7E8`–`0x7EF`) & 29-bit (`0x18DAF100`–`0x18DAF1FF`), 8 auto-bound CLL `CP_CAN_RESP_USDT_ID` slots, and 16 dynamic `PDU_FLT_PASS` slots in `O(16)`. | Raw `vci_can_frame_t` → Accept/Drop + filter statistics |
| `SF-006` | `FR-006`, `NFR-004`, `NFR-005` | Host Wire API for Dynamic `PDU_FLT_PASS` Management | Expose `PDU_CMD_FILTER_CTRL` (`0x09`) to Start/Stop/Clear/Query up to 16 `PDU_FLT_PASS` slots; return `PDU_ERR_COMM_PC_TO_VCI_OVERRUN` on 17th slot; auto-bind/clean on CLL lifecycle. | `PDU_CMD_FILTER_CTRL` / CLL Connect/Disconnect → Filter table mutation + `0x80` ACK/NACK |
| `SF-007` | `FR-007`, `FR-008`, `NFR-001`, `NFR-002`, `NFR-003` | Bus-Off State Machine, TX Disable & `>= 1,000 ms` Recovery | Detect physical/simulated Bus-Off, immediately disable TX, emit `PDU_IT_ERROR` (`PDU_ERR_EVT_PROT_ERR` / `PDU_ERR_CAN_BUS_OFF`) once per entry, enforce `>= 1,000 ms` back-off, and auto-recover without Host reconnect. | TWAI alerts / Sim fault / `esp_timer_get_time()` → TX gate + `0x83` error + TWAI recovery |
| `SF-008` | `FR-009`, `NFR-005` | Loopback Verification Hooks & PC Client Support | Provide `VCI_BUS_MODE_SIM_LOOPBACK`-only IOCTLs (`0xF001`–`0xF004`) for CAN state, Bus-Off injection, ECU last-RX metadata, and synthetic RX frame injection (rejected in physical CAN) + `pc_app/dpdu_client.py` helpers. | `PDU_CMD_MOD_CTRL` (`0x08`) → Verification telemetry / injected fault or frame |

---

## 3. Concept Selection & Mapping (`SF-xxx` → Concept)

| Sub-Func ID | Concepts Evaluated | Selected Concept | Rationale & Maintainability Impact | ADR |
| :--- | :--- | :--- | :--- | :---: |
| `SF-001` | Uninstalled TWAI + compile-time Standby GPIO vs. Always-installed `TWAI_MODE_LISTEN_ONLY` | **Uninstalled/Stopped TWAI (High-Z TX) + Optional `VCI_CAN_STBY_GPIO`** (`Option D1`) | Zero bus disturbance at POR/offline; no extra reinstall cycle when switching bitrates; safe no-op on bare dev boards (`GPIO_NUM_NC`). | `ADR-004` |
| `SF-002` | Opaque ESP-IDF macros vs. Explicit compile-time-verified `twai_timing_config_t` | **Explicit `twai_timing_config_t` + `_Static_assert` verification** | Guarantees 20 tq/bit, 80.0% sample point, and `SJW = 3 <= Phase_Seg2 = 4` across ESP-IDF upgrades. | `ADR-004` |
| `SF-003`, `SF-006`, `SF-008` | Dedicated `PDU_CMD_FILTER_CTRL (0x09)` + Vendor IOCTLs (`0xF001..0xF004`) vs. Packing all into `PDU_CMD_MOD_CTRL (0x08)` | **`CP_CAN_FILLER_BYTE_HANDLING = 0x000E`, `PDU_CMD_FILTER_CTRL = 0x09`, Vendor IOCTLs `0xF001..0xF004`** (`Option C1`) | Preserves header `CLL_ID` semantics for CLL-owned filters; separates ISO 22900-2 filter ops from vendor diagnostics; 100% backward compatible. | `ADR-003` |
| `SF-004` | Per-CLL `filler_byte_handling` flag in `isotp_config_t` | **Explicit `filler_byte_handling` boolean/byte in `isotp_config_t`** | Localizes DLC selection to SF, FC, and final CF in `isotp.c` with zero global state; ready for Feature 2 UDS/OBD-II link enforcement. | `ADR-003` |
| `SF-005` | Pure SJA1000 HW filter vs. Pure-C `can_filter` + TWAI `ACCEPT_ALL` vs. Hybrid super-mask | **Dedicated Pure-C `can_filter.{h,c}` + TWAI `ACCEPT_ALL` (64-frame RX FIFO)** (`Option A2`) | Zero TWAI driver restarts on live filter changes; zero mutual blocking across mixed 11/29-bit slots; identical path for Physical CAN & SimLoopback. | `ADR-001` |
| `SF-007` | Non-blocking Core 1 `can_hal_poll()` FSM vs. Dedicated Alert Task vs. FreeRTOS Timer | **Non-Blocking Core 1 `can_hal_poll()` + `esp_timer_get_time()`** (`Option B1`) | Zero extra task stack (~4 KB RAM saved); single-owner Core 1 execution eliminates TWAI teardown races; `1,000..1,010 ms` recovery accuracy. | `ADR-002` |

---

## 4. Technology Stack & Toolchain

| Layer / Tool | Choice & Version | Status (`Existing` / `New`) | Rationale / ADR |
| :--- | :--- | :---: | :--- |
| Language & Runtime | Embedded C (C99/C11) on ESP-IDF (FreeRTOS dual-core) | `Existing` | Matches repository firmware stack (`src/*.c`, zero dynamic allocation in hot paths). |
| CAN Peripheral Driver | ESP-IDF TWAI Driver (`driver/twai.h`) | `Existing` | Native ESP32 SJA1000-compatible CAN 2.0B controller driver (`ADR-001`, `ADR-002`). |
| Build System | PlatformIO (`platform = espressif32`, `framework = espidf`, `board = esp32dev`) + ESP-IDF `CMakeLists.txt` | `Existing` | Add `can_filter.c` to `src/CMakeLists.txt`. |
| Host Client & Verification | Python 3 + `pyserial` (`pc_app/dpdu_client.py`) | `Existing` | Extend existing 0xAA55 D-PDU client with filter & loopback verification helpers (`ADR-003`). |

---

## 5. Component & Sub-Component Architecture (`SF-xxx` → `COMP-xxx`)

### 5.1 Component & Sub-Component Breakdown

| Comp ID | Component / Sub-Component | Fulfilled `SF-xxx` | Action | Target File / Module Path | Single Responsibility | Depends On |
| :--- | :--- | :--- | :---: | :--- | :--- | :--- |
| `COMP-001` | VCI Hardware & Limit Config | `SF-001`, `SF-005`, `SF-007` | Modify | `src/vci_config.h` | Define `VCI_CAN_STBY_GPIO`, `VCI_CAN_STBY_ACTIVE_HIGH`, `VCI_CAN_MAX_PASS_FILTERS (16)`, `VCI_CAN_BUS_OFF_BACKOFF_MS (1000)`, `VCI_CAN_TWAI_RX_QUEUE_LEN (64)`. | — |
| `COMP-002` | CAN RX Acceptance Filter Engine | `SF-005` | Create | `src/can_filter.h`, `src/can_filter.c`, `src/CMakeLists.txt` | Pure-C, statically allocated RX filter evaluating `RTR=1` rejection, strict `IDE`, OBD-II 11/29-bit ranges, 8 CLL auto-bound response slots, 16 `PDU_FLT_PASS` slots, and counters. | `COMP-001` |
| `COMP-003` | CAN HAL (Standby, Bit-Timing, Bus-Off FSM, Filter Hook) | `SF-001`, `SF-002`, `SF-005`, `SF-007`, `SF-008` | Modify | `src/can_hal.h`, `src/can_hal.c` | Safe Boot/Offline Standby + optional Standby GPIO; compile-time-verified ISO 250k/500k bit-timing; Core 1 `can_hal_poll()` Bus-Off FSM; spinlock-guarded `can_filter` enforcement in `can_hal_recv()`; loopback fault/RX injection. | `COMP-001`, `COMP-002` |
| `COMP-004` | ISO-TP Variable-DLC Framing | `SF-004` | Modify | `src/isotp.h`, `src/isotp.c` | Apply per-CLL `filler_byte_handling` (`0` = unpadded variable DLC `2..8` / `3`, `1` = padded `DLC=8`) on outgoing SF, FC, and final CF; preserve `DLC=8` on FF & non-final CF; accept unpadded RX. | `COMP-001`, `COMP-003` |
| `COMP-005` | D-PDU Engine & Core 1 Loop Integration | `SF-001`–`SF-003`, `SF-006`–`SF-008` | Modify | `src/dpdu_protocol.h`, `src/dpdu_protocol.c`, `src/main.c` | `CP_CAN_FILLER_BYTE_HANDLING (0x000E)` ComParam; `PDU_CMD_FILTER_CTRL (0x09)` handler; CLL filter auto-bind/cleanup; `dpdu_engine_poll_bus()` Bus-Off `PDU_IT_ERROR` emission; vendor IOCTLs `0xF001..0xF004`. | `COMP-001`–`COMP-004` |
| `COMP-006` | Virtual ECU Loopback Simulator | `SF-008` | Modify | `src/ecu_sim.h`, `src/ecu_sim.c` | Record last-received frame metadata (`rx_count`, `id`, `dlc`, `is_extd`, `filler_byte`) and accept unpadded variable-DLC SF, FC, and final CF frames. | `COMP-003` |
| `COMP-007` | PC Host D-PDU Client | `SF-003`, `SF-006`, `SF-008` | Modify | `pc_app/dpdu_client.py` | Add constants and client methods for `CP_CAN_FILLER_BYTE_HANDLING`, `PDU_CMD_FILTER_CTRL`, and vendor CAN/loopback IOCTLs `0xF001..0xF004`. | Wire protocol (`COMP-005`) |

### 5.2 Requirements-to-Component Traceability Matrix

| Req ID | Priority | Sub-Functionalities (`SF-xxx`) | Components (`COMP-xxx`) | Verification Approach |
| :--- | :---: | :--- | :--- | :--- |
| `FR-001` | `Must` | `SF-001` | `COMP-001`, `COMP-003`, `COMP-005` | Boot/disconnect state query (`0xF001`), TX rejection check, code review of Standby GPIO hook |
| `FR-002` | `Must` | `SF-002` | `COMP-003`, `COMP-005` | Compile-time `_Static_assert` on 250k/500k timing + live connect/conflict test |
| `FR-003` | `Must` | `SF-003` | `COMP-005`, `COMP-007` | `SetComParam`/`GetComParam` across multiple CLLs + out-of-range NACK test |
| `FR-004` | `Must` | `SF-004` | `COMP-004`, `COMP-005`, `COMP-006` | Loopback SF/FC/Multi-Frame TX with `0xF003` last-RX DLC & filler inspection |
| `FR-005` | `Must` | `SF-005` | `COMP-002`, `COMP-003` | Synthetic RX injection (`0xF004`) of `RTR=1`, wrong `IDE`, in/out-of-range OBD-II 11/29-bit |
| `FR-006` | `Must` | `SF-005`, `SF-006` | `COMP-002`, `COMP-003`, `COMP-005`, `COMP-007` | 16-slot `PDU_FLT_PASS` registration, 17th-slot NACK, OBD-II + custom `0x612` coexistence, remove/clear/disconnect cleanup |
| `FR-007` | `Must` | `SF-007` | `COMP-003`, `COMP-005` | Loopback Bus-Off injection (`0xF002`) → `0x83` (`0x0002`/`0x0003`) + TX blocked during Bus-Off |
| `FR-008` | `Must` | `SF-007` | `COMP-001`, `COMP-003`, `COMP-005` | Timestamp delta (`>= 1,000 ms`), automatic recovery without reconnect, disconnect-during-backoff cancellation |
| `FR-009` | `Must` | `SF-008` | `COMP-003`, `COMP-005`, `COMP-006`, `COMP-007` | All `0xF001..0xF004` hooks in SimLoopback + `PDU_STATUS_INVALID_ARG` rejection in Physical CAN |
| `NFR-001` | `Must` | `SF-007` | `COMP-003`, `COMP-005` | Hardware timestamp delta between Bus-Off and recovery (`1,000 ms <= delta <= 1,100 ms`) |
| `NFR-002` | `Must` | `SF-001`, `SF-007` | `COMP-003`, `COMP-005` | Measure last-CLL disconnect / `PDUDestruct` → `OFFLINE_STANDBY` latency (`<= 100 ms`) |
| `NFR-003` | `Must` | `SF-001`, `SF-003`, `SF-004`, `SF-005`, `SF-007` | `COMP-001`–`COMP-005` | Code review confirming zero `malloc`/`free` in CAN RX/TX/filter/Bus-Off paths |
| `NFR-004` | `Must` | `SF-003`, `SF-006` | `COMP-005`, `COMP-007` | Automated latency measurement (`< 20 ms` ACK/NACK) over UART & BLE/BT Classic |
| `NFR-005` | `Must` | `SF-002`–`SF-004`, `SF-006`, `SF-008` | `COMP-003`–`COMP-007` | Full existing `pc_app/dpdu_client.py` regression suite (OBD-II 11/29-bit, MF, 8-CLL, OTA) |
| `NFR-006` | `Must` | `SF-005` | `COMP-002`, `COMP-003` | Code review (`O(16)` bounded loop) + burst loopback filter stress test |

### 5.3 Component Diagram

```mermaid
flowchart TD
    Host["COMP-007: PC Host Client (pc_app/dpdu_client.py)"]
    Main["COMP-005: main.c (Core 0 host_io_task / Core 1 vci_rt_task)"]
    DPDU["COMP-005: dpdu_protocol.{h,c} (ComParams, Filter Ctrl, IOCTLs, Bus-Off Emit)"]
    ISOTP["COMP-004: isotp.{h,c} (Variable-DLC / Padded SF, FC, CF)"]
    HAL["COMP-003: can_hal.{h,c} (Standby, ISO Timing, Bus-Off FSM, TWAI/Loopback)"]
    FLT["COMP-002: can_filter.{h,c} (Pure-C 16-Slot PDU_FLT_PASS + OBD-II + RTR Drop)"]
    SIM["COMP-006: ecu_sim.{h,c} (Virtual ECU + Last-RX Metadata)"]
    CFG["COMP-001: vci_config.h (Pins & Static Limits)"]

    Host -->|"0xAA55 Binary Wire"| Main
    Main --> DPDU
    DPDU --> ISOTP
    DPDU --> HAL
    ISOTP --> HAL
    HAL --> FLT
    SIM --> HAL
    FLT --> CFG
    HAL --> CFG
    ISOTP --> CFG
    DPDU --> CFG
```

### 5.4 Key Sequence Flows

#### Flow 1: Bus-Off Detection, TX Disable, `>= 1,000 ms` Back-Off, and Auto-Recovery (`FR-007`, `FR-008`)

```mermaid
sequenceDiagram
    participant Host as Host / PC Client
    participant Core1 as vci_rt_task (Core 1)
    participant DPDU as dpdu_protocol
    participant HAL as can_hal (Bus-Off FSM)
    participant TWAI as ESP32 TWAI / SimLoopback

    TWAI-->>HAL: TWAI_ALERT_BUS_OFF (or Sim Fault)
    Core1->>DPDU: dpdu_engine_poll_bus(state, send_fn)
    DPDU->>HAL: can_hal_poll()
    HAL->>HAL: state = BUS_OFF_BACKOFF, entered_us = T0, tx_enabled = false
    HAL-->>DPDU: bus_off_event_pending = true
    DPDU-->>Host: 0x83 PDU_IT_ERROR (PDU_ERR_EVT_PROT_ERR / PDU_ERR_CAN_BUS_OFF)

    Note over Host,HAL: During T0 .. T0 + 999 ms (TX Disabled)
    Host->>DPDU: PDU_CMD_START_COP
    DPDU->>HAL: can_hal_send()
    HAL-->>DPDU: ESP_ERR_INVALID_STATE (TX blocked)
    DPDU-->>Host: 0x83 PDU_IT_ERROR (PROT_ERR / BUS_OFF) + 0x82 PDU_COPST_FINISHED

    Note over Core1,TWAI: At T >= T0 + 1,000 ms (and >= 1 CLL Online)
    Core1->>DPDU: dpdu_engine_poll_bus()
    DPDU->>HAL: can_hal_poll()
    HAL->>TWAI: twai_initiate_recovery()
    HAL->>HAL: state = RECOVERING
    TWAI-->>HAL: TWAI_ALERT_BUS_RECOVERED
    HAL->>TWAI: twai_start()
    HAL->>HAL: state = ONLINE_NORMAL (TX re-enabled)
    Host->>DPDU: PDU_CMD_START_COP (no reconnect needed)
    DPDU->>HAL: can_hal_send() -> ESP_OK
    DPDU-->>Host: 0x81 PDU_IT_RESULT + 0x82 PDU_COPST_FINISHED
```

#### Flow 2: CAN RX Acceptance Filter Pipeline (`FR-005`, `FR-006`)

```mermaid
sequenceDiagram
    participant Bus as TWAI RX FIFO / Sim Queue
    participant HAL as can_hal_recv()
    participant FLT as can_filter_accept()
    participant ISOTP as isotp_rx_feed_frame()

    loop While remaining timeout > 0
        Bus->>HAL: Next vci_can_frame_t (id, is_extd, is_rtr, dlc, data)
        HAL->>FLT: can_filter_accept(id, is_extd, is_rtr)
        alt is_rtr == true
            FLT-->>HAL: false (rx_dropped_rtr++)
        else Matches active OBD-II 11/29-bit OR CLL auto-bound OR 16-slot PDU_FLT_PASS (strict IDE)
            FLT-->>HAL: true (rx_accepted++)
            HAL-->>ISOTP: ESP_OK + frame
        else No match
            FLT-->>HAL: false (rx_dropped_filter++)
        end
    end
```

---

## 6. Architecture & Concept Decision Records (ADRs)

### ADR-001: Dedicated Pure-C `can_filter` Module with TWAI `ACCEPT_ALL` Intake (`SF-005`)
- **Context**: `FR-005`/`FR-006` require `RTR=1` rejection, strict `IDE` matching, OBD-II 11-bit/29-bit ranges, auto-bound per-CLL response IDs, and up to 16 concurrent dynamic `PDU_FLT_PASS` slots with zero mutual blocking. ESP32 TWAI (SJA1000) provides only a single 32-bit (or dual 16-bit) hardware acceptance filter and requires driver uninstall/reinstall to modify.
- **Options Considered**:
  1. **Option A1 (Pure HW Filter)**: Zero CPU overhead, but technically infeasible for 16 mixed 11/29-bit slots and drops active sessions on update.
  2. **Option A2 (Pure-C `can_filter.{h,c}` + TWAI `ACCEPT_ALL`)**: Statically allocated 16-slot + 8-CLL software filter evaluated in `can_hal_recv()` with `rx_queue_len = 64`.
  3. **Option A3 (Hybrid HW Super-Mask + SW Filter)**: Reinstalls TWAI on filter edits (disrupting live sessions) and degenerates to `ACCEPT_ALL` under mixed 11/29-bit coexistence.
- **Decision**: **Option A2**. Guarantees zero driver restarts, zero mutual blocking, `O(16)` worst-case time (~1–2 µs at 240 MHz), and identical filtering across Physical CAN and SimLoopback.
- **Consequences**: Non-matching bus frames consume TWAI RX FIFO slots until drained by `can_hal_recv()`. Mitigated by expanding `VCI_CAN_TWAI_RX_QUEUE_LEN` from 32 to 64 and looping inside `can_hal_recv()` to immediately drain rejected frames.

### ADR-002: Non-Blocking Core 1 `can_hal_poll()` Bus-Off Recovery FSM (`SF-007`)
- **Context**: `FR-007`/`FR-008` and `NFR-001` require immediate TX disable on Bus-Off, one `PDU_IT_ERROR` per transition, a `1,000..1,100 ms` back-off, automatic recovery without Host reconnect, and immediate cancellation on `PDUDestruct` (`NFR-002`).
- **Options Considered**:
  1. **Option B1 (Core 1 `can_hal_poll()` + `esp_timer_get_time()`)**: Polled in `vci_rt_task` (`<= 10 ms`) and inside `execute_one_cop_cycle()` (`<= 5 ms` slices).
  2. **Option B2 (Dedicated FreeRTOS Alert Task)**: Costs ~3–4 KB stack RAM and introduces cross-task races with `can_hal_stop()`/`PDUDestruct`.
  3. **Option B3 (FreeRTOS Software Timer)**: Runs recovery in the Timer Service task, complicating Core 1 TWAI ownership.
- **Decision**: **Option B1**. Preserves single-owner Core 1 TWAI lifecycle, saves ~4 KB RAM, achieves `1,000..1,010 ms` timing accuracy, and unifies Physical TWAI and SimLoopback Bus-Off injection in one FSM.
- **Consequences**: `dpdu_engine_poll_bus()` must be invoked both in `vci_rt_task` and inside `execute_one_cop_cycle()`'s RX wait loop (which already iterates every `<= 5 ms`).

### ADR-003: Wire Protocol Extensions — `CP_CAN_FILLER_BYTE_HANDLING`, `PDU_CMD_FILTER_CTRL`, Vendor IOCTLs (`SF-003`, `SF-006`, `SF-008`)
- **Context**: Need backward-compatible (`NFR-005`) Host wire contracts for per-CLL padding mode (`SYS-007`), 16-slot `PDU_FLT_PASS` management (`SYS-008`), and loopback verification hooks (`FR-009`).
- **Options Considered**:
  1. **Option C1**: Add `CP_CAN_FILLER_BYTE_HANDLING = 0x000E`, CLL-scoped `PDU_CMD_FILTER_CTRL = 0x09` (`START_PASS`/`STOP`/`CLEAR`/`QUERY`), and module-scoped vendor IOCTLs `0xF001`–`0xF004` under `PDU_CMD_MOD_CTRL (0x08)`.
  2. **Option C2**: Pack filter management into `PDU_CMD_MOD_CTRL (0x08)` with `CLL_ID = 0`.
- **Decision**: **Option C1**. Keeps CLL ownership in the standard `CLL_ID` header byte for filter operations while isolating module diagnostics and loopback-only test hooks under `PDU_CMD_MOD_CTRL`.
- **Consequences**: `pc_app/dpdu_client.py` adds matching constants and helper methods; existing commands/ComParams remain untouched.

### ADR-004: Safe Boot Uninstalled TWAI + Optional Standby GPIO & Compile-Time Verified Bit-Timing (`SF-001`, `SF-002`)
- **Context**: `FR-001` requires zero dominant bits at POR and when offline, plus optional transceiver Standby GPIO; `FR-002` requires verified ISO 11898-1 / 15765-4 bit-timing at 250 kbps and 500 kbps.
- **Options Considered**:
  1. **Option D1**: Keep TWAI uninstalled while offline (TX GPIO high-Z), drive optional compile-time `VCI_CAN_STBY_GPIO` (default `GPIO_NUM_NC`), and define explicit `twai_timing_config_t` structs verified by `_Static_assert`.
  2. **Option D2**: Keep TWAI installed in `TWAI_MODE_LISTEN_ONLY` while offline.
- **Decision**: **Option D1**. Avoids redundant driver teardown/reinstall on bitrate selection, consumes minimal power while idle, and guarantees bit-timing compliance at compile time.
- **Consequences**: Enabling a physical transceiver Standby pin on custom hardware is a single `#define` change in `src/vci_config.h`.

---

## 7. Detailed Design

### 7.1 Interfaces, Contracts & Data Models

#### `COMP-001`: `src/vci_config.h` Additions
```c
/* Optional CAN Transceiver Standby GPIO (SYS-002 / FR-001)
 * Set to GPIO_NUM_NC on bare dev boards without a physical CAN transceiver.
 * Standard automotive transceivers (TJA1051T/3, MCP2562, SN65HVD230): HIGH = Standby, LOW = Normal.
 */
#define VCI_CAN_STBY_GPIO               GPIO_NUM_NC
#define VCI_CAN_STBY_ACTIVE_HIGH        1U

/* CAN Data-Link Layer Hardening Limits (SYS-008 / SYS-009) */
#define VCI_CAN_MAX_PASS_FILTERS        16U     /* Up to 16 concurrent dynamic PDU_FLT_PASS slots */
#define VCI_CAN_BUS_OFF_BACKOFF_MS      1000UL  /* Mandatory >= 1,000 ms Bus-Off recovery back-off */
#define VCI_CAN_TWAI_RX_QUEUE_LEN       64U     /* Expanded TWAI RX FIFO for 500 kbps burst traffic */
#define VCI_CAN_TWAI_TX_QUEUE_LEN       16U
```

#### `COMP-002`: `src/can_filter.h` (New Pure-C Module)
```c
#ifndef CAN_FILTER_H
#define CAN_FILTER_H

#include <stdint.h>
#include <stdbool.h>
#include "vci_config.h"

#define CAN_STD_ID_MASK         0x000007FFUL
#define CAN_EXT_ID_MASK         0x1FFFFFFFUL
#define CAN_OBD11_RESP_BASE     0x000007E8UL
#define CAN_OBD11_RESP_MASK     0x000007F8UL    /* Matches 0x7E8..0x7EF */
#define CAN_OBD29_RESP_BASE     0x18DAF100UL
#define CAN_OBD29_RESP_MASK     0x1FFFFF00UL    /* Matches 0x18DAF100..0x18DAF1FF */

typedef struct {
    bool     in_use;
    uint8_t  handle;            /* 1..16 (slot_index + 1) */
    uint8_t  owner_cll_id;      /* 1..8, or 0 for module-owned */
    bool     is_extd;           /* false = 11-bit (IDE=0), true = 29-bit (IDE=1) */
    uint32_t pattern;           /* CAN ID pattern */
    uint32_t mask;              /* CAN ID mask */
} can_pass_filter_t;

typedef struct {
    uint32_t rx_accepted;
    uint32_t rx_dropped_rtr;
    uint32_t rx_dropped_filter;
    uint8_t  active_pass_count;
} can_filter_stats_t;

void    can_filter_reset_all(void);
void    can_filter_set_cll_binding(uint8_t cll_id, uint32_t req_id, uint32_t resp_id, uint8_t addressing_type);
void    can_filter_clear_cll(uint8_t cll_id);

bool    can_filter_add_pass(uint8_t owner_cll_id, uint32_t pattern, uint32_t mask, bool is_extd, uint8_t *out_handle);
bool    can_filter_remove_pass(uint8_t owner_cll_id, uint8_t handle);
void    can_filter_clear_pass(uint8_t owner_cll_id);
uint8_t can_filter_list_pass(uint8_t owner_cll_id, can_pass_filter_t *out_list, uint8_t max_entries);

bool    can_filter_accept(uint32_t id, bool is_extd, bool is_rtr);
void    can_filter_get_stats(can_filter_stats_t *out_stats);
void    can_filter_reset_stats(void);

#endif /* CAN_FILTER_H */
```
- **Auto-Binding Rules in `can_filter_set_cll_binding()`**:
  - `cll_id` in `1..VCI_MAX_CLLS` maps to `s_cll_auto[cll_id - 1]`.
  - `resp_is_extd = (resp_id > CAN_STD_ID_MASK)`.
  - `obd11_range = true` when `(!resp_is_extd && req_id <= CAN_STD_ID_MASK)` AND (`addressing_type == 0` OR `req_id == 0x7DFUL` OR `(req_id >= 0x7E0UL && req_id <= 0x7E7UL)` OR `(resp_id >= 0x7E8UL && resp_id <= 0x7EFUL)`).
  - `obd29_range = true` when `(req_id == 0x18DB33F1UL)` OR `((req_id & 0xFFFF00FFUL) == 0x18DA00F1UL)` OR `((resp_id & CAN_OBD29_RESP_MASK) == CAN_OBD29_RESP_BASE)`.
  - Strict `IDE` enforcement: 11-bit (`!is_extd`) frames are tested only against `obd11_range`, `is_extd == false` auto-bound `resp_id`, and `is_extd == false` `PDU_FLT_PASS` slots; 29-bit (`is_extd`) frames are tested only against `obd29_range`, `is_extd == true` auto-bound `resp_id`, and `is_extd == true` `PDU_FLT_PASS` slots.

#### `COMP-003`: `src/can_hal.h` Extensions & Bit-Timing Verification
```c
typedef struct {
    uint32_t id;
    bool     is_extd;
    bool     is_rtr;            /* True for Remote Transmission Request (rejected on RX) */
    uint8_t  dlc;
    uint8_t  data[8];
} vci_can_frame_t;

typedef enum {
    CAN_BUS_STATE_OFFLINE_STANDBY = 0,
    CAN_BUS_STATE_ONLINE_NORMAL   = 1,
    CAN_BUS_STATE_BUS_OFF_BACKOFF = 2,
    CAN_BUS_STATE_RECOVERING      = 3,
} can_bus_state_t;

typedef struct {
    can_bus_state_t state;
    uint8_t         bus_mode;
    uint16_t        baud_khz;
    uint32_t        bus_off_count;
    uint32_t        recovery_count;
} can_bus_stats_t;

/* Core 1 Non-Blocking Poll & Bus-Off Event Consumption */
void            can_hal_poll(void);
bool            can_hal_consume_bus_off_event(void);
can_bus_state_t can_hal_get_state(void);
void            can_hal_get_bus_stats(can_bus_stats_t *out_stats);

/* Thread-Safe Spinlock-Guarded Filter Management Wrappers */
void            can_hal_filter_reset_all(void);
void            can_hal_filter_set_cll_binding(uint8_t cll_id, uint32_t req_id, uint32_t resp_id, uint8_t addressing_type);
void            can_hal_filter_clear_cll(uint8_t cll_id);
bool            can_hal_filter_add_pass(uint8_t owner_cll_id, uint32_t pattern, uint32_t mask, bool is_extd, uint8_t *out_handle);
bool            can_hal_filter_remove_pass(uint8_t owner_cll_id, uint8_t handle);
void            can_hal_filter_clear_pass(uint8_t owner_cll_id);
uint8_t         can_hal_filter_list_pass(uint8_t owner_cll_id, can_pass_filter_t *out_list, uint8_t max_entries);
void            can_hal_filter_get_stats(can_filter_stats_t *out_stats);

/* Loopback-Only Verification Hooks (return ESP_ERR_INVALID_ARG in PHYSICAL_CAN) */
esp_err_t       can_hal_sim_inject_bus_off(void);
esp_err_t       can_hal_sim_inject_rx_frame(const vci_can_frame_t *frame, bool eval_now, bool *out_accepted);
```
- **ISO 11898-1 / 15765-4 Verified Bit-Timing (80 MHz APB clock)**:
  - **500 kbps (default)**: `brp = 8`, `tseg_1 = 15`, `tseg_2 = 4`, `sjw = 3`, `triple_sampling = false` → `20 tq/bit`, `80.0%` sample point, `SJW = 3 <= tseg_2 (4)`.
  - **250 kbps**: `brp = 16`, `tseg_1 = 15`, `tseg_2 = 4`, `sjw = 3`, `triple_sampling = false` → `20 tq/bit`, `80.0%` sample point, `SJW = 3 <= tseg_2 (4)`.
  - Verified at compile time via `_Static_assert` on `tq_total` (`16..20`), `sample_permille` (`750..835`), and `sjw` (`3..4` and `<= tseg_2`).

#### `COMP-004`: `src/isotp.h` & `src/isotp.c` Extensions
- Add `uint8_t filler_byte_handling;` (`0` = unpadded variable DLC, `1` = padded `DLC = 8`) to `isotp_config_t`.
- Outgoing DLC calculation table:

| ISO-TP Frame Type | `filler_byte_handling == 1` (Default) | `filler_byte_handling == 0` (Unpadded) |
| :--- | :--- | :--- |
| Single Frame (`1 <= len <= 7`) | `DLC = 8`, bytes `[1+len..7] = can_filler_byte` | `DLC = 1 + len` (`2..8`), no trailing filler |
| First Frame (`len >= 8`) | `DLC = 8` | `DLC = 8` |
| Non-Final Consecutive Frame | `DLC = 8` | `DLC = 8` |
| Final Consecutive Frame (`1 <= chunk <= 7`) | `DLC = 8`, bytes `[1+chunk..7] = can_filler_byte` | `DLC = 1 + chunk` (`2..8`), no trailing filler |
| Flow Control (`CTS` / `WAIT` / `OVFLW`) | `DLC = 8`, bytes `[3..7] = can_filler_byte` | `DLC = 3`, no trailing filler |

#### `COMP-005`: Wire Protocol Contracts (`src/dpdu_protocol.h` & `src/dpdu_protocol.c`)
1. **New ComParam ID**:
   - `CP_CAN_FILLER_BYTE_HANDLING = 0x000E` (`uint32_t`, default `1`, valid `{0, 1}`; `> 1` returns `PDU_STATUS_INVALID_ARG`).
2. **New Command Opcode**: `PDU_CMD_FILTER_CTRL = 0x09`
   - `CLL_ID`: `1..8` (CLL-owned) or `0x00` (module-wide for `STOP`/`CLEAR`/`QUERY` or module-owned `START_PASS`).
   - Sub-opcodes (Payload Byte 0):
     - `0x01` (`PDU_FLT_OP_START_PASS`): Request `[0x01 | is_extd(1B: 0/1) | pattern(4B LE) | mask(4B LE)]` (10B) → ACK `[handle(1B)]` (`PDU_STATUS_NOERROR`), or NACK `PDU_ERR_COMM_PC_TO_VCI_OVERRUN (0x03)` when 16 slots are full, or `PDU_STATUS_INVALID_ARG (0x01)` on invalid arguments/ID range.
     - `0x02` (`PDU_FLT_OP_STOP`): Request `[0x02 | handle(1B)]` (2B) → ACK `[]` or NACK `PDU_STATUS_INVALID_ARG (0x01)`.
     - `0x03` (`PDU_FLT_OP_CLEAR`): Request `[0x03]` (1B) → ACK `[]`.
     - `0x04` (`PDU_FLT_OP_QUERY`): Request `[0x04]` (1B) → ACK `[count(1B) | entry_0(12B) ... entry_{n-1}(12B)]`, where each 12B entry is `[handle(1B) | owner_cll_id(1B) | is_extd(1B) | reserved(1B) | pattern(4B LE) | mask(4B LE)]`.
3. **New Vendor Module IOCTLs** (`PDU_CMD_MOD_CTRL = 0x08`, `CLL_ID = 0x00`):
   - `PDU_IOCTL_GET_CAN_STATE = 0xF001`: Request `[0x01, 0xF0]` (2B) → ACK 24B:
     `[bus_state(1B) | bus_mode(1B) | baud_khz(2B LE) | active_pass_filters(1B) | reserved(3B) | bus_off_count(4B LE) | recovery_count(4B LE) | rx_accepted(4B LE) | rx_dropped_rtr(2B LE) | rx_dropped_filter(2B LE)]`.
   - `PDU_IOCTL_SIM_INJECT_BUS_OFF = 0xF002`: Request `[0x02, 0xF0]` (2B) → ACK `[]` (SimLoopback + Online), or NACK `PDU_STATUS_INVALID_ARG (0x01)` (Physical CAN or Offline).
   - `PDU_IOCTL_SIM_GET_LAST_RX = 0xF003`: Request `[0x03, 0xF0]` (2B) → ACK 12B:
     `[rx_count(4B LE) | last_id(4B LE) | last_dlc(1B) | last_is_extd(1B) | last_filler_byte(1B) | reserved(1B)]` (rejected with `PDU_STATUS_INVALID_ARG` in Physical CAN).
   - `PDU_IOCTL_SIM_INJECT_RX_FRAME = 0xF004`: Request `[0x04, 0xF0 | id(4B LE) | is_extd(1B) | is_rtr(1B) | eval_now(1B) | dlc(1B) | data(0..8B)]` (10..18B) → ACK `[accepted(1B)]` when `eval_now == 1` or `[]` when `eval_now == 0` (enqueued to RX bus); rejected with `PDU_STATUS_INVALID_ARG` in Physical CAN or invalid `dlc > 8`.
4. **Core 1 Bus-Off Poll Helper**:
   - `void dpdu_engine_poll_bus(dpdu_vci_state_t *state, dpdu_send_pkt_fn_t send_fn);`
   - Calls `can_hal_poll()`; if `can_hal_consume_bus_off_event()` returns `true`, emits `PDU_IT_ERROR` (`0x83`) with `cll_id = 0U`, `cop_id = 0U`, `err_code = PDU_ERR_EVT_PROT_ERR (0x0002)`, `vendor_subcode = PDU_ERR_CAN_BUS_OFF (0x0003)`.
   - Called on every `vci_rt_task` iteration in `src/main.c` AND on every `<= 5 ms` RX wait slice in `execute_one_cop_cycle()`.
   - When `isotp_send_pdu()` fails while `can_hal_get_state() != CAN_BUS_STATE_ONLINE_NORMAL`, `execute_one_cop_cycle()` emits `PDU_IT_ERROR` with `PDU_ERR_EVT_PROT_ERR (0x0002)` / `PDU_ERR_CAN_BUS_OFF (0x0003)` followed by `PDU_COPST_FINISHED` (`AC-007.2`).

#### `COMP-006`: `src/ecu_sim.h` & `src/ecu_sim.c` Extensions
```c
typedef struct {
    uint32_t rx_count;
    uint32_t last_id;
    uint8_t  last_dlc;
    bool     last_is_extd;
    uint8_t  last_filler_byte;
} ecu_sim_last_rx_t;

void ecu_sim_get_last_rx(ecu_sim_last_rx_t *out_info);
```
- Records `last_id`, `last_dlc`, `last_is_extd`, `last_filler_byte = (rx.dlc == 8U) ? rx.data[7] : 0x00U`, and increments `rx_count` on every valid Tester SF, FC, and CF received by `ecu_sim_task`.
- Validates unpadded CF frames using `(1U + chunk) <= rx.dlc` rather than assuming `rx.dlc == 8`.

---

### 7.2 Maintainability & Incremental Evolution Plan

- **Incremental Extensibility (Open/Closed)**: `can_filter.{h,c}` (`COMP-002`) is a standalone, pure-C module with zero ESP-IDF/FreeRTOS dependencies. Downstream Feature 2 (`isotp-uds-complete`) can add Extended (`N_TA`) / Mixed (`N_AE`) addressing or `PDU_FLT_BLOCK` slots without modifying `can_hal.c` TWAI code. Likewise, Feature 2's per-CLL protocol selector can restrict `CP_CAN_FILLER_BYTE_HANDLING = 0` on OBD-II links in `SetComParam` validation without touching `isotp.c`.
- **Change Isolation (Blast Radius)**: TWAI hardware specifics (bit-timing, alerts, recovery, Standby GPIO) are isolated strictly inside `can_hal.c`. Loopback verification hooks are isolated behind `VCI_BUS_MODE_SIM_LOOPBACK` guards and vendor IOCTLs (`0xF001`–`0xF004`).
- **Extension Points vs. YAGNI**: `PDU_CMD_FILTER_CTRL (0x09)` uses a sub-opcode byte so `PDU_FLT_BLOCK` can plug in later without new `Msg_Type` opcodes, while avoiding speculative block-filter implementation today.
- **Coupling, Cohesion & Testability**: Dependency graph is a strict DAG (`COMP-001` ← `COMP-002` ← `COMP-003` ← `COMP-004` ← `COMP-005`). `can_filter.c` can be compiled and unit-tested directly on a host compiler if desired.

---

### 7.3 Error Handling, Edge Cases & Observability

- **Validation & Input Boundaries**:
  - `SetComParam`: `CP_CAN_FILLER_BYTE_HANDLING > 1` or `CP_CAN_FILLER_BYTE > 0xFF` → `PDU_STATUS_INVALID_ARG`, preserving prior value.
  - `PDU_CMD_FILTER_CTRL`: `is_extd > 1`, 11-bit `pattern`/`mask > 0x7FF`, 29-bit `pattern`/`mask > 0x1FFFFFFF`, or unknown `handle` → `PDU_STATUS_INVALID_ARG`; 17th active slot → `PDU_ERR_COMM_PC_TO_VCI_OVERRUN`.
  - Loopback IOCTLs (`0xF002`–`0xF004`) invoked in `VCI_BUS_MODE_PHYSICAL_CAN` → `PDU_STATUS_INVALID_ARG` with zero side effects on TWAI.
- **Failure Modes & Recovery**:
  - Repeated Bus-Off on a shorted bus: each entry emits at most one `PDU_IT_ERROR` (`PDU_ERR_EVT_PROT_ERR` / `PDU_ERR_CAN_BUS_OFF`) and starts a fresh `>= 1,000 ms` back-off.
  - Disconnect / `PDUDestruct` during Bus-Off back-off: `can_hal_stop()` immediately cancels the recovery timer, resets Bus-Off flags, stops TWAI, and asserts Standby GPIO.
- **Observability**: `PDU_IOCTL_GET_CAN_STATE (0xF001)` exposes live bus state, active filter count, Bus-Off/recovery counters, and accepted/dropped RX counters without disturbing UART0 binary framing.

---

### 7.4 Security & NFR Realization

- **`NFR-001` (`1,000..1,100 ms` Bus-Off back-off)**: `vci_rt_task` wakes every `<= 10 ms` and COP wait loops slice every `<= 5 ms`, polling `esp_timer_get_time()` against `1,000,000 us` for `1,000..1,010 ms` recovery initiation.
- **`NFR-002` (`<= 100 ms` Offline Standby transition)**: `dpdu_engine_destruct_all()` and last-CLL `PDU_CMD_DISCONNECT` synchronously invoke `can_hal_stop()` (`< 2 ms`).
- **`NFR-003` (Zero dynamic allocation)**: All 16 `PDU_FLT_PASS` slots, 8 auto-bound CLL slots, Bus-Off FSM state, and per-CLL ComParams reside in static `.bss`.
- **`NFR-004` (`< 20 ms` ACK/NACK)**: `SetComParam`, `GetComParam`, `PDU_CMD_FILTER_CTRL`, and IOCTLs execute on Core 0 under microsecond spinlocks with zero blocking I/O.
- **`NFR-005` (Backward compatibility)**: All CLLs default to `CP_CAN_FILLER_BYTE_HANDLING = 1` (`DLC = 8`, `0xCC`) and auto-bind OBD-II/response IDs on `PDU_CMD_CONNECT`.
- **`NFR-006` (`O(16)` RX filter boundedness)**: `can_filter_accept()` performs at most 8 CLL checks + 16 pass-slot bitmask checks with zero loops over dynamic structures.

---

## 8. Implementation Plan

| Task ID | Description | Component (`COMP-xxx`) | Target Files | Depends On | Traces To (`SF`/`FR`/`NFR`) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `TASK-001` | Add Standby GPIO hook (`VCI_CAN_STBY_GPIO = GPIO_NUM_NC`), `VCI_CAN_MAX_PASS_FILTERS (16)`, `VCI_CAN_BUS_OFF_BACKOFF_MS (1000)`, and `VCI_CAN_TWAI_RX_QUEUE_LEN (64)`. | `COMP-001` | `src/vci_config.h` | — | `SF-001`, `SF-005`, `SF-007`, `FR-001`, `FR-006`, `FR-008`, `NFR-003` |
| `TASK-002` | Implement pure-C `can_filter.{h,c}` (RTR drop, strict IDE, OBD-II 11/29-bit ranges, 8 CLL auto-bind slots, 16 `PDU_FLT_PASS` slots, stats) and register `can_filter.c` in `src/CMakeLists.txt`. | `COMP-002` | `src/can_filter.h`, `src/can_filter.c`, `src/CMakeLists.txt` | `TASK-001` | `SF-005`, `FR-005`, `FR-006`, `NFR-003`, `NFR-006` |
| `TASK-003` | Harden `can_hal.{h,c}`: `OFFLINE_STANDBY` lifecycle + optional Standby GPIO, compile-time-verified ISO 250k/500k bit-timing, `can_hal_poll()` Bus-Off FSM (`>= 1,000 ms` back-off + auto-recovery), spinlock-guarded filter integration in `can_hal_recv()`, and loopback fault/RX injection hooks. | `COMP-003` | `src/can_hal.h`, `src/can_hal.c` | `TASK-002` | `SF-001`, `SF-002`, `SF-005`, `SF-007`, `SF-008`, `FR-001`, `FR-002`, `FR-005`–`FR-009`, `NFR-001`–`NFR-003`, `NFR-006` |
| `TASK-004` | Extend `isotp.{h,c}` with `filler_byte_handling` in `isotp_config_t` for padded `DLC = 8` vs. unpadded variable-DLC (`2..8` / `3`) SF, FC, and final CF TX, and verify unpadded RX handling. | `COMP-004` | `src/isotp.h`, `src/isotp.c` | `TASK-003` | `SF-004`, `FR-004`, `NFR-003`, `NFR-005` |
| `TASK-005` | Extend `ecu_sim.{h,c}` with `ecu_sim_get_last_rx()` metadata capture (`rx_count`, `id`, `dlc`, `is_extd`, `filler_byte`) and unpadded variable-DLC SF/FC/CF support. | `COMP-006` | `src/ecu_sim.h`, `src/ecu_sim.c` | `TASK-003` | `SF-008`, `FR-004`, `FR-009` |
| `TASK-006` | Extend `dpdu_protocol.{h,c}` and `src/main.c`: `CP_CAN_FILLER_BYTE_HANDLING (0x000E)`, `PDU_CMD_FILTER_CTRL (0x09)`, CLL filter auto-bind/cleanup, `dpdu_engine_poll_bus()` Bus-Off `PDU_IT_ERROR` reporting (`0x0002`/`0x0003`), and vendor IOCTLs `0xF001..0xF004`. | `COMP-005` | `src/dpdu_protocol.h`, `src/dpdu_protocol.c`, `src/main.c` | `TASK-004`, `TASK-005` | `SF-001`–`SF-003`, `SF-006`–`SF-008`, `FR-001`–`FR-009`, `NFR-001`–`NFR-005` |
| `TASK-007` | Update `pc_app/dpdu_client.py` with `CP_CAN_FILLER_BYTE_HANDLING`, `PDU_CMD_FILTER_CTRL`, and `PDU_IOCTL_GET_CAN_STATE` / loopback verification helper methods. | `COMP-007` | `pc_app/dpdu_client.py` | `TASK-006` | `SF-003`, `SF-006`, `SF-008`, `FR-003`, `FR-006`, `FR-009`, `NFR-005` |

---

## 9. Open Design Questions / Assumptions

None — all architectural trade-offs (`ADR-001`–`ADR-004`) and component boundaries (`COMP-001`–`COMP-007`) were confirmed during Stage 1 review. Ready for final design sign-off before handoff to **SW Implementer (`sw-implementer`)**.
