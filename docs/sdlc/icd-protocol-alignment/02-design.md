# Architecture & Design Specification: Host–VCI ICD v1.1 Wire-Protocol Alignment (`icd-protocol-alignment`)

- **Feature Slug**: `icd-protocol-alignment`
- **Owner**: `sw-designer`
- **Status**: `Approved`
- **Version**: `1.0`
- **Last Updated**: `2026-12-02`
- **Upstream Spec**: [01-requirements.md](./01-requirements.md) (`Status: Approved`)
- **Authoritative Wire Reference**: [HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md)

---

## 1. Design Overview

This design specifies the clean-break migration of the ESP32-OBD-VCI firmware (`src/`), its companion PC host tools (`pc_app/`), and automated verification suites (`tests/`) from the legacy binary protocol to the locked **Host–VCI ICD v1.1** wire specification. The architecture preserves the existing ESP32 dual-core deterministic design (Core 0 Host I/O & FOTA, Core 1 Real-Time 8-CLL D-PDU/ISO-TP/CAN, zero dynamic heap in hot paths) while centralizing wire-boundary invariants into three small, auditable seams: (1) a mandatory `dpdu_emit_cmd_ack()` helper that prepends `Echo_Msg_Type (1B)` to every `0x80` ACK/NACK across both D-PDU and FOTA handlers, (2) a universal Bit-31 `IDE` encoder/decoder bridging wire CAN IDs with explicit `bool is_extd` fields in `can_filter.{h,c}` and `isotp.{h,c}`, and (3) an explicit 3-state CLL lifecycle FSM (`UNCREATED` / `OFFLINE` / `ONLINE` with derived `COMM_STARTED`) and direct slot-indexed `SET_FILTER (0x21)` table. Deferred features (ISO-TP Extended/Mixed runtime, TesterPresent runtime, HMAC-SHA256 auth, ECDSA FOTA, and K-Line) are cleanly isolated via validate-and-store ComParam fields, `0x01 PDU_ERR_FCT_NOT_SUPPORTED` dispatch stubs, and a dedicated FOTA verification seam so Features 3–7 can plug in incrementally without reworking the wire layer.

---

## 2. Functional Decomposition (`FR`/`NFR` → `SF-xxx`)

| Sub-Func ID | Parent Req (`FR`/`NFR`) | Name | Granular Responsibility | Inputs → Outputs |
| :--- | :--- | :--- | :--- | :--- |
| `SF-001` | `FR-001`, `NFR-001`, `NFR-002`, `NFR-003`, `NFR-005` | **Wire Framing, Centralized `Echo_Msg_Type` ACK Emitter & 4,104 B Payload Support** | Expand max payload to `4,104 B` (`9 B + 4,095 B`), enforce CRC16-CCITT framing, and route 100% of `0x80` ACKs through `dpdu_emit_cmd_ack()` with `Echo_Msg_Type (1B)` and ICD status codes (`0x00`–`0x08`). | Raw UART/BT bytes → Validated `dpdu_frame_t`; Command result → Framed `0x80` ACK/NACK with `Payload[0] == Echo_Msg_Type` |
| `SF-002` | `FR-001`, `FR-006`, `FR-007`, `FR-008`, `FR-009` | **Universal Bit-31 `IDE` Encoding/Decoding Across CAN ID Boundaries** | Decode wire 32-bit CAN IDs (`Bit 31 = IDE`) with strict unused-bit validation, propagate explicit `bool is_extd` through `can_filter` and `isotp`, and re-encode Bit 31 on `0x81 PDU_IT_RESULT`. | Wire `uint32_t` CAN ID ↔ `(raw_id, bool is_extd)` or `PDU_ERR_INVALID_PARAMETERS (0x02)` |
| `SF-003` | `FR-002`, `FR-003`, `FR-011`, `NFR-004` | **Module Identity (`0x01`), Standard/Vendor IOCTLs (`0x02`) & Safe Boot (`0xF005`)** | Implement `MOD_GET_VERSION (0x01)` 40 B ACK, `MOD_IOCTL (0x02)` (`0x0001` ReadVBATT, `0x0002` GetCableID, `0x0003`/`0x0004` → `0x01`, vendor `0xF001`–`0xF005`), and boot default `PHYSICAL_CAN` in `OFFLINE_STANDBY`. | `0x01`/`0x02` command → `0x80` ACK with identity/IOCTL payload or NACK |
| `SF-004` | `FR-004`, `FR-009`, `NFR-002` | **Compact `GET_STATUS (0x05)` & Async Event Alignment (`0x81`, `0x82`, `0x83`)** | Implement `GET_STATUS (0x05)` returning `[Echo(0x05) \| Status(2B) \| Timestamp_us(4B)]`, and align all `0x82 PDU_IT_STATUS` (`0x8000`–`0x8013`) and `0x83 PDU_IT_ERROR` (`0x9001`–`0x9003`, `Vendor_SubCode 0x0000`–`0x000C`) emissions. | Status query / Bus or ISO-TP fault → ICD-exact `0x80`/`0x82`/`0x83` frames |
| `SF-005` | `FR-005`, `FR-011`, `NFR-004` | **Explicit 4-Command CLL Lifecycle State Machine (`0x10`–`0x13`)** | Manage up to 8 CLLs across `UNCREATED` → `OFFLINE` → `ONLINE` (`CLL_CREATE 0x10`, `CLL_CONNECT 0x11`, `CLL_DISCONNECT 0x12`, `CLL_DESTROY 0x13`), baudrate locking, filter cleanup, and `0x03`/`0x04` K-Line rejection (`0x01`). | `0x10`–`0x13` commands / BT disconnect → CLL state transitions + `0x80` ACK + `0x82` status events |
| `SF-006` | `FR-006`, `FR-011`, `NFR-005` | **ICD ComParam Registry, Validation & Vendor Wireless Telemetry (`0x20`, `0x22`)** | Remap all CAN/All ComParams (`0x0001`–`0x0034`) to ICD v1.1 IDs, defaults, and ranges; validate-and-store deferred CAN/UDS/TesterPresent ComParams; reject K-Line (`0x0040`–`0x004B`) with `0x01`; retain read-only `0xF001`–`0xF00A` / `0xF011`–`0xF01A`. | `0x20`/`0x22` commands → Updated CLL ComParam or `[Echo(0x22) \| Param_ID(2B) \| Value(4B)]` |
| `SF-007` | `FR-007`, `NFR-003` | **Direct Slot-Indexed RX Pass Filter Engine (`SET_FILTER 0x21`, Slots `0..15`)** | Address slots `0..15` directly with `Filter_Type` (`0=Disable`, `1=Pass`), Bit-31 `IDE` mask/pattern semantics, per-CLL ownership enforcement, and automatic cleanup on `CLL_DESTROY`. | `0x21` 10 B payload → Updated `s_pass_slots[0..15]` + `0x80` ACK/NACK |
| `SF-008` | `FR-008`, `NFR-003` | **ComPrimitive Alignment (`0x30` 9 B Header, `NumSend=0` Infinite, `0x31` `COP_ID=0xFF`)** | Parse leading `Prim_Type (1B: 1=Send, 2=SendRecv)`, treat `NumSend == 0` as Infinite cyclic TX, enforce 4-slot queue overrun (`0x04`), and support `CANCEL_COM_PRIMITIVE (0x31)` with `COP_ID == 0xFF` (cancel all on CLL). | `0x30`/`0x31` commands → Admitted/cancelled COP slots + `0x80`/`0x81`/`0x82`/`0x83` |
| `SF-009` | `FR-010`, `NFR-003` | **Transitional FOTA Wire Alignment (`0x70`–`0x73`, `1024 B` Cap, 96 B `FOTA_VERIFY`)** | Align `FOTA_BEGIN (0x70)` (`6 B`), `FOTA_DATA (0x71)` (`<= 1024 B` on BTC & BLE), `FOTA_VERIFY (0x72)` (`96 B` `[ECDSA_Sig(64B) \| SHA256(32B)]`), `FOTA_ABORT (0x73)`, and ICD error codes (`0x00`/`0x02`/`0x03`/`0x05`/`0x06`/`0x07`). | `0x70`–`0x73` commands → Staged flash image, SHA-256 verification, 500 ms deferred reboot |
| `SF-010` | `FR-012`, `NFR-005` | **PC Host Clients & Automated Test Suite ICD v1.1 Cutover** | Update `pc_app/` libraries/CLIs and `tests/*.py` to use ICD v1.1 constants exclusively, enforce `Echo_Msg_Type` checking on every `0x80` ACK, use explicit `CLL_CREATE`/`CLL_CONNECT` and `0xF005` loopback mode. | Host API calls / test runner → ICD v1.1 wire frames & 100% green verification |

---

## 3. Concept Selection & Mapping (`SF-xxx` → Concept)

| Sub-Func ID | Concepts Evaluated | Selected Concept | Rationale & Maintainability Impact | ADR |
| :--- | :--- | :--- | :--- | :---: |
| `SF-001` | Shared `dpdu_emit_cmd_ack()` helper vs. per-handler `Echo_Msg_Type` prepending | **Shared `dpdu_emit_cmd_ack()` helper** | Makes missing `Echo_Msg_Type` structurally impossible across `dpdu_protocol.c` and `ota_manager.c`; enforces 64 B ACK cap with zero heap allocation. | `ADR-001` |
| `SF-002`, `SF-007` | Explicit `is_extd` + `ide_enforced` decoded at wire boundary vs. storing Bit 31 raw everywhere | **Explicit `is_extd` + `ide_enforced` with wire-boundary codec** | Correctly handles 29-bit CAN IDs `<= 0x7FF` and `Mask_ID` Bit-31 don't-care without polluting `vci_can_frame_t` or `ecu_sim.c`. | `ADR-002` |
| `SF-005`, `SF-003` | 3-state `dpdu_cll_state_t` enum + derived `COMM_STARTED` vs. independent boolean flags | **3-state `dpdu_cll_state_t` + derived `COMM_STARTED`** | Eliminates impossible state combinations and keeps `0x8002 CLL_COMM_STARTED` always synchronized with `cop_count > 0`. | `ADR-003` |
| `SF-001`, `SF-008` | Bump `VCI_MAX_PACKET_PAYLOAD` to `4,104 B` reusing existing `s_mf_pool[2]` vs. capping N-PDU at 4,094 B | **Bump to `4,104 B` & `DPDU_CMD_INLINE_MAX = 73 B`** | Reuses existing `9 + 4,095 = 4,104 B` contiguous `.bss` buffer in `isotp.c` with zero added RAM. | `ADR-004` |
| `SF-009` | Wire-exact `0x70`–`0x73` with `ota_verify_signature_and_hash()` seam vs. inline verify logic | **Wire-exact `0x70`–`0x73` + isolated verification seam** | Meets ICD v1.1 immediately (`1024 B` chunk cap, 96 B `FOTA_VERIFY`) and isolates Feature 6 ECDSA P-256 + SVN anti-rollback to one function. | `ADR-005` |

---

## 4. Technology Stack & Toolchain

Brownfield repository — no new external dependencies or build tools are introduced.

| Layer / Tool | Choice & Version | Status | Rationale / ADR |
| :--- | :--- | :---: | :--- |
| Firmware Language & RTOS | C11 / ESP-IDF FreeRTOS (ESP32-D0WD-V3 dual-core) | `Existing` | Deterministic static `.bss` memory, zero heap in Core 0/1 hot paths (`NFR-003`). |
| Crypto / Flash APIs | ESP-IDF `esp_ota_ops.h`, `psa/crypto.h` (SHA-256), `esp_mac.h` | `Existing` | Already linked for FOTA SHA-256 and eFuse/BT MAC reads. |
| Firmware Build System | PlatformIO (`pio run`, `pio run -t upload`) | `Existing` | Established repository build and flash workflow. |
| Host Client Language | Python 3 (`pyserial`, `bleak`, `dbus-fast`, `pytest`) | `Existing` | Established PC app & HIL test stack (`pc_app/`, `tests/`). |
| Pure-C Host Unit Tests | `gcc` with `-DCAN_FILTER_HOST_TEST` | `Existing` | Fast host-side verification of `can_filter.c` slot & Bit-31 `IDE` logic. |

---

## 5. Component & Sub-Component Architecture (`SF-xxx` → `COMP-xxx`)

### 5.1 Component & Sub-Component Breakdown

| Comp ID | Component / Sub-Component | Fulfilled `SF-xxx` | Action | Target File / Module Path | Single Responsibility | Depends On |
| :--- | :--- | :--- | :---: | :--- | :--- | :--- |
| `COMP-001` | **Config & Wire Constants** | `SF-001`, `SF-003`, `SF-004`, `SF-006`, `SF-009` | Modify | `src/vci_config.h`, `src/dpdu_protocol.h` | Single-source ICD v1.1 opcodes, status/error/subcode enums, ComParam IDs, `VCI_MAX_PACKET_PAYLOAD=4104`, `VCI_OTA_MAX_CHUNK_SIZE=1024`, vendor `0xF0xx` constants, and public wire helper declarations. | — |
| `COMP-002` | **D-PDU Protocol Engine** | `SF-001`–`SF-006`, `SF-008` | Modify | `src/dpdu_protocol.c`, `src/main.c` | Centralized `dpdu_emit_cmd_ack()`, Bit-31 `IDE` codec, `MOD_GET_VERSION`, `MOD_IOCTL` (`0x0001`/`0x0002`/`0xF001`–`0xF005`), `GET_STATUS`, 4-cmd CLL FSM, ComParam registry, `0x30`/`0x31` COP handling, ICD `0x81`–`0x83` emission, `0x01` deferred rejections, and `main.c` CRC error subcode alignment. | `COMP-001`, `COMP-003`, `COMP-004`, `COMP-005` |
| `COMP-003` | **CAN Filter & HAL Boundary** | `SF-002`, `SF-003`, `SF-007` | Modify | `src/can_filter.h`, `src/can_filter.c`, `src/can_hal.h`, `src/can_hal.c` | Direct slot `0..15` pass-filter table with `ide_mask`/`ide_pattern` and per-CLL ownership; safe boot default `VCI_BUS_MODE_PHYSICAL_CAN` in `OFFLINE_STANDBY`; spinlock wrappers in `can_hal`. | `COMP-001` |
| `COMP-004` | **ISO-TP `IDE` Propagation** | `SF-002`, `SF-008` | Modify | `src/isotp.h`, `src/isotp.c` | Explicit `bool req_is_extd` / `resp_is_extd` / `rx_is_extd` propagation (replacing `id > 0x7FFU` heuristic) so Bit-31 `IDE` round-trips cleanly across TX/FC/RX and `0x81 PDU_IT_RESULT`. | `COMP-001`, `COMP-003` |
| `COMP-005` | **Transitional FOTA Manager** | `SF-001`, `SF-009` | Modify | `src/ota_manager.h`, `src/ota_manager.c` | ICD `0x70`–`0x73` FOTA FSM calling `dpdu_emit_cmd_ack()`, `1024 B` chunk cap for BTC & BLE, `6 B` `FOTA_BEGIN`, `96 B` `FOTA_VERIFY` with `ota_verify_signature_and_hash()` seam, and ICD status codes (`0x00`/`0x02`/`0x03`/`0x05`/`0x06`/`0x07`). | `COMP-001`, `COMP-002` *(link-time `dpdu_emit_cmd_ack`)* |
| `COMP-006.1` | **PC Core D-PDU Client Library** | `SF-010` | Modify | `pc_app/dpdu_client.py` | Single-source ICD v1.1 Python constants, `4,104 B` max payload, mandatory `Echo_Msg_Type` assertion in `send_and_recv_ack()`, explicit CLL lifecycle helpers, Bit-31 `IDE` helpers, `0xF005` `set_bus_mode()`. | Wire contract |
| `COMP-006.2` | **PC Interactive, BT & OTA Apps** | `SF-010` | Modify | `pc_app/obd_scanner_app.py`, `pc_app/bt_classic_client.py`, `pc_app/vci_ota.py`, `pc_app/vci_fw_update.py`, `pc_app/test_vci_ota.py` | Async BLE/BT Classic ICD v1.1 client methods, `MOD_GET_VERSION (0x01)` parser, ICD `0x70`–`0x73` FOTA framing (`6 B` begin, `<=1024 B` chunks, `96 B` verify with 64 B zero-padded placeholder sig + 32 B SHA-256). | `COMP-006.1` |
| `COMP-006.3` | **Automated Verification Suites** | `SF-010` | Modify | `tests/*.py` *(and host C filter unit test)* | Update all HIL & unit test suites to ICD v1.1 opcodes, explicit `CLL_CREATE`/`CLL_CONNECT`, `0xF005` loopback mode setup, `NumSend=0` infinite cyclic polling, and `Echo_Msg_Type` verification. | `COMP-006.1`, `COMP-006.2` |

### 5.2 Requirements-to-Component Traceability Matrix

| Req ID | Priority | Sub-Functionalities (`SF-xxx`) | Components (`COMP-xxx`) | Verification Approach |
| :--- | :---: | :--- | :--- | :--- |
| `FR-001` | `Must` | `SF-001`, `SF-002` | `COMP-001`, `COMP-002`, `COMP-004`, `COMP-005` | Protocol conformance & HIL CRC/IDE tests |
| `FR-002` | `Must` | `SF-003` | `COMP-001`, `COMP-002` | Live `MOD_GET_VERSION (0x01)` 40 B payload test |
| `FR-003` | `Must` | `SF-003` | `COMP-001`, `COMP-002`, `COMP-003` | Live `MOD_IOCTL (0x02)` `0x0001`/`0x0002`/`0xF001`–`0xF005` tests |
| `FR-004` | `Must` | `SF-004` | `COMP-001`, `COMP-002` | Live `GET_STATUS (0x05)` CLL & COP state query tests |
| `FR-005` | `Must` | `SF-005` | `COMP-001`, `COMP-002`, `COMP-003` | Live `0x10`–`0x13` lifecycle + baudrate conflict + filter cleanup tests |
| `FR-006` | `Must` | `SF-002`, `SF-006` | `COMP-001`, `COMP-002` | Live `0x20`/`0x22` default, range, deferred echo & `0xF0xx` telemetry tests |
| `FR-007` | `Must` | `SF-002`, `SF-007` | `COMP-001`, `COMP-002`, `COMP-003` | Host C unit tests + live `SET_FILTER (0x21)` slot/IDE/ownership tests |
| `FR-008` | `Must` | `SF-002`, `SF-008` | `COMP-001`, `COMP-002`, `COMP-004` | Live `0x30`/`0x31` Send, SendRecv, `NumSend=0`, overrun `0x04`, `COP_ID=0xFF` |
| `FR-009` | `Must` | `SF-002`, `SF-004` | `COMP-001`, `COMP-002`, `COMP-004` | Live `0x81`/`0x82`/`0x83` timeout, Bus-Off, SN mismatch, overflow tests |
| `FR-010` | `Must` | `SF-001`, `SF-009` | `COMP-001`, `COMP-005` | Live BT Classic & BLE FOTA `0x70`–`0x73` + negative error code tests |
| `FR-011` | `Must` | `SF-003`, `SF-005`, `SF-006` | `COMP-001`, `COMP-002` | Live `0x01` NACK tests for `0x03`/`0x04`, K-Line protocols/IOCTLs/ComParams |
| `FR-012` | `Must` | `SF-010` | `COMP-006.1`, `COMP-006.2`, `COMP-006.3` | Full `pc_app/` & `tests/` execution against live ESP32 |
| `NFR-001` | `Must` | `SF-001` | `COMP-002`, `COMP-005` | Hardware `<= 20 ms` ACK latency measurement across transports |
| `NFR-002` | `Must` | `SF-001`–`SF-009` | `COMP-001`–`COMP-006` | Wire byte-level conformance audit against `HOST_VCI_ICD_v1.1.md` |
| `NFR-003` | `Must` | `SF-001`, `SF-007`, `SF-008`, `SF-009` | `COMP-001`–`COMP-005` | Code review (zero `malloc`/`free`) + 4,095 B N-PDU boundary test |
| `NFR-004` | `Must` | `SF-003`, `SF-005` | `COMP-002`, `COMP-003` | Post-POR `0xF001` query verifying `PHYSICAL_CAN` + `OFFLINE_STANDBY` |
| `NFR-005` | `Should` | `SF-001`, `SF-006`, `SF-010` | `COMP-001`, `COMP-006.1` | Code review verifying zero magic numbers |

### 5.3 Component Diagram

```mermaid
flowchart TD
    HostApp["COMP-006.2 / 006.3: PC Apps & HIL Test Suites"] --> HostLib["COMP-006.1: pc_app/dpdu_client.py"]
    HostLib -- "0xAA55 ICD v1.1 Binary Frames (UART / BT SPP / BLE NUS)" --> MainIO["Core 0: main.c Stream Parsers & TX Mutex"]

    MainIO --> COMP002["COMP-002: D-PDU Protocol Engine (dpdu_protocol.c)"]
    COMP002 --> COMP005["COMP-005: Transitional FOTA Manager (ota_manager.c)"]
    COMP002 --> COMP004["COMP-004: ISO-TP Layer (isotp.c)"]
    COMP002 --> COMP003["COMP-003: CAN Filter & HAL (can_filter.c / can_hal.c)"]
    COMP004 --> COMP003

    COMP002 -. "uses constants & types" .-> COMP001["COMP-001: vci_config.h / dpdu_protocol.h"]
    COMP003 -. "uses constants" .-> COMP001
    COMP004 -. "uses constants" .-> COMP001
    COMP005 -. "uses constants + dpdu_emit_cmd_ack()" .-> COMP001
```

### 5.4 Key Sequence Flows

#### Flow A: Explicit CLL Lifecycle (`0x10`–`0x13`) & Diagnostic `SendRecv` (`0x30`)
```mermaid
sequenceDiagram
    participant Host as Host App / dpdu_client.py
    participant C0 as Core 0 (dpdu_protocol.c)
    participant C1 as Core 1 (vci_rt_task / isotp / can_hal)

    Host->>C0: CLL_CREATE (0x10, CLL=1, [0x01 OBD_CAN])
    C0-->>Host: 0x80 ACK (Status=0x00, [0x10])
    Host->>C0: SET_FILTER (0x21, CLL=1, [Slot=0, Type=1, Mask, Pat])
    C0-->>Host: 0x80 ACK (Status=0x00, [0x21])
    Host->>C0: CLL_CONNECT (0x11, CLL=1, 0B)
    C0->>C1: can_hal_start(bus_mode, 500 kHz)
    C0-->>Host: 0x80 ACK (Status=0x00, [0x11])
    C0-->>Host: 0x82 PDU_IT_STATUS (CLL=1, 0x8001 CLL_ONLINE)

    Host->>C0: START_COM_PRIMITIVE (0x30, CLL=1, COP=1, [Prim=2, NumSend=1, NumRecv=1, Cycle=0, CAN_ID, N-PDU])
    alt Queue < 4 Slots
        C0-->>Host: 0x80 ACK (Status=0x00, [0x30])
        C0->>C1: Notify vci_rt_task
        C1-->>Host: 0x82 PDU_IT_STATUS (CLL=1, COP=1, 0x8011 COP_EXECUTING)
        C1->>C1: isotp_send_pdu() + isotp_rx_feed_frame()
        C1-->>Host: 0x81 PDU_IT_RESULT (CLL=1, COP=1, [TS | RX_ID|IDE | 0x00 | N-PDU])
        C1-->>Host: 0x82 PDU_IT_STATUS (CLL=1, COP=1, 0x8012 COP_FINISHED)
    else Queue Full (4 Slots)
        C0-->>Host: 0x80 NACK (Status=0x04 OVERRUN, [0x30])
    end

    Host->>C0: CLL_DESTROY (0x13, CLL=1, 0B)
    C0->>C1: Cancel COPs, clear CLL filters, can_hal_stop() if last
    C0-->>Host: 0x82 PDU_IT_STATUS (CLL=1, 0x8000 CLL_OFFLINE)
    C0-->>Host: 0x80 ACK (Status=0x00, [0x13])
```

#### Flow B: Transitional FOTA (`0x70`–`0x73`)
```mermaid
sequenceDiagram
    participant Host as PC OTA Client (vci_ota.py)
    participant C0 as Core 0 (ota_manager.c)

    Host->>C0: FOTA_BEGIN (0x70, CLL=0, [Image_Size(4B) | SVN(2B)])
    alt Encrypted BT & online_cll_count == 0
        C0-->>Host: 0x80 ACK (Status=0x00, [0x70 | 1024(2B) | Slot_Size(4B)])
    else Unencrypted or CLL Online
        C0-->>Host: 0x80 NACK (Status=0x05 or 0x03, [0x70])
    end

    loop For each chunk <= 1024 B
        Host->>C0: FOTA_DATA (0x71, [Offset(4B) | Chunk])
        alt Offset == Next_Expected & Flash OK
            C0-->>Host: 0x80 ACK (Status=0x00, [0x71 | Next_Offset(4B)])
        else Offset Mismatch
            C0-->>Host: 0x80 NACK (Status=0x06 FOTA_OFFSET, [0x71])
        else Size > 1024 B or Flash Error
            C0-->>Host: 0x80 NACK (Status=0x07 FOTA_FLASH, [0x71])
        end
    end

    Host->>C0: FOTA_VERIFY (0x72, [ECDSA_Sig(64B) | SHA256(32B)])
    alt Trailing SHA-256 Matches & esp_ota_end OK
        C0-->>Host: 0x80 ACK (Status=0x00, [0x72])
        Note over C0: 500 ms timer -> esp_restart()
    else SHA-256 Mismatch / Incomplete
        C0-->>Host: 0x80 NACK (Status=0x05 SIG_FAIL, [0x72])
    end
```

---

## 6. Architecture & Concept Decision Records (ADRs)

### ADR-001: Centralized `dpdu_emit_cmd_ack()` Helper for Mandatory `Echo_Msg_Type`
- **Context**: ICD v1.1 requires every `0x80 CMD_ACK_NACK` packet across both `dpdu_protocol.c` and `ota_manager.c` to carry `Echo_Msg_Type (1B)` as `Payload[0]`, followed by `0..64` bytes of return data (`SF-001`, `FR-001`, `NFR-002`, `NFR-003`).
- **Options Considered**:
  1. **Option A (Selected)**: Introduce a single public helper `dpdu_emit_cmd_ack(send_fn, echo_msg_type, cll_id, cop_id, status, data, data_len)` in `dpdu_protocol.{h,c}` using a stack-local `uint8_t buf[65]` buffer; remove raw `emit_ack` and `ota_emit_ack`.
     - *Pros*: Compile-time guarantee that zero ACK/NACK paths omit `Echo_Msg_Type`; enforces the 64 B cap; zero heap allocation.
     - *Cons*: Requires updating existing ACK call sites in `dpdu_protocol.c` and `ota_manager.c`.
  2. **Option B**: Manually prepend `Echo_Msg_Type` inside each handler's response buffer.
     - *Pros*: No cross-module helper.
     - *Cons*: High defect risk across 40+ error/success branches.
- **Decision**: Adopt **Option A**.
- **Consequences**: All future commands (including Feature 5 `AUTH_START`/`AUTH_CHECK` and Feature 7 K-Line IOCTLs) automatically conform to `0x80` ACK framing.

### ADR-002: Wire-Boundary Bit-31 `IDE` Codec & Direct Slot-Indexed `can_filter.c`
- **Context**: Legacy `isotp.c` and `can_filter.c` inferred 29-bit frames via `(id > 0x7FFU)` and allocated filter handles dynamically (`1..16`). ICD v1.1 mandates universal Bit-31 (`0x80000000`) `IDE` encoding across CAN IDs and direct slot addressing (`0..15`) in `SET_FILTER (0x21)` where Bit 31 of `Mask_ID` controls whether `IDE` is enforced (`SF-002`, `SF-007`, `FR-001`, `FR-007`).
- **Options Considered**:
  1. **Option A (Selected)**: Decode Bit 31 at the wire boundary via `dpdu_decode_wire_can_id()`, store explicit `bool is_extd` in `isotp_config_t`/`isotp_rx_ctx_t` and `uint8_t ide_mask`/`ide_pattern` in `can_pass_filter_t`, and replace dynamic handle allocation with direct slot API `can_filter_set_slot()`.
     - *Pros*: Handles 29-bit CAN IDs `<= 0x7FF` accurately; supports `Mask_ID` Bit-31 = `0` (don't-care `IDE`); keeps `vci_can_frame_t` and `ecu_sim.c` clean; preserves pure-C `CAN_FILTER_HOST_TEST`.
     - *Cons*: Modifies `isotp.{h,c}` and `can_filter.{h,c}` signatures.
  2. **Option B**: Carry Bit 31 raw inside all internal structs and mask only at TWAI registers.
     - *Pros*: Fewer struct fields.
     - *Cons*: Breaks OBD range comparisons (`0x7E8..0x7EF`, `0x18DAF100`) and risks leaking Bit 31 into `ecu_sim.c`.
- **Decision**: Adopt **Option A**.
- **Consequences**: `can_filter_set_cll_binding()` receives explicit `req_is_extd` and `resp_is_extd` booleans alongside raw IDs.

### ADR-003: 3-State CLL Lifecycle Enum (`UNCREATED` / `OFFLINE` / `ONLINE`) & Safe Boot Default
- **Context**: ICD v1.1 separates `CLL_CREATE (0x10)`, `CLL_CONNECT (0x11)`, `CLL_DISCONNECT (0x12)`, and `CLL_DESTROY (0x13)`, and requires `PHYSICAL_CAN` in `OFFLINE_STANDBY` on boot (`SF-005`, `FR-005`, `NFR-004`).
- **Options Considered**:
  1. **Option A (Selected)**: Replace `bool online` with `dpdu_cll_state_t state` (`UNCREATED`, `OFFLINE`, `ONLINE`) + `uint8_t protocol_id`; derive `PDU_CLLST_COMM_STARTED (0x8002)` from `(state == ONLINE && cop_count > 0)`. Default `state->bus_mode = VCI_BUS_MODE_PHYSICAL_CAN` and `can_hal` `s_bus_mode = VCI_BUS_MODE_PHYSICAL_CAN` at POR.
     - *Pros*: No invalid state combinations; `COMM_STARTED` cannot desync from the 4-slot queue; `protocol_id` ready for Features 3 & 7.
     - *Cons*: None.
  2. **Option B**: Add separate `bool created` and `bool comm_started` flags alongside `bool online`.
     - *Pros*: Smaller diff to existing `if (cll->online)` checks.
     - *Cons*: Permits illegal states and requires error-prone manual `comm_started` updates.
- **Decision**: Adopt **Option A**.
- **Consequences**: HIL tests explicitly invoke `MOD_IOCTL 0xF005` (`mode=0`) before `CLL_CONNECT` when targeting the internal Virtual ECU loopback simulator.

### ADR-004: `4,104 B` Max Packet Payload & `9 B` `START_COM_PRIMITIVE (0x30)` Header
- **Context**: `START_COM_PRIMITIVE (0x30)` adds a leading `Prim_Type (1B)` byte, making both `0x30` and `0x81` headers 9 bytes before the 1..4,095-byte N-PDU (`9 + 4,095 = 4,104 B`, exceeding legacy `4,103 B`) (`SF-001`, `SF-008`, `FR-008`, `NFR-003`).
- **Options Considered**:
  1. **Option A (Selected)**: Bump `VCI_MAX_PACKET_PAYLOAD` to `4104U` and `DPDU_CMD_INLINE_MAX` to `73U` (`9U + 64U`). Reuse `isotp_mf_pool_get_large_tx_buf()`, which already returns `&s_mf_pool[2].result_hdr_pad[0]` (`9 + 4,095 = 4,104` contiguous bytes in `.bss`).
     - *Pros*: Full 4,095-byte N-PDU conformance on both TX and RX with zero extra static RAM.
     - *Cons*: None.
  2. **Option B**: Keep `4,103 B` and cap `0x30` N-PDU at 4,094 B.
     - *Pros*: No constant change.
     - *Cons*: Violates `NFR-003` and ICD v1.1.
- **Decision**: Adopt **Option A**.
- **Consequences**: `pc_app/dpdu_client.py` also bumps `DPDU_MAX_PAYLOAD = 4104`.

### ADR-005: Transitional FOTA Alignment (`0x70`–`0x73`) with Feature 6 Verification Seam
- **Context**: ICD v1.1 defines `0x70`–`0x73` with `Max_Chunk_Size <= 1024 B`, `FOTA_BEGIN` `[Image_Size(4B) | SVN(2B)]`, and `FOTA_VERIFY` `[ECDSA_Sig(64B) | SHA256(32B)]`, while ECDSA P-256 verification and anti-rollback `SVN` enforcement are deferred to Feature 6 (`SF-009`, `FR-010`).
- **Options Considered**:
  1. **Option A (Selected)**: Align wire opcodes, payload layouts, status codes (`0x00`/`0x02`/`0x03`/`0x05`/`0x06`/`0x07`), and `1024 B` chunk cap immediately; encapsulate verification in `ota_verify_signature_and_hash(sig_64b, expected_sha_32b, computed_sha_32b)` (checking constant-time SHA-256 today and ignoring placeholder `sig_64b`/`SVN`).
     - *Pros*: 100% wire-aligned with Host App now; clean single-function plug-in point for Feature 6.
     - *Cons*: Slightly lower theoretical BT Classic FOTA throughput (`1024 B` vs. legacy `2048 B`), explicitly required by ICD v1.1.
  2. **Option B**: Inline SHA-256 comparison directly in `ota_handle_verify()`.
     - *Pros*: One fewer static helper.
     - *Cons*: Less clean seam for Feature 6.
- **Decision**: Adopt **Option A**.
- **Consequences**: `pc_app/vci_ota.py` sends `SVN = 0` in `FOTA_BEGIN` and `b"\x00" * 64 + sha256` (96 B) in `FOTA_VERIFY`.

---

## 7. Detailed Design

### 7.1 Interfaces, Contracts & Data Models

#### 7.1.1 `COMP-001`: Constants & Enums (`src/vci_config.h`, `src/dpdu_protocol.h`)

**`src/vci_config.h` updates:**
```c
#define VCI_MAX_PACKET_PAYLOAD          4104U   /* 9B header (0x30 / 0x81) + 4095B N-PDU */
#define VCI_OTA_MAX_CHUNK_SIZE          1024U   /* ICD v1.1 unified chunk cap for BT Classic & BLE */
#define VCI_OTA_ECDSA_SIG_LEN           64U     /* P-256 r||s placeholder (Feature 6) */
#define VCI_OTA_SHA256_LEN              32U

/* MOD_GET_VERSION (0x01) Identity Constants (FR-002) */
#define VCI_VENDOR_NAME                 "OpenVCI"
#define VCI_VENDOR_NAME_LEN             8U      /* ASCII NUL-padded */
#define VCI_SERIAL_STR_LEN              12U     /* 12-char uppercase hex of 6B base MAC */
#define VCI_HW_VER_MAJOR                1U
#define VCI_HW_VER_MINOR                0U
#define VCI_HW_VER_PATCH                0U
#define VCI_FW_VER_MAJOR                2U
#define VCI_FW_VER_MINOR                1U
#define VCI_FW_VER_PATCH                0U
#define VCI_BD_ADDR_LEN                 6U
#define VCI_CONTROLLER_UID_LEN          6U
```

**`src/dpdu_protocol.h` wire opcodes, status/error/subcode enums, and helpers:**
```c
#define DPDU_MAX_PAYLOAD                VCI_MAX_PACKET_PAYLOAD /* 4104 bytes */
#define DPDU_CMD_INLINE_MAX             (9U + DPDU_COP_INLINE_PDU_MAX) /* 73 B */
#define DPDU_ACK_MAX_DATA_LEN           64U     /* ICD v1.1: 0..64B Opt_Return_Data after Echo_Msg_Type */
#define DPDU_CAN_IDE_FLAG               0x80000000UL
#define DPDU_CAN_STD_ID_MASK            0x000007FFUL
#define DPDU_CAN_EXT_ID_MASK            0x1FFFFFFFUL

/* Host -> VCI Command Msg_Types (ICD v1.1 Section 2) */
typedef enum {
    PDU_CMD_MOD_GET_VERSION         = 0x01, /* CLL=0x00, COP=0x00, 0B -> 40B ACK */
    PDU_CMD_MOD_IOCTL               = 0x02, /* CLL=0x00|01..08, COP=0x00, [IoCtl_ID(2B)|Opt] */
    PDU_CMD_AUTH_START              = 0x03, /* Deferred Feature 5 -> 0x01 NACK */
    PDU_CMD_AUTH_CHECK              = 0x04, /* Deferred Feature 5 -> 0x01 NACK */
    PDU_CMD_GET_STATUS              = 0x05, /* CLL=0x00..0x08, COP=0x00..0xFF, 0B -> 7B ACK */
    PDU_CMD_CLL_CREATE              = 0x10, /* CLL=0x01..0x08, [Protocol_ID(1B)] */
    PDU_CMD_CLL_CONNECT             = 0x11, /* CLL=0x01..0x08, 0B */
    PDU_CMD_CLL_DISCONNECT          = 0x12, /* CLL=0x01..0x08, 0B */
    PDU_CMD_CLL_DESTROY             = 0x13, /* CLL=0x01..0x08, 0B */
    PDU_CMD_SET_COM_PARAM           = 0x20, /* CLL=0x01..0x08, [Param_ID(2B)|Param_Val(4B)] */
    PDU_CMD_SET_FILTER              = 0x21, /* CLL=0x01..0x08, [Num(1B)|Type(1B)|Mask(4B)|Pat(4B)] */
    PDU_CMD_GET_COM_PARAM           = 0x22, /* CLL=0x01..0x08, [Param_ID(2B)] */
    PDU_CMD_START_COM_PRIMITIVE     = 0x30, /* CLL=0x01..0x08, COP=0x01..0xFF, 9B hdr + N-PDU */
    PDU_CMD_CANCEL_COM_PRIMITIVE    = 0x31, /* CLL=0x01..0x08, COP=0x01..0xFF (0xFF=All), 0B */
    PDU_CMD_FOTA_BEGIN              = 0x70, /* CLL=0x00, [Image_Size(4B)|SVN(2B)] */
    PDU_CMD_FOTA_DATA               = 0x71, /* CLL=0x00, [Offset(4B)|Chunk(1..1024B)] */
    PDU_CMD_FOTA_VERIFY             = 0x72, /* CLL=0x00, [ECDSA_Sig(64B)|SHA256(32B)] */
    PDU_CMD_FOTA_ABORT              = 0x73, /* CLL=0x00, 0B */
} dpdu_cmd_opcode_t;

/* Synchronous 0x80 Header Status Codes (ICD v1.1 Section 4) */
typedef enum {
    PDU_STATUS_NOERROR              = 0x00,
    PDU_ERR_FCT_NOT_SUPPORTED       = 0x01,
    PDU_ERR_INVALID_PARAMETERS      = 0x02,
    PDU_ERR_CLL_CONNECTED           = 0x03,
    PDU_ERR_COMM_PC_TO_VCI_OVERRUN  = 0x04,
    PDU_ERR_AUTH_REQUIRED           = 0x05, /* Also FOTA SIG_FAIL */
    PDU_ERR_FOTA_OFFSET             = 0x06,
    PDU_ERR_FOTA_FLASH              = 0x07,
    PDU_ERR_AUTH_LOCKED_OUT         = 0x08,
} dpdu_status_t;

/* CLL Protocol IDs (CLL_CREATE 0x10) */
typedef enum {
    PDU_PROT_OBD_CAN                = 0x01,
    PDU_PROT_UDS_CAN                = 0x02,
    PDU_PROT_KWP_KLINE              = 0x03, /* Deferred Feature 7 -> 0x01 */
    PDU_PROT_ISO9141_KLINE          = 0x04, /* Deferred Feature 7 -> 0x01 */
    PDU_PROT_KWP_CAN                = 0x05,
} dpdu_protocol_id_t;

/* ComPrimitive Types (START_COM_PRIMITIVE 0x30, Byte 0) */
typedef enum {
    PDU_PRIM_SEND                   = 0x01,
    PDU_PRIM_SENDRECV               = 0x02,
} dpdu_prim_type_t;

/* Module IOCTL IDs (MOD_IOCTL 0x02) */
typedef enum {
    PDU_IOCTL_READ_VBATT            = 0x0001,
    PDU_IOCTL_GET_CABLE_ID          = 0x0002,
    PDU_IOCTL_FAST_INIT             = 0x0003, /* Deferred Feature 7 -> 0x01 */
    PDU_IOCTL_FIVE_BAUD_INIT        = 0x0004, /* Deferred Feature 7 -> 0x01 */
    PDU_IOCTL_GET_CAN_STATE         = 0xF001,
    PDU_IOCTL_SIM_INJECT_BUS_OFF    = 0xF002,
    PDU_IOCTL_SIM_GET_LAST_RX       = 0xF003,
    PDU_IOCTL_SIM_INJECT_RX_FRAME   = 0xF004,
    PDU_IOCTL_SET_BUS_MODE          = 0xF005, /* [mode(1B): 0=SimLoopback, 1=PhysicalCAN] */
} dpdu_ioctl_id_t;

/* 0x82 PDU_IT_STATUS & 0x05 GET_STATUS 16-bit Codes (ICD v1.1 Section 4) */
typedef enum {
    PDU_CLLST_OFFLINE               = 0x8000,
    PDU_CLLST_ONLINE                = 0x8001,
    PDU_CLLST_COMM_STARTED          = 0x8002,
    PDU_COPST_IDLE                  = 0x8010,
    PDU_COPST_EXECUTING             = 0x8011,
    PDU_COPST_FINISHED              = 0x8012,
    PDU_COPST_CANCELLED             = 0x8013,
} dpdu_it_status_code_t;

/* 0x83 PDU_IT_ERROR 16-bit Error Codes (ICD v1.1 Section 4) */
typedef enum {
    PDU_ERR_EVT_RX_TIMEOUT          = 0x9001,
    PDU_ERR_EVT_RX_ERROR            = 0x9002,
    PDU_ERR_EVT_PROT_ERR            = 0x9003,
} dpdu_it_error_code_t;

/* 0x83 PDU_IT_ERROR 16-bit Vendor_SubCode (ICD v1.1 Section 4) */
typedef enum {
    PDU_SUB_NONE                    = 0x0000,
    PDU_SUB_CAN_BUS_OFF             = 0x0001,
    PDU_SUB_CAN_N_AS                = 0x0002,
    PDU_SUB_CAN_N_BS                = 0x0003,
    PDU_SUB_CAN_N_CR                = 0x0004,
    PDU_SUB_CAN_RX_OVFLW_DL         = 0x0005,
    PDU_SUB_CAN_RX_OVFLW_CH         = 0x0006,
    PDU_SUB_CAN_WRONG_SN            = 0x0007,
    PDU_SUB_KLINE_CS_MISMATCH       = 0x0008,
    PDU_SUB_KLINE_ECHO_COLLISION    = 0x0009,
    PDU_SUB_KLINE_INIT_FAIL         = 0x000A,
    PDU_SUB_WIRELESS_TX_OVERRUN     = 0x000B,
    PDU_SUB_RC78_COMPLETION_TIMEOUT = 0x000C,
} dpdu_vendor_err_subcode_t;

/* CLL Lifecycle State (ADR-003) */
typedef enum {
    DPDU_CLL_STATE_UNCREATED        = 0,
    DPDU_CLL_STATE_OFFLINE          = 1,
    DPDU_CLL_STATE_ONLINE           = 2,
} dpdu_cll_state_t;

/* Centralized 0x80 CMD_ACK_NACK Emitter (ADR-001) */
void dpdu_emit_cmd_ack(
    dpdu_send_pkt_fn_t send_fn,
    uint8_t echo_msg_type,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *data,
    uint16_t data_len
);

/* Universal Bit-31 IDE Codec (ADR-002) */
bool dpdu_decode_wire_can_id(uint32_t wire_id, uint32_t *out_raw_id, bool *out_is_extd);
uint32_t dpdu_encode_wire_can_id(uint32_t raw_id, bool is_extd);
```

#### 7.1.2 Complete ComParam ID, Default & Validation Table (`0x20` / `0x22`)

| `Param_ID` | Symbolic Constant | Default | Valid Range (`SET_COM_PARAM 0x20`) | Runtime Usage in This Feature |
| :---: | :--- | :--- | :--- | :--- |
| `0x0001` | `CP_BAUDRATE` | `500000` | `{250000, 500000}` (reject change while `ONLINE` with `0x03`) | Active (CAN HAL baudrate) |
| `0x0002` | `CP_ADDRESSING_MODE` | `0` | `0..4` (`0`=11b Norm, `1`=29b Norm Fixed, `2`=11b Ext, `3`=11b Mix, `4`=29b Mix) | Active (`0`/`1` normal; `2`–`4` stored for Feature 3) |
| `0x0003` | `CP_CAN_PHYS_REQ_ID` | `0x000007E0` | Valid Bit-31 wire CAN ID (`!= 0`) | Active (ISO-TP TX & filter binding) |
| `0x0004` | `CP_CAN_FUNC_REQ_ID` | `0x000007DF` | Valid Bit-31 wire CAN ID (`!= 0`) | Active (functional TX & filter binding) |
| `0x0005` | `CP_CAN_RESP_USDT_ID` | `0x000007E8` | Valid Bit-31 wire CAN ID (`!= 0`) | Active (ISO-TP RX & filter binding) |
| `0x0006` | `CP_CAN_FILLER_BYTE_HANDLING` | `1` | `0..1` | Active (DLC=8 padding vs variable) |
| `0x0007` | `CP_CAN_FILLER_BYTE` | `0xCC` | `0x00..0xFF` | Active (ISO-TP filler byte) |
| `0x0008` | `CP_CAN_PHYS_REQ_EXT_ADDR` | `0x00` | `0x00..0xFF` | Validate & store (Feature 3) |
| `0x0009` | `CP_CAN_RESP_USDT_EXT_ADDR` | `0x00` | `0x00..0xFF` | Validate & store (Feature 3) |
| `0x000A` | `CP_CAN_FUNC_REQ_EXT_ADDR` | `0x00` | `0x00..0xFF` | Validate & store (Feature 3) |
| `0x0010` | `CP_AS` | `25` | `5..1000` | Validate & store (`N_As` TX timeout) |
| `0x0011` | `CP_BS` | `75` | `10..5000` | Active (`isotp_n_bs_ms`) |
| `0x0012` | `CP_CR` | `150` | `10..5000` | Active (`isotp_n_cr_ms`) |
| `0x0013` | `CP_BLOCK_SIZE` | `0` | `0..255` | Active (`isotp_bs`) |
| `0x0014` | `CP_ST_MIN` | `0x00` | `0x00..0x7F` or `0xF1..0xF9` | Active (`isotp_stmin`) |
| `0x0015` | `CP_WFT_MAX` | `16` | `0..255` | Validate & store (Feature 3) |
| `0x0016` | `CP_BLOCK_SIZE_OVERRIDE` | `0xFFFF` | `0..255` or `0xFFFF` | Validate & store (Feature 3) |
| `0x0017` | `CP_ST_MIN_OVERRIDE` | `0xFFFF` | `0x00..0xF9` or `0xFFFF` | Validate & store (Feature 3) |
| `0x0018` | `CP_AR` | `25` | `5..1000` | Validate & store (Feature 3) |
| `0x0020` | `CP_P2_MAX` | `50` | `10..5000` | Active (`p2_max_ms`) |
| `0x0021` | `CP_P2_STAR` | `5000` | `100..60000` | Active (`p2_star_ms`) |
| `0x0022` | `CP_P3_PHYS` | `50` | `0..5000` | Active (`p3_phys_ms`) |
| `0x0023` | `CP_RC78_HANDLING` | `2` | `0..2` | Validate & store (Feature 4) |
| `0x0024` | `CP_RC78_COMPLETION_TIMEOUT` | `25000` | `1000..120000` | Validate & store (Feature 4) |
| `0x0025` | `CP_P3_FUNC` | `50` | `0..5000` | Active (`p3_func_ms`) |
| `0x0030` | `CP_TESTER_PRESENT_HANDLING` | `0` | `0..1` | Validate & store (Feature 4) |
| `0x0031` | `CP_TESTER_PRESENT_ADDR_MODE` | `0` | `0..1` | Validate & store (Feature 4) |
| `0x0032` | `CP_TESTER_PRESENT_CYCLE_TIME` | `2000` | `100..30000` | Validate & store (Feature 4) |
| `0x0033` | `CP_TESTER_PRESENT_REQ_RSP` | `0` | `0..1` | Validate & store (Feature 4) |
| `0x0034` | `CP_TESTER_PRESENT_MESSAGE` | `0x00803E02` | Any `uint32_t` with `(val & 0xFF) <= 3` | Validate & store (Feature 4) |
| `0x0040`–`0x004B` | K-Line ComParams | — | Rejected on CAN CLL (`0x01 PDU_ERR_FCT_NOT_SUPPORTED`) | Deferred Feature 7 |
| `0xF001`–`0xF00A` | Vendor BLE Telemetry | Live | Read-only (`SET` → `0x02`, `GET` → `0x00` + live value) | Active (preserved) |
| `0xF011`–`0xF01A` | Vendor BTC Telemetry | Live | Read-only (`SET` → `0x02`, `GET` → `0x00` + live value) | Active (preserved) |

*Note on `0xF0xx` Telemetry `CLL_ID` Handling*: `GET_COM_PARAM (0x22)` for `0xF001`–`0xF00A` / `0xF011`–`0xF01A` succeeds when `CLL_ID == 0x00` OR any valid `CLL_ID` (`1..8`), matching `AC-006.4`. Standard ComParams (`0x0001`–`0x0034`) require a created CLL (`cll->state != DPDU_CLL_STATE_UNCREATED`); otherwise return `0x02 PDU_ERR_INVALID_PARAMETERS`.

#### 7.1.3 `COMP-002`: Exact Wire Payload Contracts (`src/dpdu_protocol.c`)

1. **`MOD_GET_VERSION (0x01)`**:
   - Validation: `cll_id == 0`, `cop_id == 0` (or echoed), `length == 0` → else `0x02`.
   - `0x80` ACK (`Status = 0x00`, 40 B payload = `1 B Echo(0x01) + 39 B data`):
     - `data[0..7]`: `"OpenVCI\0"` (8 B ASCII NUL-padded)
     - `data[8..19]`: 12-char uppercase ASCII hex of 6-byte base MAC (`esp_efuse_mac_get_default(uid)`)
     - `data[20..22]`: `{1, 0, 0}` (`HW_Ver`)
     - `data[23..25]`: `{2, 1, 0}` (`FW_Ver`)
     - `data[26..31]`: 6-byte Big-Endian `BD_ADDR` (`esp_read_mac(bd_addr, ESP_MAC_BT)`)
     - `data[32]`: `6` (`UID_Len`)
     - `data[33..38]`: 6-byte `Controller_UID` (MSB-first eFuse base MAC)
2. **`MOD_IOCTL (0x02)`**:
   - Validation: `length >= 2`, `cll_id <= 8`.
   - `0x0001 ReadVBATT` → `[0x02 | uint32_le(VCI_DEFAULT_VBATT_MV)]` (5 B).
   - `0x0002 GetCableID` → `[0x02 | uint32_le(VCI_SAE_J1962_CABLE_ID)]` (5 B).
   - `0x0003` / `0x0004` → NACK `0x01 PDU_ERR_FCT_NOT_SUPPORTED` (`[0x02]`).
   - `0xF001 GET_CAN_STATE` → `[0x02 | 24B stats]` (25 B).
   - `0xF002`–`0xF004` → Loopback-only (`0x02` if `bus_mode != SIM_LOOPBACK`), ACK prefixed with `0x02`.
   - `0xF005 SET_BUS_MODE`: Requires `length == 3` and `payload[2] <= 1` (else `0x02`), and `online_cll_count == 0` (else `0x03 PDU_ERR_CLL_CONNECTED`). Updates `state->bus_mode` and `can_hal_set_bus_mode(mode)`. ACK `[0x02]`.
3. **`GET_STATUS (0x05)`**:
   - Validation: `cll_id <= 8`, `length == 0` → else `0x02`.
   - Status resolution:
     - `cll_id == 0`: `(online_cll_count > 0) ? 0x8001 : 0x8000`.
     - `cll_id in 1..8, cop_id == 0`: if `state != ONLINE` → `0x8000`; else `(cop_count > 0) ? 0x8002 : 0x8001`.
     - `cll_id in 1..8, cop_id != 0`: scan CLL's 4-slot queue for `in_use && slot.cop_id == cop_id` → `0x8011` (`COP_EXECUTING`), else `0x8010` (`COP_IDLE`).
   - `0x80` ACK (7 B): `[0x05 | Status_Code(2B LE) | Timestamp_us(4B LE)]`.
4. **`CLL_CREATE (0x10)` / `CLL_CONNECT (0x11)` / `CLL_DISCONNECT (0x12)` / `CLL_DESTROY (0x13)`**:
   - `0x10`: `cll_id in 1..8`, `length == 1`; `Protocol_ID in {0x03, 0x04}` → `0x01`; not in `{0x01, 0x02, 0x05}` → `0x02`; already created → `0x03`; else reset ComParams to ICD defaults, set `protocol_id`, `state = OFFLINE`, ACK `[0x10]`.
   - `0x11`: `cll_id in 1..8`, `length == 0`, `state != UNCREATED` (else `0x02`); `ota_manager_is_active()` → `0x03`; if `online_cll_count > 0 && cll->baudrate_bps != locked_baudrate_bps` → `0x03`; if `online_cll_count == 0`, start CAN in `state->bus_mode` at `cll->baudrate_bps / 1000`; set `state = ONLINE`, update `can_hal_filter_set_cll_binding()`, ACK `[0x11]`, emit `0x82` `0x8001`.
   - `0x12`: `cll_id in 1..8`, `length == 0`, `state != UNCREATED` (else `0x02`); cancel queued COPs, transition `ONLINE -> OFFLINE`, stop CAN if last online, release MF pool for CLL, clear CLL auto-binding (keep dynamic pass filters until `CLL_DESTROY`), ACK `[0x12]`, emit `0x82` `0x8000`.
   - `0x13`: `cll_id in 1..8`, `length == 0`, `state != UNCREATED` (else `0x02`); if `ONLINE`, execute disconnect steps + emit `0x82` `0x8000`; call `can_hal_filter_clear_cll(cll_id)` (clears both auto-binding and owned pass filter slots); reset CLL to `UNCREATED`; ACK `[0x13]`.
5. **`START_COM_PRIMITIVE (0x30)` & `CANCEL_COM_PRIMITIVE (0x31)`**:
   - `0x30`: `ota_manager_is_active()` → `0x03`; `cll_id in 1..8`, `cop_id != 0`, `length >= 10`, `cll->state == ONLINE` (else `0x02`).
   - Payload: `prim_type = p[0]` (`1` or `2`, else `0x02`), `num_send = p[1]` (`0` = Infinite, `1..255` = finite), `num_recv = (prim_type == 1) ? 0 : p[2]`, `cycle_ms = u16(p[3..4])`, `wire_can_id = u32(p[5..8])`, `npdu = &p[9]`, `npdu_len = length - 9` (`1..4095`).
   - If `wire_can_id != 0`: decode via `dpdu_decode_wire_can_id()` (reject invalid bits with `0x02`); else use CLL default (`CP_CanPhysReqId` / `CP_CanFuncReqId`).
   - Queue full (`cop_count >= 4` or `large_tx_in_use` for `npdu_len > 64`) → `0x04 PDU_ERR_COMM_PC_TO_VCI_OVERRUN`.
   - `0x31`: `cll_id in 1..8`, `cop_id != 0`, `length == 0` (else `0x02`). If `cop_id == 0xFF`, set `cancel_requested = true` on all `in_use` slots of that CLL; else on matching `cop_id`. ACK `[0x31]`.

#### 7.1.4 `COMP-003`: Direct Slot `can_filter.{h,c}` & `can_hal.{h,c}` Contract

```c
/* src/can_filter.h */
typedef struct {
    bool     in_use;
    uint8_t  slot_num;          /* 0..15 */
    uint8_t  owner_cll_id;      /* 1..8 */
    bool     ide_enforced;      /* true if Mask_ID Bit 31 == 1 */
    bool     is_extd;           /* Pattern_ID Bit 31 (0=11-bit, 1=29-bit) */
    uint32_t pattern;           /* Raw 11-bit or 29-bit pattern */
    uint32_t mask;              /* Raw 11-bit or 29-bit mask */
} can_pass_filter_t;

void can_filter_set_cll_binding(
    uint8_t cll_id,
    uint32_t req_id, bool req_is_extd,
    uint32_t resp_id, bool resp_is_extd,
    uint8_t addressing_mode
);

/* Direct ICD v1.1 SET_FILTER (0x21) slot operation.
 * Returns false if slot_num >= 16, invalid CAN ID bits, or slot is active and owned by another CLL. */
bool can_filter_set_slot(
    uint8_t owner_cll_id,
    uint8_t slot_num,
    bool enable,
    uint32_t mask_wire,
    uint32_t pattern_wire
);
```
- **Matching Rule in `matches_pass_filters(id, is_extd)`**:
  - If `slot->ide_enforced && (slot->is_extd != is_extd)` → no match.
  - Otherwise match if `((id & slot->mask) == (slot->pattern & slot->mask))`.
- **`can_hal.c` Safe Boot**: `can_hal_init()` sets `s_bus_mode = VCI_BUS_MODE_PHYSICAL_CAN` and `s_bus_state = CAN_BUS_STATE_OFFLINE_STANDBY`. Add `can_hal_set_bus_mode(uint8_t mode)` (spinlock-guarded, only allowed when `s_bus_state == CAN_BUS_STATE_OFFLINE_STANDBY`) and `can_hal_filter_set_slot()` spinlock wrapper.

#### 7.1.5 `COMP-004`: Explicit `is_extd` in `src/isotp.{h,c}`
- Add `bool req_is_extd` and `bool resp_is_extd` to `isotp_config_t`, and `bool rx_is_extd` to `isotp_mf_buf_t` and `isotp_rx_ctx_t`.
- Replace all `(id > 0x7FFU)` checks in `isotp.c` with explicit `cfg->req_is_extd` / `frame->is_extd`.
- In `dpdu_protocol.c`, `emit_it_result()` encodes `dpdu_encode_wire_can_id(rx_ctx.rx_can_id, rx_ctx.rx_is_extd)` into `RX_CAN_or_ECU_ID (4B LE)`.
- Map ISO-TP error codes cleanly to ICD v1.1 `0x83 PDU_IT_ERROR`:
  - `ISOTP_RX_ERR_SEQ` → `0x9003` (`PDU_ERR_EVT_PROT_ERR`) + `0x0007` (`PDU_SUB_CAN_WRONG_SN`)
  - `ISOTP_RX_ERR_OVERFLOW` (DL > 4095 vs pool full) → `0x9003` + `0x0005` (`CAN_RX_OVFLW_DL`) or `0x0006` (`CAN_RX_OVFLW_CH`)
  - `ISOTP_RX_ERR_FC_TX` (Bus-Off) → `0x9003` + `0x0001` (`CAN_BUS_OFF`)
  - `isotp_send_pdu` `ESP_ERR_TIMEOUT` (FC wait) → `0x9001` (`PDU_ERR_EVT_RX_TIMEOUT`) + `0x0003` (`CAN_N_BS`)
  - RX CF timeout (`was_mf_in_progress`) → `0x9001` + `0x0004` (`CAN_N_CR`)
  - RX P2 timeout → `0x9001` + `0x0000` (`NONE`)
  - `main.c` CRC/Header error → `0x9002` (`PDU_ERR_EVT_RX_ERROR`) + `0x0000` (`NONE`)

#### 7.1.6 `COMP-005`: Transitional FOTA (`src/ota_manager.c`)
- `OTA_BEGIN_REQ_LEN = 6U` (`[Image_Size(4B LE) | SVN(2B LE)]`), `OTA_VERIFY_REQ_LEN = 96U` (`[ECDSA_Sig(64B) | SHA256(32B)]`).
- `s_max_chunk_size = VCI_OTA_MAX_CHUNK_SIZE` (`1024U`) on both BT Classic SPP and BLE NUS.
- `static bool ota_verify_signature_and_hash(const uint8_t *sig_64b, const uint8_t *expected_sha_32b, const uint8_t *computed_sha_32b)` validates constant-time SHA-256 today and ignores `sig_64b` (documented Feature 6 seam).
- Status mapping:
  - Unencrypted transport → `0x05` (`PDU_ERR_AUTH_REQUIRED`)
  - `online_cll_count > 0` or OTA already active → `0x03` (`PDU_ERR_CLL_CONNECTED`)
  - Invalid length / `cll_id != 0` → `0x02` (`PDU_ERR_INVALID_PARAMETERS`)
  - `image_size == 0` / `> slot_size` / `chunk_len > 1024` / write overflow / flash error → `0x07` (`PDU_ERR_FOTA_FLASH`)
  - `offset != s_bytes_written` or `FOTA_DATA`/`FOTA_VERIFY` when not `RECEIVING` → `0x06` (`PDU_ERR_FOTA_OFFSET`)
  - SHA-256 mismatch / incomplete transfer / `ESP_ERR_OTA_VALIDATE_FAILED` → `0x05` (`PDU_ERR_AUTH_REQUIRED` / `SIG_FAIL`)
- Every ACK/NACK calls `dpdu_emit_cmd_ack(send_fn, cmd->msg_type, ...)`.

#### 7.1.7 `COMP-006`: PC Host & Test Suite Alignment (`pc_app/` & `tests/`)
- **`pc_app/dpdu_client.py`**:
  - Update all opcodes, status codes, ComParam IDs, event codes, vendor subcodes, and `DPDU_MAX_PAYLOAD = 4104` to match `HOST_VCI_ICD_v1.1.md` 1:1.
  - Add `encode_can_id(can_id, is_extd)` and `decode_can_id(wire_id) -> (raw_id, is_extd)`.
  - In `send_and_recv_ack()`: assert `len(f.payload) >= 1 and f.payload[0] == msg_type`, raising `ValueError` on mismatch, and expose `ack_data = f.payload[1:]` (or return `f` with callers slicing `f.payload[1:]` consistently via a helper `ack_payload(f)`).
  - Provide explicit methods: `mod_get_version()`, `mod_ioctl(ioctl_id, opt=b"")`, `set_bus_mode(mode)`, `get_status(cll_id=0, cop_id=0)`, `cll_create(cll_id, protocol_id=0x01)`, `cll_connect(cll_id)`, `cll_disconnect(cll_id)`, `cll_destroy(cll_id)`, `set_filter(cll_id, slot, enable, mask_wire, pattern_wire)`, `start_com_primitive(cll_id, pdu, prim_type=2, num_send=1, num_recv=1, cycle_ms=0, can_id=0, cop_id=0)`, `cancel_com_primitive(cll_id, cop_id=0xFF)`.
- **`pc_app/obd_scanner_app.py` & `pc_app/bt_classic_client.py`**:
  - Align `LeanDpduBleClient` / `LeanDpduBtClassicClient` `send_and_recv_ack()` with `Echo_Msg_Type` assertion and explicit `cll_create` → `cll_connect` / `cll_disconnect` → `cll_destroy` lifecycle + `MOD_GET_VERSION (0x01)` parser.
- **`pc_app/vci_ota.py`, `pc_app/vci_fw_update.py`, `pc_app/test_vci_ota.py`**:
  - Use `PDU_CMD_FOTA_BEGIN (0x70)` (`struct.pack("<IH", len(fw), 0)`), `PDU_CMD_FOTA_DATA (0x71)` (`<= 1024 B`), `PDU_CMD_FOTA_VERIFY (0x72)` (`b"\x00" * 64 + sha256`), `PDU_CMD_FOTA_ABORT (0x73)`, validate `Echo_Msg_Type` on every ACK, and parse `[Max_Chunk(2B) | Slot_Size(4B)]` at `ack.payload[1:7]` and `Next_Offset(4B)` at `ack.payload[1:5]`.
- **`tests/*.py`**:
  - Update every test script to invoke `set_bus_mode(VCI_BUS_MODE_SIM_LOOPBACK)` via `MOD_IOCTL 0xF005` where loopback simulation is required, use `CLL_CREATE` + `CLL_CONNECT` + `CLL_DISCONNECT` + `CLL_DESTROY`, use `NumSend = 0` for infinite cyclic polling, and validate ICD v1.1 status/error/subcode values.

---

### 7.2 Maintainability & Incremental Evolution Plan

- **Incremental Extensibility (Open/Closed)**:
  - *Feature 3 (`isotp-uds-complete`)*: `dpdu_cll_t.protocol_id` and stored ComParams (`0x0008`–`0x000A`, `0x0015`–`0x0018`) are already validated and persisted on every CLL; Extended/Mixed addressing plugs into `isotp.c` without changing `dpdu_protocol.c` wire parsing.
  - *Feature 4 (`dpdu-tester-present-and-info`)*: TesterPresent ComParams (`0x0030`–`0x0034`) and `CP_RC78*` (`0x0023`–`0x0024`) are already stored per CLL; runtime scheduler hooks cleanly into `dpdu_engine_step_round_robin()`.
  - *Feature 5 (`app-mutual-auth`)*: `PDU_CMD_AUTH_START (0x03)` and `PDU_CMD_AUTH_CHECK (0x04)` dispatch branches exist at the top of `dpdu_engine_handle_host_cmd()`; adding a session-locked gate requires one check before non-pre-auth commands.
  - *Feature 6 (`fota-ecdsa-signing`)*: Plugs directly into `ota_verify_signature_and_hash()` and `s_pending_svn` in `ota_manager.c`.
  - *Feature 7 (`kline-kwp2000-iso9141`)*: `PDU_PROT_KWP_KLINE (0x03)`, `PDU_PROT_ISO9141_KLINE (0x04)`, IOCTLs `0x0003`/`0x0004`, and ComParams `0x0040`–`0x004B` already have explicit dispatch points returning `0x01`.
- **Change Isolation**: Wire-to-internal translation (`dpdu_emit_cmd_ack`, `dpdu_decode_wire_can_id`, `dpdu_encode_wire_can_id`) is isolated in `dpdu_protocol.{h,c}` so transport and protocol layers remain decoupled.
- **Testability**: `can_filter.c` remains pure C with zero ESP-IDF dependencies under `CAN_FILTER_HOST_TEST`; `pc_app/dpdu_client.py` serves as the single source of truth for all host scripts and HIL tests.

### 7.3 Error Handling, Edge Cases & Observability

- **4,095-byte N-PDU Boundary**: Parser accepts `length <= 4104U` (`9 B + 4,095 B`); payloads `> 73 B` stream directly into `isotp_mf_pool_get_large_tx_buf()` (`4,104 B` static `.bss`), avoiding heap allocation and truncation.
- **Wireless Disconnect (`PDUDestruct`)**: `dpdu_engine_destruct_all()` cancels all COPs, transitions all CLLs to `DPDU_CLL_STATE_UNCREATED`, clears all dynamic filters, stops CAN to `OFFLINE_STANDBY`, and aborts any active FOTA staging without dropping stability.
- **FOTA / Diagnostic Concurrency**: `FOTA_BEGIN (0x70)` rejects if `online_cll_count > 0` (`0x03`); `CLL_CONNECT (0x11)` and `START_COM_PRIMITIVE (0x30)` reject if `ota_manager_is_active()` (`0x03`).
- **Cross-CLL Filter Isolation**: `can_filter_set_slot()` rejects overwriting or disabling an active slot owned by a different `CLL_ID` (`0x02`).

### 7.4 Security & NFR Realization

- **`NFR-001` (`<= 20 ms` ACK Latency)**: All synchronous `0x80` ACKs execute on Core 0 without blocking on CAN TX/RX or flash erases beyond bounded sequential writes.
- **`NFR-002` (100% ICD Conformance)**: Every constant and byte offset is traced directly to `HOST_VCI_ICD_v1.1.md`.
- **`NFR-003` (Zero Heap / 4,104 B Buffer)**: `dpdu_emit_cmd_ack()` uses a 65 B stack buffer; parser uses `DPDU_CMD_INLINE_MAX = 73 B` + existing `4,104 B` `.bss` pool slot; zero `malloc`/`free`.
- **`NFR-004` (Safe Boot)**: `can_hal_init()` and `dpdu_engine_init()` both default to `VCI_BUS_MODE_PHYSICAL_CAN` in `CAN_BUS_STATE_OFFLINE_STANDBY`.
- **`NFR-005` (Zero Magic Numbers)**: All opcodes, status/error/subcode values, ComParam IDs, and `0xF0xx` vendor IDs are named enums/constants in `dpdu_protocol.h` and `dpdu_client.py`.

---

## 8. Implementation Plan

Ordered, dependency-aware tasks for **SW Implementer (`sw-implementer`)**:

| Task ID | Description | Component | Target Files | Depends On | Traces To (`SF`/`FR`/`NFR`) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `TASK-001` | Update `vci_config.h` (`VCI_MAX_PACKET_PAYLOAD=4104`, `VCI_OTA_MAX_CHUNK_SIZE=1024`, `MOD_GET_VERSION` identity constants) and `dpdu_protocol.h` (all ICD v1.1 opcodes, status/error/subcode enums, ComParam IDs, `dpdu_cll_state_t`, expanded `dpdu_cll_t`, `dpdu_emit_cmd_ack`, Bit-31 `IDE` codec prototypes). | `COMP-001` | `src/vci_config.h`, `src/dpdu_protocol.h` | — | `SF-001`, `SF-003`, `SF-004`, `SF-006`, `SF-009`, `FR-001`–`FR-011`, `NFR-002`, `NFR-003`, `NFR-005` |
| `TASK-002` | Refactor `can_filter.{h,c}` for direct slot `0..15` addressing (`can_filter_set_slot` with `ide_enforced`, Bit-31 `Mask_ID`/`Pattern_ID`, cross-CLL ownership) and explicit `req_is_extd`/`resp_is_extd` in `can_filter_set_cll_binding`; update `can_hal.{h,c}` for safe boot `VCI_BUS_MODE_PHYSICAL_CAN`, `can_hal_set_bus_mode()`, and `can_hal_filter_set_slot()` spinlock wrapper. | `COMP-003` | `src/can_filter.h`, `src/can_filter.c`, `src/can_hal.h`, `src/can_hal.c` | `TASK-001` | `SF-002`, `SF-003`, `SF-007`, `FR-001`, `FR-003`, `FR-007`, `NFR-003`, `NFR-004` |
| `TASK-003` | Propagate explicit `req_is_extd`, `resp_is_extd`, and `rx_is_extd` through `isotp.{h,c}` (removing all `id > 0x7FFU` heuristics) and distinguish DL overflow vs. MF pool overflow status for ICD `0x83` subcodes. | `COMP-004` | `src/isotp.h`, `src/isotp.c` | `TASK-001`, `TASK-002` | `SF-002`, `SF-008`, `FR-001`, `FR-008`, `FR-009` |
| `TASK-004` | Implement `dpdu_emit_cmd_ack()`, `dpdu_decode_wire_can_id()`, `dpdu_encode_wire_can_id()`, `MOD_GET_VERSION (0x01)`, `MOD_IOCTL (0x02)` (including `0xF005` `SET_BUS_MODE` and `0x0003`/`0x0004` → `0x01`), `GET_STATUS (0x05)`, and deferred `AUTH_START (0x03)` / `AUTH_CHECK (0x04)` → `0x01` in `dpdu_protocol.c`. | `COMP-002` | `src/dpdu_protocol.c` | `TASK-001`, `TASK-002` | `SF-001`, `SF-002`, `SF-003`, `SF-004`, `FR-001`–`FR-004`, `FR-011`, `NFR-001`, `NFR-003` |
| `TASK-005` | Implement explicit 4-command CLL lifecycle (`0x10`–`0x13`), full ICD ComParam `SET`/`GET` (`0x20`/`0x22` + deferred validate-and-store + K-Line `0x01` + `0xF0xx` telemetry), `SET_FILTER (0x21)`, `START_COM_PRIMITIVE (0x30)` (`9 B` hdr, `NumSend=0` Infinite), `CANCEL_COM_PRIMITIVE (0x31)` (`COP_ID=0xFF`), and ICD `0x81`/`0x82`/`0x83` emissions in `dpdu_protocol.c` and `main.c`. | `COMP-002` | `src/dpdu_protocol.c`, `src/main.c` | `TASK-003`, `TASK-004` | `SF-002`, `SF-004`, `SF-005`, `SF-006`, `SF-007`, `SF-008`, `FR-005`–`FR-009`, `FR-011`, `NFR-002`, `NFR-004` |
| `TASK-006` | Align `ota_manager.{h,c}` to ICD `0x70`–`0x73`, `dpdu_emit_cmd_ack()`, `1024 B` chunk cap (BTC & BLE), `6 B` `FOTA_BEGIN`, `96 B` `FOTA_VERIFY` with `ota_verify_signature_and_hash()` seam, and ICD status codes (`0x00`/`0x02`/`0x03`/`0x05`/`0x06`/`0x07`). | `COMP-005` | `src/ota_manager.h`, `src/ota_manager.c` | `TASK-001`, `TASK-004` | `SF-001`, `SF-009`, `FR-010`, `NFR-001`, `NFR-003` |
| `TASK-007` | Build firmware (`pio run`) and run pure-C host unit tests (`CAN_FILTER_HOST_TEST`) for `can_filter.c` slot addressing, Bit-31 `IDE` mask/pattern rules, and cross-CLL ownership. | `COMP-001`–`COMP-005` | `src/*`, host C test | `TASK-005`, `TASK-006` | `FR-001`–`FR-011`, `NFR-002`, `NFR-003` |
| `TASK-008` | Migrate `pc_app/dpdu_client.py` to ICD v1.1 constants, `DPDU_MAX_PAYLOAD=4104`, mandatory `Echo_Msg_Type` validation in `send_and_recv_ack()`, Bit-31 `IDE` helpers, explicit CLL lifecycle methods, `set_bus_mode()`, `set_filter()`, and `mod_get_version()`. | `COMP-006.1` | `pc_app/dpdu_client.py` | `TASK-001` | `SF-010`, `FR-012`, `NFR-005` |
| `TASK-009` | Migrate `pc_app/obd_scanner_app.py`, `pc_app/bt_classic_client.py`, `pc_app/vci_ota.py`, `pc_app/vci_fw_update.py`, and `pc_app/test_vci_ota.py` to ICD v1.1 framing, `Echo_Msg_Type` validation, `0x01` version decoding, and `0x70`–`0x73` FOTA payloads. | `COMP-006.2` | `pc_app/obd_scanner_app.py`, `pc_app/bt_classic_client.py`, `pc_app/vci_ota.py`, `pc_app/vci_fw_update.py`, `pc_app/test_vci_ota.py` | `TASK-008` | `SF-010`, `FR-010`, `FR-012` |
| `TASK-010` | Migrate all automated verification suites in `tests/` to ICD v1.1 (using `0xF005` loopback mode setup, `CLL_CREATE`/`CLL_CONNECT`, `NumSend=0`, ICD status/error/subcodes, and `Echo_Msg_Type` assertions) and add new ICD conformance test coverage for `FR-001`–`FR-011`. | `COMP-006.3` | `tests/*.py` | `TASK-008`, `TASK-009` | `SF-010`, `FR-001`–`FR-012`, `NFR-001`–`NFR-004` |

---

## 9. Open Design Questions / Assumptions

- **None** — All architectural decisions (`ADR-001`–`ADR-005`), component boundaries (`COMP-001`–`COMP-006`), and wire contracts were confirmed during Stage 1 and verified against `HOST_VCI_ICD_v1.1.md`.
