# Requirements Specification: Host–VCI ICD v1.1 Wire-Protocol Alignment (`icd-protocol-alignment`)

- **Feature Slug**: `icd-protocol-alignment`
- **Owner**: `requirements-engineer`
- **Status**: `Approved`
- **Version**: `1.0`
- **Last Updated**: `2026-12-02`
- **Authoritative Wire Reference**: [HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md)

---

## 1. Problem Statement & Goals

### Problem
The ESP32-OBD-VCI firmware and its companion PC host tools currently implement a legacy binary wire protocol (`Msg_Type` `0x01`–`0x13`, legacy `Param_ID`s, legacy `0x80`/`0x82`/`0x83` status and error codes, and `0x80` ACKs without an echoed command opcode) that directly collides with the locked Host–VCI Interface Control Document ([HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md)) shared with the Host Diagnostic Application developer. Continuing to build new diagnostic features (ISO-TP 8-channel/Extended/Mixed addressing, TesterPresent, HMAC-SHA256 authentication, ECDSA FOTA, and K-Line) on top of the legacy wire protocol would compound breaking changes and block parallel integration with the Host Application.

### Goals & Success Criteria
- **100% ICD v1.1 wire conformance for all active capabilities**: Every implemented command (`0x01`, `0x02`, `0x05`, `0x10`–`0x13`, `0x20`–`0x22`, `0x30`–`0x31`, `0x70`–`0x73`) and every VCI-to-Host packet (`0x80`–`0x83`) matches the exact byte layouts, endianness, status codes, error codes, and `Vendor_SubCode` values of ICD v1.1.
- **Zero legacy opcode or code collisions**: All legacy opcodes (`0x01`–`0x13` prior mappings), legacy ComParam IDs, and legacy `0x80`/`0x82`/`0x83` code values are completely replaced by ICD v1.1 definitions.
- **Unambiguous synchronous ACK correlation**: 100% of `0x80` `CMD_ACK_NACK` packets carry `Echo_Msg_Type (1B)` as payload byte 0 and use ICD v1.1 header `Status` codes (`0x00`–`0x08`).
- **Safe production boot with preserved HIL testability**: The VCI defaults to `PHYSICAL_CAN` on boot while retaining loopback hardware-in-the-loop (HIL) testability and wireless telemetry via non-colliding `0xF0xx` vendor extensions.
- **End-to-end client & test alignment**: All PC host clients (`pc_app/`) and automated test suites (`tests/`) operate cleanly over the aligned ICD v1.1 protocol with zero regressions on existing hardware verification suites.

---

## 2. Scope

### In-Scope
- **Wire Envelope & Universal `IDE` Flag (`SYS-032`)**: Preserve the `0xAA55` envelope and CRC16-CCITT (`0x1021` / `0xFFFF`), enforce `Echo_Msg_Type (1B)` in every `0x80` ACK/NACK, align `0x80` header `Status` codes (`0x00`–`0x08`), and enforce universal Bit 31 (`0x80000000`) `IDE` encoding across `SET_FILTER (0x21)`, `START_COM_PRIMITIVE (0x30)`, `PDU_IT_RESULT (0x81)`, and `CP_Can*Id` ComParams.
- **Module & Status Commands (`SYS-043`)**: Implement `MOD_GET_VERSION (0x01)` with the full ICD v1.1 identity payload, `MOD_IOCTL (0x02)` (`0x0001` `ReadVBATT`, `0x0002` `GetCableID`, plus retained vendor `0xF001`–`0xF004` and new `0xF005` `SetBusMode`), and `GET_STATUS (0x05)` returning `[D-PDU_Status_Code(2B) | Timestamp_us(4B)]`.
- **Full CLL Lifecycle (`0x10`–`0x13`)**: Implement explicit `CLL_CREATE (0x10)`, `CLL_CONNECT (0x11)` (empty payload), `CLL_DISCONNECT (0x12)` (empty payload), and `CLL_DESTROY (0x13)` (empty payload) state transitions and filter cleanup.
- **ComParam & Filter Alignment (`0x20`–`0x22`)**: Remap all `SET_COM_PARAM (0x20)` / `GET_COM_PARAM (0x22)` IDs, defaults, and ranges to ICD v1.1 (validating and storing deferred CAN/UDS/TesterPresent ComParams for Host App integration), retain read-only vendor wireless telemetry ComParams (`0xF001`–`0xF00A`, `0xF011`–`0xF01A`), and align `SET_FILTER (0x21)` to `[Filter_Num(1B) | Filter_Type(1B) | Mask_ID(4B) | Pattern_ID(4B)]`.
- **ComPrimitive Alignment (`0x30`–`0x31`)**: Align `START_COM_PRIMITIVE (0x30)` with leading `Prim_Type (1B)` and `NumSend = 0` (Infinite), and align `CANCEL_COM_PRIMITIVE (0x31)` with `COP_ID = 0xFF` (cancel all on CLL).
- **Asynchronous Event Alignment (`0x81`–`0x83`)**: Align `PDU_IT_RESULT (0x81)` Bit 31 `IDE`, `PDU_IT_STATUS (0x82)` 16-bit codes (`0x8000`–`0x8002`, `0x8010`–`0x8013`), and `PDU_IT_ERROR (0x83)` 16-bit error codes (`0x9001`–`0x9003`) and `Vendor_SubCode` (`0x0000`–`0x000C`).
- **Transitional FOTA Wire Alignment (`0x70`–`0x73`)**: Align `FOTA_BEGIN (0x70)` (`[Image_Size(4B) | SVN(2B)]`), `FOTA_DATA (0x71)` (`Chunk <= 1024 B` across both BT Classic and BLE), `FOTA_VERIFY (0x72)` (`[ECDSA_Sig(64B) | SHA256(32B)]` with SHA-256 verification and `ECDSA_Sig` placeholder), and `FOTA_ABORT (0x73)`.
- **Deferred Feature Rejection**: Return `0x01 PDU_ERR_FCT_NOT_SUPPORTED` for deferred opcodes (`AUTH_START 0x03`, `AUTH_CHECK 0x04`), K-Line protocols (`CLL_CREATE` `0x03`/`0x04`), K-Line IOCTLs (`0x0003`/`0x0004`), and K-Line ComParams (`0x0040`–`0x004B`) on CAN CLLs.
- **PC Host Tooling & Test Suite Updates**: Update `pc_app/` clients (`dpdu_client.py`, `obd_scanner_app.py`, `bt_classic_client.py`, `vci_ota.py`, `vci_fw_update.py`, `test_vci_ota.py`) and `tests/` scripts to use ICD v1.1 exclusively.

### Out-of-Scope
- **ISO-TP 8-channel pool expansion, Extended (`N_TA`) / Mixed (`N_AE`) addressing runtime framing, `FC.WAIT` / `CP_WftMax` runtime handling, and protocol-specific OBD-II/UDS whitelists** (deferred to Feature 3: `isotp-uds-complete`).
- **Autonomous TesterPresent runtime transmission, `CP_RC78CompletionTimeout` runtime enforcement, dynamic SemVer from `esp_app_get_description()`, and real ADC `VBATT` sampling** (deferred to Feature 4: `dpdu-tester-present-and-info`).
- **Application-layer HMAC-SHA256 mutual authentication enforcement and locked-by-default session state** (deferred to Feature 5: `app-mutual-auth`).
- **ECDSA P-256 cryptographic signature verification and anti-rollback `SVN` enforcement during FOTA** (deferred to Feature 6: `fota-ecdsa-signing`).
- **K-Line (ISO 14230 / ISO 9141-2) physical and protocol stack** (deferred to Feature 7: `kline-kwp2000-iso9141`).
- **BLE TX priority-queue routing, BLE 4-LTK LRU eviction, BT Classic throughput optimization, and 3-LED status controller** (deferred to Feature 8: `bt-perf-and-3led-status`).
- **Backward compatibility with the legacy pre-ICD wire protocol** (this is an intentional clean breaking cutover).

---

## 3. Actors / Personas

| Actor | Description | Primary Goal |
| :--- | :--- | :--- |
| **Host Diagnostic Application** | Mobile or PC diagnostic client implementing [HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md) over BT Classic SPP, BLE GATT NUS, or USB-UART0. | Communicate with the VCI using exact ICD v1.1 opcodes, payloads, ComParam IDs, and event codes with zero protocol translation workarounds. |
| **Firmware & PC Tooling Maintainer** | Developer maintaining `pc_app/` utilities and automated HIL verification suites. | Run existing OBD-II, CAN DLL, BT Classic, BLE, and FOTA test workflows seamlessly against the ICD v1.1 firmware using `0xF0xx` test/telemetry extensions. |
| **Vehicle CAN Bus / Virtual ECU** | Physical CAN bus (250/500 kbps) or internal loopback simulator used during HIL testing. | Remain safe on boot (`PHYSICAL_CAN` Standby) and exchange properly addressed 11-bit and 29-bit frames via universal Bit 31 `IDE` signaling. |

---

## 4. System Flow: ComLogicalLink (CLL) Lifecycle (`0x10`–`0x13`)

```mermaid
stateDiagram-v2
    [*] --> Uncreated : POR / Reset

    Uncreated --> Offline : CLL_CREATE (0x10, Protocol_ID in {0x01, 0x02, 0x05})
    Offline --> Online : CLL_CONNECT (0x11, 0B) [Locks CP_Baudrate, emits 0x82 CLL_ONLINE (0x8001)]
    Online --> CommStarted : START_COM_PRIMITIVE (0x30) [COP active/queued]
    CommStarted --> Online : All COPs finished or cancelled
    Online --> Offline : CLL_DISCONNECT (0x12, 0B) [Emits 0x82 CLL_OFFLINE (0x8000)]
    CommStarted --> Offline : CLL_DISCONNECT (0x12, 0B) [Cancels COPs, emits 0x82 CLL_OFFLINE (0x8000)]

    Offline --> Uncreated : CLL_DESTROY (0x13, 0B) [Frees CLL & dynamic filters]
    Online --> Uncreated : CLL_DESTROY (0x13, 0B) [Disconnects, stops CAN if last, frees CLL & filters]
    CommStarted --> Uncreated : CLL_DESTROY (0x13, 0B) [Cancels COPs, disconnects, frees CLL & filters]
```

---

## 5. Functional Requirements

### FR-001: Binary Wire Framing, `Echo_Msg_Type` in `0x80` ACKs, and Universal Bit-31 `IDE` (`SYS-032`)
- **Priority**: `Must`
- **Statement**: The system SHALL frame all Host–VCI packets using the ICD v1.1 envelope `[ SOF(2B: 0xAA55 LE) | Msg_Type(1B) | CLL_ID(1B) | COP_ID(1B) | Status(1B) | Payload_Len(2B LE) | Payload | CRC16-CCITT(2B LE) ]` (CRC over `Msg_Type` through end of `Payload`, poly `0x1021`, init `0xFFFF`), SHALL include `Echo_Msg_Type (1B)` as payload byte 0 of every `0x80` `CMD_ACK_NACK` packet followed by `0..64` bytes of return data with header `Status` byte strictly from ICD v1.1 (`0x00`–`0x08`), and SHALL interpret Bit 31 (`0x80000000`) as the `IDE` flag (`0` = 11-bit Standard, `1` = 29-bit Extended) across `SET_FILTER (0x21)`, `START_COM_PRIMITIVE (0x30)`, `PDU_IT_RESULT (0x81)`, and `CP_Can*Id` ComParams.
- **Acceptance Criteria**:
  - **AC-001.1**: **Given** the Host sends any valid command with `Msg_Type = M`, `CLL_ID = C`, `COP_ID = P`, **When** the VCI responds with `0x80` `CMD_ACK_NACK`, **Then** the `0x80` header echoes `CLL_ID = C` and `COP_ID = P`, header `Status` is in `0x00..0x08`, and `Payload[0] == M` with any command-specific return bytes starting at `Payload[1]`.
  - **AC-001.2**: **Given** the Host sends a command with an invalid CRC-16, **When** the VCI stream parser processes the frame, **Then** the VCI discards the corrupted frame and emits `0x83` `PDU_IT_ERROR` with `D-PDU_Error_Code = 0x9002` (`PDU_ERR_EVT_RX_ERROR`) and `Vendor_SubCode = 0x0000` (`NONE`) without crashing or wedging the parser.
  - **AC-001.3**: **Given** a 29-bit CAN ID (`0x18DAF110`) encoded with Bit 31 set (`0x98DAF110`), **When** used in `CP_CanPhysReqId`, `CP_CanFuncReqId`, `CP_CanRespUSDTId`, `SET_FILTER`, or `START_COM_PRIMITIVE`, **Then** the VCI treats the identifier as 29-bit Extended (`IDE = 1`, 29-bit ID `0x18DAF110`), and when Bit 31 is `0` with bits `11..30` non-zero, **Then** the VCI rejects it with `0x02` (`PDU_ERR_INVALID_PARAMETERS`).
  - **AC-001.4**: **Given** an incoming 29-bit CAN response from `0x18DAF110`, **When** the VCI emits `0x81` `PDU_IT_RESULT`, **Then** `RX_CAN_or_ECU_ID (4B LE)` has Bit 31 set (`0x98DAF110`), whereas an 11-bit response from `0x7E8` has Bit 31 cleared (`0x000007E8`).

### FR-002: `MOD_GET_VERSION (0x01)` Extended Identity Payload (`SYS-043`)
- **Priority**: `Must`
- **Statement**: WHEN the Host sends `MOD_GET_VERSION` (`Msg_Type = 0x01`, `CLL_ID = 0x00`, `COP_ID = 0x00`, empty 0 B payload), the system SHALL respond with `0x80` ACK (`Status = 0x00`) containing `[Echo(0x01) | Vendor(8B ASCII NUL-padded) | SN(12B ASCII NUL-padded) | HW_Ver(3B: Maj/Min/Pat) | FW_Ver(3B: Maj/Min/Pat) | BD_ADDR(6B Big-Endian) | UID_Len(1B) | Controller_UID(UID_Len B MSB-first)]`.
- **Acceptance Criteria**:
  - **AC-002.1**: **Given** a running VCI, **When** the Host sends `MOD_GET_VERSION (0x01)` with `CLL_ID = 0x00`, `COP_ID = 0x00`, `Payload_Len = 0`, **Then** the VCI returns `0x80` ACK with `Status = 0x00` and a 40-byte payload (`1B Echo + 39B data`) where `Vendor` is `"OpenVCI\0"` (8 B, compile-time configurable), `SN` is the 12-character uppercase ASCII hex of the 6-byte base MAC, `HW_Ver` is `{1, 0, 0}`, `FW_Ver` is `{2, 1, 0}`, `BD_ADDR` is the 6-byte Big-Endian Bluetooth address, `UID_Len` is `6`, and `Controller_UID` is the 6-byte ESP32 eFuse base MAC in MSB-first order.
  - **AC-002.2**: **Given** the Host sends `MOD_GET_VERSION (0x01)` with non-zero `CLL_ID` or non-empty payload (`Payload_Len > 0`), **When** the VCI processes the command, **Then** the VCI responds with `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x01]`).

### FR-003: `MOD_IOCTL (0x02)` Standard & Vendor/Test Extensions
- **Priority**: `Must`
- **Statement**: WHEN the Host sends `MOD_IOCTL` (`Msg_Type = 0x02`, `CLL_ID = 0x00` or `0x01..0x08`, `COP_ID = 0x00`, payload `[IoCtl_ID(2B LE) | Opt_Param]`), the system SHALL execute ICD standard IOCTLs `0x0001` (`ReadVBATT`) and `0x0002` (`GetCableID`), SHALL retain vendor diagnostic/HIL IOCTLs `0xF001` (`GET_CAN_STATE`), `0xF002` (`SIM_INJECT_BUS_OFF`), `0xF003` (`SIM_GET_LAST_RX`), and `0xF004` (`SIM_INJECT_RX_FRAME`), and SHALL provide vendor IOCTL `0xF005` (`SET_BUS_MODE`: `[mode(1B): 0=SimLoopback, 1=PhysicalCAN]`) with boot default `PHYSICAL_CAN`.
- **Acceptance Criteria**:
  - **AC-003.1**: **Given** a running VCI, **When** the Host sends `MOD_IOCTL (0x02)` with `IoCtl_ID = 0x0001` (`ReadVBATT`) or `0x0002` (`GetCableID`), **Then** the VCI responds with `0x80` ACK (`Status = 0x00`, `Payload = [0x02 | uint32_le]`, 5 bytes total) containing the configured `VBATT_mV` or `Cable_ID`.
  - **AC-003.2**: **Given** the VCI has just completed Power-On Reset, **When** the Host queries `MOD_IOCTL (0x02)` with `IoCtl_ID = 0xF001` (`GET_CAN_STATE`), **Then** the returned `bus_mode` is `PHYSICAL_CAN (1)` and `bus_state` is `OFFLINE_STANDBY (0)`.
  - **AC-003.3**: **Given** zero CLLs are online, **When** the Host sends `MOD_IOCTL (0x02)` with `IoCtl_ID = 0xF005` and `mode = 0` (`SIM_LOOPBACK`), **Then** the VCI responds with `0x80` ACK (`Status = 0x00`, `Payload = [0x02]`) and subsequent `CLL_CONNECT (0x11)` commands operate in `SIM_LOOPBACK` mode.
  - **AC-003.4**: **Given** at least one CLL is online, **When** the Host sends `MOD_IOCTL (0x02)` with `IoCtl_ID = 0xF005`, **Then** the VCI rejects the request with `0x80` NACK (`Status = 0x03` `PDU_ERR_CLL_CONNECTED`, `Payload = [0x02]`) and preserves the active bus mode.
  - **AC-003.5**: **Given** `MOD_IOCTL (0x02)` is sent with `IoCtl_ID = 0xF005` and `mode > 1` or `Payload_Len != 3`, **When** processed, **Then** the VCI returns `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x02]`).
  - **AC-003.6**: **Given** `MOD_IOCTL (0x02)` is sent with `IoCtl_ID` `0xF001`–`0xF004`, **When** processed, **Then** the VCI returns `0x80` ACK prefixed with `Echo_Msg_Type = 0x02` followed by the preserved diagnostic/HIL return payload (and rejects `0xF002`–`0xF004` with `0x02` when not in `SIM_LOOPBACK` mode).

### FR-004: `GET_STATUS (0x05)` Compact D-PDU Status Query
- **Priority**: `Must`
- **Statement**: WHEN the Host sends `GET_STATUS` (`Msg_Type = 0x05`, `CLL_ID = 0x00..0x08`, `COP_ID = 0x00..0xFF`, empty 0 B payload), the system SHALL respond with `0x80` ACK (`Status = 0x00`) containing `[Echo(0x05) | D-PDU_Status_Code(2B LE) | Timestamp_us(4B LE)]` (7 bytes total) using ICD v1.1 16-bit status codes.
- **Acceptance Criteria**:
  - **AC-004.1**: **Given** CLL 1 is `OFFLINE` (or uncreated), `ONLINE` (idle), or `COMM_STARTED` (active/queued COP), **When** the Host sends `GET_STATUS (0x05)` with `CLL_ID = 1`, `COP_ID = 0x00`, **Then** the VCI returns `0x80` ACK (`Status = 0x00`, 7 B payload) with `D-PDU_Status_Code` equal to `0x8000` (`CLL_OFFLINE`), `0x8001` (`CLL_ONLINE`), or `0x8002` (`CLL_COMM_STARTED`) respectively and a valid monotonic `Timestamp_us`.
  - **AC-004.2**: **Given** `COP_ID = 5` is active or queued on CLL 1, **When** the Host sends `GET_STATUS (0x05)` with `CLL_ID = 1`, `COP_ID = 5`, **Then** the VCI returns `0x8011` (`COP_EXECUTING`), and once finished or not queued, returns `0x8010` (`COP_IDLE`).
  - **AC-004.3**: **Given** `CLL_ID = 0x00` and `COP_ID = 0x00`, **When** the Host sends `GET_STATUS (0x05)`, **Then** the VCI returns `0x8001` (`CLL_ONLINE`) if any CLL is online or `0x8000` (`CLL_OFFLINE`) if all CLLs are offline.
  - **AC-004.4**: **Given** `CLL_ID > 0x08` or `Payload_Len > 0`, **When** the Host sends `GET_STATUS (0x05)`, **Then** the VCI returns `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x05]`).

### FR-005: ComLogicalLink (CLL) Lifecycle (`CLL_CREATE 0x10`, `CLL_CONNECT 0x11`, `CLL_DISCONNECT 0x12`, `CLL_DESTROY 0x13`)
- **Priority**: `Must`
- **Statement**: The system SHALL manage up to 8 concurrent ComLogicalLinks (`CLL_ID = 0x01..0x08`) through the explicit four-command ICD v1.1 lifecycle: `CLL_CREATE (0x10)` with `[Protocol_ID(1B)]`, `CLL_CONNECT (0x11)` with empty 0 B payload, `CLL_DISCONNECT (0x12)` with empty 0 B payload, and `CLL_DESTROY (0x13)` with empty 0 B payload.
- **Acceptance Criteria**:
  - **AC-005.1**: **Given** CLL slot `C` (`1..8`) is uncreated, **When** the Host sends `CLL_CREATE (0x10)` with `CLL_ID = C`, `COP_ID = 0x00`, and `Protocol_ID` in `{0x01 (OBD_CAN), 0x02 (UDS_CAN), 0x05 (KWP_CAN)}`, **Then** the VCI initializes slot `C` with ICD v1.1 default ComParams, stores its `Protocol_ID`, marks it created (`CLL_OFFLINE`), and replies with `0x80` ACK (`Status = 0x00`, `Payload = [0x10]`).
  - **AC-005.2**: **Given** CLL `C` is already created, **When** the Host sends `CLL_CREATE (0x10)` for `CLL_ID = C`, **Then** the VCI rejects it with `0x80` NACK (`Status = 0x03` `PDU_ERR_CLL_CONNECTED`, `Payload = [0x10]`).
  - **AC-005.3**: **Given** CLL `C` is created and `CLL_OFFLINE`, **When** the Host sends `CLL_CONNECT (0x11)` with `Payload_Len = 0`, **Then** the VCI locks `CP_Baudrate` (or verifies it matches the locked baudrate of already-online CLLs, rejecting mismatches with `0x03` `PDU_ERR_CLL_CONNECTED`), activates the CAN interface in the configured bus mode if this is the first online CLL, transitions `C` to `0x8001` (`CLL_ONLINE`), emits `0x80` ACK (`Status = 0x00`, `Payload = [0x11]`), and emits `0x82` `PDU_IT_STATUS` with `0x8001`.
  - **AC-005.4**: **Given** CLL `C` is uncreated or `CLL_CONNECT (0x11)` has `Payload_Len != 0`, **When** processed, **Then** the VCI rejects it with `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x11]`).
  - **AC-005.5**: **Given** CLL `C` is `CLL_ONLINE` or `CLL_COMM_STARTED`, **When** the Host sends `CLL_DISCONNECT (0x12)` with `Payload_Len = 0`, **Then** the VCI cancels active/queued COPs on `C`, transitions `C` to `0x8000` (`CLL_OFFLINE`), stops the CAN interface to Offline Standby if `C` was the last online CLL, emits `0x80` ACK (`Status = 0x00`, `Payload = [0x12]`), and emits `0x82` `PDU_IT_STATUS` with `0x8000`.
  - **AC-005.6**: **Given** CLL `C` is created (either `OFFLINE` or `ONLINE`), **When** the Host sends `CLL_DESTROY (0x13)` with `Payload_Len = 0`, **Then** the VCI disconnects `C` if online (emitting `0x82` `CLL_OFFLINE` and stopping CAN if last online CLL), removes all dynamic `PDU_FLT_PASS` filter slots owned by `C`, frees slot `C` to Uncreated, and emits `0x80` ACK (`Status = 0x00`, `Payload = [0x13]`).

### FR-006: `SET_COM_PARAM (0x20)` & `GET_COM_PARAM (0x22)` ICD Alignment & Vendor Telemetry
- **Priority**: `Must`
- **Statement**: WHEN the Host sends `SET_COM_PARAM (0x20)` (`[Param_ID(2B LE) | Param_Value(4B LE)]`, 6 B) or `GET_COM_PARAM (0x22)` (`[Param_ID(2B LE)]`, 2 B) on a valid CLL (`CLL_ID = 0x01..0x08`), the system SHALL map all standard CAN/All ComParams (`0x0001`–`0x000A`, `0x0010`–`0x0018`, `0x0020`–`0x0025`, `0x0030`–`0x0034`) to their exact ICD v1.1 IDs, defaults, and valid ranges, SHALL validate and store deferred CAN/UDS/TesterPresent ComParams for echo via `GET_COM_PARAM`, and SHALL retain read-only wireless telemetry ComParams (`0xF001`–`0xF00A` BLE, `0xF011`–`0xF01A` BTC) on `GET_COM_PARAM (0x22)`.
- **Acceptance Criteria**:
  - **AC-006.1**: **Given** a newly created CAN CLL (`0x01`/`0x02`/`0x05`), **When** the Host queries each ICD CAN/All ComParam via `GET_COM_PARAM (0x22)`, **Then** the VCI responds with `0x80` ACK (`Status = 0x00`, `Payload = [0x22 | Param_ID(2B LE) | Param_Value(4B LE)]`, 7 B) matching every default in [HOST_VCI_ICD_v1.1.md §3](../../HOST_VCI_ICD_v1.1.md#3-configurable-iso-22900-2-comparams-set_com_param-0x20--get_com_param-0x22) (including `CP_Baudrate=500000`, `CP_AddressingMode=0`, `CP_CanPhysReqId=0x7E0`, `CP_CanFuncReqId=0x7DF`, `CP_CanRespUSDTId=0x7E8`, `CP_CanFillerByteHandling=1`, `CP_CanFillerByte=0xCC`, `CP_As=25`, `CP_Bs=75`, `CP_Cr=150`, `CP_BlockSize=0`, `CP_StMin=0`, `CP_WftMax=16`, `CP_BlockSizeOverride=0xFFFF`, `CP_StMinOverride=0xFFFF`, `CP_Ar=25`, `CP_P2Max=50`, `CP_P2Star=5000`, `CP_P3Phys=50`, `CP_RC78Handling=2`, `CP_RC78CompletionTimeout=25000`, `CP_P3Func=50`, `CP_TesterPresentHandling=0`, `CP_TesterPresentAddrMode=0`, `CP_TesterPresentCycleTime=2000`, `CP_TesterPresentReqRsp=0`, `CP_TesterPresentMessage=0x00803E02`).
  - **AC-006.2**: **Given** a created CAN CLL, **When** the Host sends `SET_COM_PARAM (0x20)` with an out-of-range value (e.g., `CP_Baudrate` not in `{250000, 500000}`, `CP_CanFillerByteHandling > 1`, `CP_StMin` in `0x80..0xF0` or `> 0xF9`, `CP_P2Max < 10` or `> 5000`, or invalid 11-bit/29-bit CAN ID), **Then** the VCI rejects it with `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x20]`) and preserves the prior value.
  - **AC-006.3**: **Given** a created CAN CLL, **When** the Host sets a deferred CAN/UDS/TesterPresent ComParam (`0x0008`–`0x000A`, `0x0015`–`0x0018`, `0x0023`–`0x0024`, `0x0030`–`0x0034`) within its valid ICD range, **Then** `SET_COM_PARAM (0x20)` succeeds (`0x00`) and `GET_COM_PARAM (0x22)` returns the stored value.
  - **AC-006.4**: **Given** a valid CLL or module query, **When** the Host queries any vendor telemetry ComParam (`0xF001`–`0xF00A` or `0xF011`–`0xF01A`) via `GET_COM_PARAM (0x22)`, **Then** the VCI returns `0x80` ACK (`Status = 0x00`, `[0x22 | Param_ID(2B) | Value(4B)]`), and if `SET_COM_PARAM (0x20)` targets any `0xF0xx` read-only telemetry ComParam, **Then** the VCI returns `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`).
  - **AC-006.5**: **Given** a CLL is already `CLL_ONLINE`, **When** the Host attempts to change `CP_Baudrate (0x0001)` to a value different from the locked bus baudrate, **Then** the VCI rejects it with `0x80` NACK (`Status = 0x03` `PDU_ERR_CLL_CONNECTED`, `Payload = [0x20]`).

### FR-007: `SET_FILTER (0x21)` Dynamic RX Pass Filter Management
- **Priority**: `Must`
- **Statement**: WHEN the Host sends `SET_FILTER` (`Msg_Type = 0x21`, `CLL_ID = 0x01..0x08`, `COP_ID = 0x00`, payload `[Filter_Num(1B: 0..15) | Filter_Type(1B: 0=Disable, 1=Pass) | Mask_ID(4B LE) | Pattern_ID(4B LE)]`, 10 B), the system SHALL configure or disable the specified dynamic filter slot (`0..15`) for that CLL using universal Bit 31 (`IDE`) encoding in `Mask_ID` and `Pattern_ID`, where Bit 31 = `1` in `Mask_ID` enforces matching the `IDE` bit of `Pattern_ID`.
- **Acceptance Criteria**:
  - **AC-007.1**: **Given** a created CLL `C`, **When** the Host sends `SET_FILTER (0x21)` with `Filter_Num = 0`, `Filter_Type = 1` (`Pass`), `Mask_ID = 0x800007FF` (enforcing `IDE = 0` and all 11 bits), and `Pattern_ID = 0x00000700`, **Then** the VCI activates slot 0 owned by CLL `C`, returns `0x80` ACK (`Status = 0x00`, `Payload = [0x21]`), accepts 11-bit Data Frames with ID `0x700`, and rejects 29-bit frames with ID `0x700`.
  - **AC-007.2**: **Given** slot `N` is active and owned by CLL `C`, **When** the Host sends `SET_FILTER (0x21)` with `CLL_ID = C`, `Filter_Num = N`, `Filter_Type = 0` (`Disable`), **Then** the VCI disables slot `N` and returns `0x80` ACK (`Status = 0x00`, `Payload = [0x21]`).
  - **AC-007.3**: **Given** `SET_FILTER (0x21)` is sent with `Filter_Num > 15`, `Filter_Type > 1`, `Payload_Len != 10`, uncreated `CLL_ID`, or out-of-range CAN ID bits (Bit 31 = `0` with bits `11..30` non-zero on `Pattern_ID`, or bits `29..30` non-zero when Bit 31 = `1`), **When** processed, **Then** the VCI returns `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x21]`).
  - **AC-007.4**: **Given** CLL `C1` owns active filter slot `N`, **When** CLL `C2` (`C2 != C1`) attempts to overwrite or disable slot `N`, **Then** the VCI rejects the request with `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x21]`) and leaves `C1`'s filter intact.

### FR-008: `START_COM_PRIMITIVE (0x30)` & `CANCEL_COM_PRIMITIVE (0x31)` Alignment
- **Priority**: `Must`
- **Statement**: WHEN the Host sends `START_COM_PRIMITIVE` (`Msg_Type = 0x30`, `CLL_ID = 0x01..0x08`, `COP_ID = 0x01..0xFF`, payload `[Prim_Type(1B: 1=Send, 2=SendRecv) | NumSend(1B: 0=Inf) | NumRecv(1B: 0xFF=Multi) | Cycle_ms(2B LE) | CAN_ID(4B LE) | N-PDU(1..4095B)]`), the system SHALL validate `Prim_Type`, `CAN_ID` (with Bit 31 `IDE`), and queue capacity (4 slots per CLL, returning `0x04` `PDU_ERR_COMM_PC_TO_VCI_OVERRUN` when full), and execute the primitive with `NumSend = 0` treated as infinite cyclic transmission; WHEN the Host sends `CANCEL_COM_PRIMITIVE` (`Msg_Type = 0x31`, `CLL_ID = 0x01..0x08`, `COP_ID = 0x01..0xFF`, 0 B payload), the system SHALL abort the specified `COP_ID` or, when `COP_ID = 0xFF`, SHALL abort all active and queued primitives on that CLL.
- **Acceptance Criteria**:
  - **AC-008.1**: **Given** CLL 1 is `CLL_ONLINE`, **When** the Host sends `START_COM_PRIMITIVE (0x30)` with `Prim_Type = 2` (`SendRecv`), `NumSend = 1`, `NumRecv = 1`, `Cycle_ms = 0`, `CAN_ID = 0x000007DF` (or `0` to use CLL default), and `N-PDU = 0x01 0x0C`, **Then** the VCI returns `0x80` ACK (`Status = 0x00`, `Payload = [0x30]`), emits `0x82` `COP_EXECUTING (0x8011)`, transmits the request, emits `0x81` `PDU_IT_RESULT`, and emits `0x82` `COP_FINISHED (0x8012)`.
  - **AC-008.2**: **Given** CLL 1 is `CLL_ONLINE`, **When** the Host sends `START_COM_PRIMITIVE (0x30)` with `Prim_Type = 1` (`Send`), **Then** the VCI transmits the N-PDU without waiting for an ECU response (`NumRecv` ignored/treated as 0) and completes with `0x82` `COP_FINISHED (0x8012)`.
  - **AC-008.3**: **Given** CLL 1 is `CLL_ONLINE`, **When** the Host starts a cyclic primitive with `NumSend = 0` (`Inf`) and `Cycle_ms = 100`, **Then** the VCI transmits periodically until the Host sends `CANCEL_COM_PRIMITIVE (0x31)` for that `COP_ID` (or `COP_ID = 0xFF`), at which point the VCI halts transmission, emits `0x82` `COP_CANCELLED (0x8013)`, and returns `0x80` ACK (`Status = 0x00`, `Payload = [0x31]`).
  - **AC-008.4**: **Given** CLL 1 has 4 queued/active primitives, **When** the Host sends a 5th `START_COM_PRIMITIVE (0x30)`, **Then** the VCI rejects it with `0x80` NACK (`Status = 0x04` `PDU_ERR_COMM_PC_TO_VCI_OVERRUN`, `Payload = [0x30]`).
  - **AC-008.5**: **Given** CLL 1 has multiple active/queued primitives (`COP_ID = 1, 2, 3`), **When** the Host sends `CANCEL_COM_PRIMITIVE (0x31)` with `COP_ID = 0xFF`, **Then** the VCI cancels all three primitives on CLL 1, emits `0x82` `COP_CANCELLED (0x8013)` for each, and returns `0x80` ACK (`Status = 0x00`, `Payload = [0x31]`).
  - **AC-008.6**: **Given** `START_COM_PRIMITIVE (0x30)` is sent with `Prim_Type` not in `{1, 2}`, `COP_ID == 0`, `Payload_Len < 10`, or while CLL is `OFFLINE`/uncreated, **When** processed, **Then** the VCI rejects it with `0x80` NACK (`Status = 0x02` `PDU_ERR_INVALID_PARAMETERS`, `Payload = [0x30]`).

### FR-009: Asynchronous Event Code Alignment (`0x81`, `0x82`, `0x83`)
- **Priority**: `Must`
- **Statement**: The system SHALL emit all asynchronous VCI-to-Host events using ICD v1.1 16-bit codes: `0x82` `PDU_IT_STATUS` (`0x8000` `CLL_OFFLINE`, `0x8001` `CLL_ONLINE`, `0x8002` `CLL_COMM_STARTED`, `0x8010` `COP_IDLE`, `0x8011` `COP_EXECUTING`, `0x8012` `COP_FINISHED`, `0x8013` `COP_CANCELLED`) and `0x83` `PDU_IT_ERROR` (`0x9001` `PDU_ERR_EVT_RX_TIMEOUT`, `0x9002` `PDU_ERR_EVT_RX_ERROR`, `0x9003` `PDU_ERR_EVT_PROT_ERR`) paired with ICD v1.1 `Vendor_SubCode` values (`0x0000` `NONE`, `0x0001` `CAN_BUS_OFF`, `0x0002` `CAN_N_AS`, `0x0003` `CAN_N_BS`, `0x0004` `CAN_N_CR`, `0x0005` `CAN_RX_OVFLW_DL`, `0x0006` `CAN_RX_OVFLW_CH`, `0x0007` `CAN_WRONG_SN`, `0x000B` `WIRELESS_TX_OVERRUN`).
- **Acceptance Criteria**:
  - **AC-009.1**: **Given** a `SendRecv` request times out after `CP_P2Max`, **When** the VCI reports the timeout, **Then** it emits `0x83` `PDU_IT_ERROR` with `Error_Code = 0x9001` (`PDU_ERR_EVT_RX_TIMEOUT`) and `Vendor_SubCode = 0x0000` (`NONE`).
  - **AC-009.2**: **Given** a Multi-Frame ISO-TP transfer experiences an `N_Bs` or `N_Cr` timeout, **When** the VCI reports the error, **Then** it emits `0x83` `PDU_IT_ERROR` with `Error_Code = 0x9001` (`PDU_ERR_EVT_RX_TIMEOUT`) and `Vendor_SubCode = 0x0003` (`CAN_N_BS`) or `0x0004` (`CAN_N_CR`) respectively.
  - **AC-009.3**: **Given** a CAN Bus-Off fault occurs (physical or simulated via `0xF002`), **When** the VCI reports the error, **Then** it emits `0x83` `PDU_IT_ERROR` with `Error_Code = 0x9003` (`PDU_ERR_EVT_PROT_ERR`) and `Vendor_SubCode = 0x0001` (`CAN_BUS_OFF`).
  - **AC-009.4**: **Given** a Multi-Frame RX encounters a wrong Consecutive Frame sequence number or exceeds 4,095 bytes, **When** the VCI reports the error, **Then** it emits `0x83` `PDU_IT_ERROR` with `Error_Code = 0x9003` (`PDU_ERR_EVT_PROT_ERR`) and `Vendor_SubCode = 0x0007` (`CAN_WRONG_SN`) or `0x0005` (`CAN_RX_OVFLW_DL`).

### FR-010: Transitional FOTA Wire Protocol Alignment (`0x70`–`0x73`)
- **Priority**: `Must`
- **Statement**: WHEN the Host performs wireless Bluetooth OTA updates over an encrypted Bluetooth link with zero online CLLs, the system SHALL process `FOTA_BEGIN (0x70)` (`[Image_Size(4B LE) | SVN(2B LE)]`), `FOTA_DATA (0x71)` (`[Offset(4B LE) | Chunk(1..1024B)]`), `FOTA_VERIFY (0x72)` (`[ECDSA_Sig(64B) | SHA256(32B)]`), and `FOTA_ABORT (0x73)` (0 B) using ICD v1.1 status codes (`0x00`, `0x02`, `0x03`, `0x05`, `0x06`, `0x07`) and `Echo_Msg_Type` in every `0x80` ACK, capping `Max_Chunk_Size` to `1024` bytes on both BT Classic SPP and BLE NUS, verifying the trailing 32-byte `SHA256` in `FOTA_VERIFY`, and treating `SVN (2B)` and `ECDSA_Sig (64B)` as placeholders until Feature 6.
- **Acceptance Criteria**:
  - **AC-010.1**: **Given** an encrypted BT Classic SPP or BLE NUS session with zero online CLLs, **When** the Host sends `FOTA_BEGIN (0x70)` with `[Image_Size(4B) | SVN(2B)]` (6 B, `0 < Image_Size <= slot_size`), **Then** the VCI responds with `0x80` ACK (`Status = 0x00`, 7 B payload `[0x70 | Max_Chunk_Size(2B: 1024) | Max_Slot_Size(4B)]`).
  - **AC-010.2**: **Given** an active FOTA session, **When** the Host sends `FOTA_DATA (0x71)` with `Offset == Next_Expected_Offset` and `1 <= len(Chunk) <= 1024`, **Then** the VCI writes the chunk, updates the running SHA-256, and returns `0x80` ACK (`Status = 0x00`, 5 B payload `[0x71 | Next_Expected_Offset(4B)]`); if `Offset != Next_Expected_Offset`, **Then** the VCI returns `0x06` (`PDU_ERR_FOTA_OFFSET`); if `len(Chunk) > 1024` or a flash error occurs, **Then** the VCI returns `0x07` (`PDU_ERR_FOTA_FLASH`).
  - **AC-010.3**: **Given** all `Image_Size` bytes have been staged, **When** the Host sends `FOTA_VERIFY (0x72)` with `[ECDSA_Sig(64B) | SHA256(32B)]` (96 B) whose trailing 32-byte `SHA256` matches the staged image, **Then** the VCI validates the ESP32 app image, sets the boot partition, emits `0x80` ACK (`Status = 0x00`, `Payload = [0x72]`), waits 500 ms, and reboots into the new slot.
  - **AC-010.4**: **Given** a staged image whose computed SHA-256 does not match the trailing 32 bytes of `FOTA_VERIFY (0x72)` (or transfer is incomplete), **When** `FOTA_VERIFY (0x72)` is received, **Then** the VCI aborts staging, does not switch boot partitions, and returns `0x80` NACK (`Status = 0x05` `PDU_ERR_AUTH_REQUIRED / SIG_FAIL`, `Payload = [0x72]`).
  - **AC-010.5**: **Given** an active FOTA session, **When** the Host sends `FOTA_ABORT (0x73)` (0 B), **Then** the VCI aborts staging, restores the connected LED state without dropping the Bluetooth connection, and returns `0x80` ACK (`Status = 0x00`, `Payload = [0x73]`).
  - **AC-010.6**: **Given** a `FOTA_BEGIN (0x70)` arrives over unencrypted transport (e.g., USB-UART0) or while any CLL is online, **When** processed, **Then** the VCI rejects it with `0x05` (`PDU_ERR_AUTH_REQUIRED`) or `0x03` (`PDU_ERR_CLL_CONNECTED`) respectively.

### FR-011: Deferred ICD Opcodes, Protocols, IOCTLs, and K-Line ComParams Rejection
- **Priority**: `Must`
- **Statement**: WHEN the Host sends any ICD v1.1 opcode, protocol, IOCTL, or K-Line ComParam deferred to Features 5–7 (`AUTH_START 0x03`, `AUTH_CHECK 0x04`, `CLL_CREATE` with `Protocol_ID` `0x03` or `0x04`, `MOD_IOCTL` with `IoCtl_ID` `0x0003` or `0x0004`, or `SET_COM_PARAM`/`GET_COM_PARAM` with `Param_ID` `0x0040`–`0x004B` on a CAN CLL), the system SHALL respond with `0x80` NACK (`Status = 0x01` `PDU_ERR_FCT_NOT_SUPPORTED`, `Payload = [Echo_Msg_Type]`) while keeping diagnostic commands unlocked until Feature 5.
- **Acceptance Criteria**:
  - **AC-011.1**: **Given** a running VCI, **When** the Host sends `AUTH_START (0x03)` or `AUTH_CHECK (0x04)`, **Then** the VCI returns `0x80` NACK (`Status = 0x01`, `Payload = [0x03]` or `[0x04]`).
  - **AC-011.2**: **Given** an uncreated CLL slot, **When** the Host sends `CLL_CREATE (0x10)` with `Protocol_ID = 0x03` (`KWP_KLINE`) or `0x04` (`ISO9141_KLINE`), **Then** the VCI returns `0x80` NACK (`Status = 0x01`, `Payload = [0x10]`) and leaves the slot uncreated.
  - **AC-011.3**: **Given** a running VCI, **When** the Host sends `MOD_IOCTL (0x02)` with `IoCtl_ID = 0x0003` (`IOCTL_FAST_INIT`) or `0x0004` (`IOCTL_FIVE_BAUD_INIT`), **Then** the VCI returns `0x80` NACK (`Status = 0x01`, `Payload = [0x02]`).
  - **AC-011.4**: **Given** a created CAN CLL, **When** the Host sends `SET_COM_PARAM (0x20)` or `GET_COM_PARAM (0x22)` with any `Param_ID` in `0x0040..0x004B`, **Then** the VCI returns `0x80` NACK (`Status = 0x01`, `Payload = [0x20]` or `[0x22]`).

### FR-012: PC Host Clients & Automated Verification Suite Alignment
- **Priority**: `Must`
- **Statement**: The PC host client library (`pc_app/dpdu_client.py`), interactive/OTA tools (`pc_app/obd_scanner_app.py`, `pc_app/bt_classic_client.py`, `pc_app/vci_ota.py`, `pc_app/vci_fw_update.py`, `pc_app/test_vci_ota.py`), and automated test suites (`tests/*.py`) SHALL be updated to construct, send, and validate ICD v1.1 frames exclusively (including `Echo_Msg_Type` verification on `0x80` ACKs, explicit `CLL_CREATE`/`CLL_CONNECT`/`CLL_DISCONNECT`/`CLL_DESTROY`, `MOD_IOCTL 0xF005` for loopback test setup, and ICD v1.1 FOTA framing).
- **Acceptance Criteria**:
  - **AC-012.1**: **Given** the updated firmware flashed on live ESP32 hardware, **When** `pc_app/dpdu_client.py` and the HIL verification suites in `tests/` execute against the device, **Then** every `0x80` ACK is validated for `Payload[0] == expected_msg_type` and all existing OBD-II, Multi-Frame ISO-TP, CAN DLL Hardening, and FOTA test flows pass 100%.

---

## 6. Non-Functional Requirements

| ID | Category | Priority | Requirement (Measurable) | Verification Method |
| :--- | :--- | :--- | :--- | :--- |
| `NFR-001` | Performance | `Must` | Synchronous `0x80` `CMD_ACK_NACK` latency SHALL remain `<= 20 ms` across all commands (`0x01`–`0x73`) over USB-UART, BT Classic SPP, and BLE NUS (`SYS-032`). | Hardware timing test |
| `NFR-002` | Compatibility | `Must` | 100% of implemented wire opcodes, byte offsets, endianness, ComParam IDs, and status/error/subcode constants SHALL match [HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md) with zero deviations. | Protocol conformance test & code review |
| `NFR-003` | Reliability | `Must` | Zero dynamic heap allocation (`malloc`/`free`) SHALL be introduced in the Core 0 command parser, `0x80` ACK emitter, or Core 1 real-time D-PDU/CAN paths; maximum packet payload buffer SHALL accommodate full 4,095-byte N-PDUs with 9-byte `START_COM_PRIMITIVE` / `PDU_IT_RESULT` headers (`4,104` bytes). | Code review & static analysis |
| `NFR-004` | Safety | `Must` | At Power-On Reset, `bus_mode` SHALL default to `PHYSICAL_CAN` in `OFFLINE_STANDBY` (no CAN TX dominant bits driven) until explicitly connected via `CLL_CREATE` + `CLL_CONNECT`. | Hardware boot verification |
| `NFR-005` | Maintainability | `Should` | All ICD v1.1 opcodes, status codes, ComParam IDs, and vendor extensions (`0xF0xx`) SHALL be defined as single-source named constants in firmware headers and `pc_app/dpdu_client.py` with zero magic numbers. | Code review |

---

## 7. Constraints, Assumptions & Dependencies

### Constraints
- **Locked Wire Specification**: [HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md) is locked with the Host App developer; no standard ICD opcode, payload field, or code value may be altered.
- **No Legacy Wire Compatibility**: This feature intentionally performs a clean cutover from legacy opcodes (`0x01`–`0x13`) to ICD v1.1; firmware and `pc_app/`/`tests/` must be updated atomically in the same feature delivery.
- **Embedded Resource Limits**: ESP32-D0WD-V3 dual-core architecture (Core 0 Host I/O & FOTA, Core 1 Real-Time D-PDU/CAN), deterministic static RAM allocation.

### Assumptions
- All 5 scoping & transition decisions (boot default `PHYSICAL_CAN` + `0xF005` `SetBusMode`; transitional FOTA `1024 B` chunk cap and `ECDSA_Sig` placeholder; `MOD_GET_VERSION` identity values with `"OpenVCI\0"`; retained `0xF0xx` vendor IOCTLs & telemetry ComParams; Option A validate-and-store for deferred CAN/UDS/TesterPresent ComParams) were explicitly confirmed by the stakeholder prior to drafting.

### Dependencies
- **Upstream Completed Feature**: Feature 1 (`can-dll-hardening`, commit `8c8ffbd`) provides Safe Boot Standby, `CP_CanFillerByteHandling`, 16-slot `PDU_FLT_PASS` filtering, and Bus-Off `>= 1,000 ms` recovery.
- **Downstream Features**: Features 3–8 (`isotp-uds-complete`, `dpdu-tester-present-and-info`, `app-mutual-auth`, `fota-ecdsa-signing`, `kline-kwp2000-iso9141`, `bt-perf-and-3led-status`) depend on this aligned ICD v1.1 baseline.

---

## 8. Edge Cases & Risk Register

| Risk / Edge Case | Impact | Expected Handling / Mitigation |
| :--- | :--- | :--- |
| **4,095-byte N-PDU Payload Size Boundary** | High | Both `START_COM_PRIMITIVE (0x30)` and `PDU_IT_RESULT (0x81)` have a 9-byte header preceding the N-PDU (`9 + 4095 = 4,104 B`, whereas legacy `DPDU_MAX_PAYLOAD` was `4,103 B`). Expand max payload acceptance to `4,104 B` so maximum-length ISO-TP N-PDUs never truncate or fail header parsing. |
| **Legacy `NumSend = 0xFF` vs. ICD `NumSend = 0`** | High | In legacy firmware, `0xFF` meant continuous cyclic polling; in ICD v1.1, `0` means Infinite (`NumSend = 0`) and `1..255` are finite send counts. Update both firmware and PC test scripts to treat `0` as Infinite. |
| **Disconnecting Wireless Link with Active CLLs** | Medium | Autonomous `PDUDestruct` on BLE/BT Classic disconnect must still halt all COPs, transition online CLLs to `OFFLINE`, clear dynamic filters, stop CAN to Standby, and reset CLL slots cleanly. |
| **FOTA During Active CLL or Diagnostic Cmd During FOTA** | High | `FOTA_BEGIN (0x70)` with any CLL online returns `0x03` (`PDU_ERR_CLL_CONNECTED`); diagnostic commands arriving while FOTA is active return `0x03` (`PDU_ERR_CLL_CONNECTED` / busy) or `0x07` (`PDU_ERR_FOTA_FLASH`) without corrupting flash staging. |
| **Filter Slot Re-use & Cross-CLL Isolation** | Medium | `SET_FILTER (0x21)` indexes slots `0..15` directly; track owning `CLL_ID` per slot so `CLL_DESTROY (0x13)` frees only that CLL's slots and one CLL cannot overwrite another CLL's active slot. |
| **29-bit vs 11-bit `Mask_ID` Bit 31 Handling** | Medium | In `SET_FILTER (0x21)`, if Bit 31 of `Mask_ID` is `1`, the filter enforces exact `IDE` match against Bit 31 of `Pattern_ID`; if Bit 31 of `Mask_ID` is `0`, `IDE` is don't-care while Bits `0..28` are masked normally. |

---

## 9. Open Questions

- None — all scoping and transition decisions have been confirmed by the user.
