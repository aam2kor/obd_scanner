# Code Review Report: VCI Firmware Update over Bluetooth

- **Feature Slug**: `bt-firmware-update`
- **Owner**: `sw-code-reviewer`
- **Status**: `Approved`
- **Verdict**: `Approved`
- **Review Round**: `3`
- **Last Updated**: `2026-11-27`
- **Upstream Artifacts**: [02-design.md](./02-design.md) | [03-implementation.md](./03-implementation.md)

---

## 1. Executive Summary

All Round 1 findings (`CR-001` through `CR-006`) have been cleanly resolved in Round 2. The firmware implementation (`partitions.csv`, `sdkconfig.defaults`, `src/vci_config.h`, `src/led_status.{h,c}`, `src/dpdu_protocol.{h,c}`, `src/ota_manager.{h,c}`, `src/main.c`) is deterministic, defensive, and adheres strictly to `02-design.md`, while the refactored PC host engine (`pc_app/vci_ota.py`, `pc_app/vci_fw_update.py`, `pc_app/obd_scanner_app.py`, `pc_app/dpdu_client.py`) is modular, readable, and backed by 11 passing host unit tests (`pc_app/test_vci_ota.py`). With `0 Blocker` and `0 Major` findings open, the implementation is **Approved** for independent verification by `sw-tester`.

| Severity | Open | Resolved |
| :--- | :---: | :---: |
| `Blocker` | 0 | 0 |
| `Major` | 0 | 1 |
| `Minor` | 0 | 4 |
| `Nit` | 0 | 1 |

---

## 2. Strengths Observed

- **Embedded C Determinism & Resource Safety (`src/ota_manager.c`)**: Zero heap allocations in OTA hot paths, overflow-safe `uint64_t` offset+length bounds check, constant-time SHA-256 comparison (`ota_constant_time_equal`), defensive `NULL` guards in `ota_get_cmd_payload()` callers, clean `esp_ota_end()` handle ownership, and lock-free deferred abort via `ota_manager_request_abort()` / `ota_manager_poll()`.
- **Partition & Rollback Correctness (`partitions.csv`, `sdkconfig.defaults`, `src/main.c`)**: Exact 64 KB app alignment (`ota_0` at `0x20000`, `ota_1` at `0x210000`, 1.9375 MB each, ending at `0x400000`), exact `nvs`/`phy_init` offset preservation, `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` without anti-rollback, and `ota_manager_confirm_boot_if_pending()` placed at the end of `app_main()` after core and dual-mode BT init succeed.
- **Clean LED Mode Extension & Protection (`src/led_status.c`, `src/dpdu_protocol.c`)**: Named timing constants replace raw magic numbers, `VCI_LED_OTA_UPDATE` (5 Hz blink) takes precedence over activity pulses, and `dpdu_protocol.c` guards disconnect LED resets with `if (!ota_manager_is_active())`.
- **Modular PC Host OTA Engine (`pc_app/vci_ota.py`)**: Clean separation of protocol phases (`_query_pre_version`, `_ota_begin`, `_ota_stream_chunks`, `_ota_commit`) with unified `_OtaTransferError` / `_error_result` handling and comprehensive unit tests including mid-transfer abort and `CancelledError` paths.

---

## 3. Clean-Coding Rubric Summary

| Dimension | Assessment (`Pass` / `Needs Work`) | Notes |
| :--- | :--- | :--- |
| Design Conformance | `Pass` | Matches `02-design.md` interfaces, opcodes `0x10`–`0x13`, status codes `0x10`–`0x16`, partition layout, and ADRs; PSA Crypto deviation is documented and verified. |
| Naming & Readability | `Pass` | Clear intent-revealing names, named constants, and accurate doc comments across C and Python (`CR-005` resolved). |
| Modularity, Cohesion & SOLID | `Pass` | Firmware modules and refactored `pc_app/vci_ota.py` helpers each have a single clear responsibility (`CR-001` resolved). |
| Error Handling & Resource Safety | `Pass` | Explicit boundary checks, defensive `NULL` guards (`CR-003`), pre-disconnect file validation (`CR-002`), and LED state preservation (`CR-004`). |
| Security & Correctness Hygiene | `Pass` | Encrypted-wireless-only gate, constant-time SHA-256 compare, overflow-safe chunk bounds, and safe `VCI_OTA_STATE_REBOOTING` transition. |
| Testability & Unit Test Quality | `Pass` | 11 meaningful host unit tests in `pc_app/test_vci_ota.py`, including mid-transfer `OTA_DATA` error abort and `CancelledError` abort (`CR-006` resolved). |

---

## 4. Findings

### CR-001: Decompose 314-Line `run_firmware_update()` Monolith & Deduplicate `OtaResult` Error Returns
- **Severity**: `Major`
- **Category**: `SOLID / Modularity`
- **Status**: `Resolved` (Round 2)
- **Location**: `pc_app/vci_ota.py:241-525`
- **Observation**: `run_firmware_update()` spanned 314 lines with 7 mixed responsibilities and 9 duplicated `OtaResult(success=False, ...)` blocks.
- **Resolution Verified**: Refactored into `_OtaTransferError`, `_error_result()`, `_query_pre_version()`, `_ota_begin()`, `_ota_stream_chunks()`, and `_ota_commit()`, reducing `run_firmware_update()` to a clean top-level orchestrator with centralized error/abort handling.

### CR-002: Validate Firmware File Path Before Disconnecting Active CLLs in Interactive Menu Option `[9]`
- **Severity**: `Minor`
- **Category**: `Error Handling`
- **Status**: `Resolved` (Round 2)
- **Location**: `pc_app/obd_scanner_app.py:1040-1065`
- **Observation**: Menu option `9` previously disconnected active CLLs before validating the local `.bin` file path.
- **Resolution Verified**: Calls `validate_firmware_file(fw_path)` prior to `pdu_disconnect(cll_id=0)` and `continue`s back to the menu on invalid input without disrupting active CLLs.

### CR-003: Defensive NULL Return in `ota_get_cmd_payload()` When `ext_payload` Is Missing
- **Severity**: `Minor`
- **Category**: `Error Handling`
- **Status**: `Resolved` (Round 2)
- **Location**: `src/ota_manager.c:169-175`, `src/ota_manager.c:204-208`, `src/ota_manager.c:269-273`
- **Observation**: `ota_get_cmd_payload()` previously fell back to the 72-byte inline `cmd->payload` buffer if `ext_payload` was `NULL` for an oversized length.
- **Resolution Verified**: Returns `cmd->ext_payload` directly (yielding `NULL` if absent) when `cmd->length > DPDU_CMD_INLINE_MAX`, with explicit `if (pld == NULL)` checks emitting `PDU_STATUS_INVALID_ARG` in `ota_handle_begin()` and `ota_handle_data()`.

### CR-004: Prevent `PDU_CMD_DISCONNECT` From Clobbering `VCI_LED_OTA_UPDATE` While Update Mode Is Active
- **Severity**: `Minor`
- **Category**: `Design`
- **Status**: `Resolved` (Round 2)
- **Location**: `src/dpdu_protocol.c:371-373`, `src/dpdu_protocol.c:558-560`
- **Observation**: `dpdu_engine_destruct_all()` and `PDU_CMD_DISCONNECT` unconditionally set `VCI_LED_DISCONNECTED`.
- **Resolution Verified**: Both calls are now guarded with `if (!ota_manager_is_active())`.

### CR-005: Update Stale Header Comment in `src/ota_manager.c` Referencing mbedTLS Instead of PSA Crypto
- **Severity**: `Nit`
- **Category**: `Naming`
- **Status**: `Resolved` (Round 2)
- **Location**: `src/ota_manager.c:6`
- **Observation**: Header comment referenced `mbedTLS SHA-256` instead of `PSA Crypto SHA-256 (psa/crypto.h)`.
- **Resolution Verified**: Updated accurately on line 6.

### CR-006: Add Unit Tests for Mid-Transfer `OTA_DATA` Error Abort and `CancelledError` / Ctrl-C Abort
- **Severity**: `Minor`
- **Category**: `Testability`
- **Status**: `Resolved` (Round 2)
- **Location**: `pc_app/test_vci_ota.py:361-405`
- **Observation**: Mid-transfer `OTA_DATA` error abort and `CancelledError` abort paths lacked explicit unit test coverage.
- **Resolution Verified**: Added `test_mid_transfer_data_error_sends_abort` and `test_cancelled_error_mid_transfer_sends_abort`, both asserting `vci.aborted is True` and `res.exit_code == EXIT_TRANSFER_ERR` (11/11 unit tests pass).

---

## 5. Round 3 Delta Verification (`BUG-001` Fix)

- **Scope Audited**: `pc_app/obd_scanner_app.py:282-287`, `pc_app/vci_ota.py:111-167`, `pc_app/test_vci_ota.py:406-450`.
- **Assessment**: **Clean / Approved** (`0` new findings).
  - `LeanDpduBleClient.connect_ble()` defensively calls `backend._acquire_mtu()` when available on BlueZ backends without risking failure on other Bleak backends.
  - `pc_app/vci_ota.py` cleanly decomposes BLE chunk sizing into `_clamp_ble_write_size()`, `_get_nus_rx_max_write()`, and `_resolve_ble_write_chunk_size()`, acquiring MTU once when `_mtu_size is None`, preferring characteristic `max_write_without_response_size`, avoiding Bleak's default-MTU warning, and clamping safely to `[20, 244]` bytes.
  - `pc_app/test_vci_ota.py::test_ble_bluez_mtu_acquisition_prevents_20b_fallback` provides a targeted regression test confirming single-shot `_acquire_mtu()` invocation and 244-byte write slicing (`12/12` unit tests passing).

---

## 6. Next Action

- **Approved**: Implementation (including `BUG-001` fix) is clean, verified, and ready for re-verification by **SW Tester (`sw-tester`)**.
