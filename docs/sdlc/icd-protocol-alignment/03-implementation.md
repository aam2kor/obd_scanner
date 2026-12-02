# Implementation Handoff: Host–VCI ICD v1.1 Wire-Protocol Alignment (`icd-protocol-alignment`)

- **Feature Slug**: `icd-protocol-alignment`
- **Owner**: `sw-implementer`
- **Status**: `In Review`
- **Version**: `0.2`
- **Last Updated**: `2026-12-02`
- **Upstream Design**: [02-design.md](./02-design.md)

---

## 1. Summary of Changes

Implemented the clean-break migration of the ESP32-OBD-VCI firmware (`src/`), PC host clients (`pc_app/`), and automated verification suites (`tests/`) to the locked **Host–VCI ICD v1.1** binary wire protocol (`docs/HOST_VCI_ICD_v1.1.md`). Every `0x80 CMD_ACK_NACK` response across D-PDU and FOTA handlers is centralized through `dpdu_emit_cmd_ack()` with mandatory `Echo_Msg_Type (1B)`, CAN IDs use universal Bit-31 `IDE` encoding/decoding with explicit `bool is_extd` propagation across `can_filter` and `isotp`, CLL lifecycle is governed by an explicit 3-state FSM (`UNCREATED`/`OFFLINE`/`ONLINE`) with safe boot `VCI_BUS_MODE_PHYSICAL_CAN` in `OFFLINE_STANDBY`, `SET_FILTER (0x21)` addresses slots `0..15` directly with per-CLL ownership, and FOTA (`0x70`–`0x73`) enforces the unified `1024 B` chunk cap with an isolated Feature 6 ECDSA verification seam. All 10 tasks (`TASK-001` through `TASK-010`) are complete with 0 compiler warnings/errors, 100% passing host C unit tests, and 15/15 passing Python unit tests.

---

## 2. Task Completion Matrix

| Task ID | Status | Files Created / Modified | Notes |
| :--- | :--- | :--- | :--- |
| `TASK-001` | Done | `src/vci_config.h`, `src/dpdu_protocol.h` | Bumped `VCI_MAX_PACKET_PAYLOAD=4104`, `DPDU_CMD_INLINE_MAX=73`, `VCI_OTA_MAX_CHUNK_SIZE=1024`; added `MOD_GET_VERSION` identity constants and all ICD v1.1 opcodes, status/error/subcode enums, ComParam IDs, `dpdu_cll_state_t`, expanded `dpdu_cll_t`, `dpdu_emit_cmd_ack`, and Bit-31 `IDE` codec prototypes. |
| `TASK-002` | Done | `src/can_filter.h`, `src/can_filter.c`, `src/can_hal.h`, `src/can_hal.c` | Refactored `can_filter` to direct slot `0..15` API (`can_filter_set_slot`) with `ide_enforced` (`Mask_ID` Bit 31), cross-CLL ownership, explicit `req_is_extd`/`resp_is_extd` auto-binding, and separate `can_filter_clear_cll_binding` vs `can_filter_clear_cll`; updated `can_hal` to safe-boot in `VCI_BUS_MODE_PHYSICAL_CAN` (`OFFLINE_STANDBY`) with `can_hal_set_bus_mode()` and spinlock wrappers. |
| `TASK-003` | Done | `src/isotp.h`, `src/isotp.c` | Propagated explicit `req_is_extd`, `resp_is_extd`, `rx_is_extd`, and `fc_tx_is_extd` across SF/FF/CF/FC paths (removed all `id > 0x7FFU` heuristics); split `ISOTP_RX_ERR_OVERFLOW_DL` vs `ISOTP_RX_ERR_OVERFLOW_CH` for ICD `0x83` subcodes `0x0005` / `0x0006`. |
| `TASK-004` | Done | `src/dpdu_protocol.c` | Implemented `dpdu_emit_cmd_ack()`, `dpdu_decode_wire_can_id()`, `dpdu_encode_wire_can_id()`, `MOD_GET_VERSION (0x01)` (40 B ACK), `MOD_IOCTL (0x02)` (`0x0001`/`0x0002`, K-Line `0x0003`/`0x0004` → `0x01`, vendor `0xF001`–`0xF005`), `GET_STATUS (0x05)` (7 B ACK), and deferred `AUTH_START (0x03)` / `AUTH_CHECK (0x04)` → `0x01`. |
| `TASK-005` | Done | `src/dpdu_protocol.c`, `src/main.c` | Implemented 4-command CLL FSM (`0x10`–`0x13`), full ICD ComParam `0x20`/`0x22` registry (active + deferred validate-and-store + K-Line `0x01` + `0xF0xx` telemetry), `SET_FILTER (0x21)`, `START_COM_PRIMITIVE (0x30)` (9 B header, `NumSend=0` Infinite, 4-slot overrun `0x04`), `CANCEL_COM_PRIMITIVE (0x31)` (`COP_ID=0xFF`), and ICD `0x81`/`0x82`/`0x83` emissions (including `PDU_SUB_NONE` in `main.c`). |
| `TASK-006` | Done | `src/ota_manager.h`, `src/ota_manager.c` | Migrated FOTA to ICD `0x70`–`0x73`, `dpdu_emit_cmd_ack()`, unified `1024 B` chunk cap, 6 B `FOTA_BEGIN`, 96 B `FOTA_VERIFY` with `ota_verify_signature_and_hash()` Feature 6 seam, and ICD status codes (`0x00`/`0x02`/`0x03`/`0x05`/`0x06`/`0x07`). |
| `TASK-007` | Done | `tests/test_can_filter_host.c` | Verified PlatformIO firmware build (0 errors, 0 warnings) and added + executed host-side pure-C `can_filter.c` unit tests (`gcc -std=c11 -Wall -Wextra -Werror -DCAN_FILTER_HOST_TEST`). |
| `TASK-008` | Done | `pc_app/dpdu_client.py` | Migrated core Python client to ICD v1.1 constants, `DPDU_MAX_PAYLOAD=4104`, mandatory `Echo_Msg_Type` assertion in `send_and_recv_ack()`, `ack_payload()`, `encode_can_id`/`decode_can_id`, `parse_mod_get_version_payload()`, explicit CLL lifecycle, `set_bus_mode()`, and `set_filter()`. |
| `TASK-009` | Done | `pc_app/bt_classic_client.py`, `pc_app/obd_scanner_app.py`, `pc_app/vci_ota.py`, `pc_app/test_vci_ota.py` | Aligned BLE/BT Classic async clients (`Echo_Msg_Type` assertion, `MOD_GET_VERSION`, explicit CLL lifecycle), FOTA engine (`0x70`–`0x73`, 6 B begin, `<= 1024 B` chunks, 96 B verify), and unit test suite (`15/15` pass). (`pc_app/vci_fw_update.py` required no changes as it delegates cleanly to `vci_ota.py`.) |
| `TASK-010` | Done | `tests/test_can_dll_hardening.py`, `tests/test_bt_ota_system.py`, `tests/test_bt_classic_system.py`, `tests/benchmark_bt_classic_vs_ble.py`, `tests/test_phase1_ble.py`, `tests/test_phase2_ble.py`, `tests/test_phase4_system.py`, `tests/test_icd_v1_1_conformance.py` | Migrated active HIL suites to ICD v1.1 (`0xF005` loopback mode setup, `CLL_CREATE`/`CLL_CONNECT`/`CLL_DESTROY`, `SET_FILTER 0x21`, `FOTA 0x70`–`0x73`) and added `tests/test_icd_v1_1_conformance.py` covering `FR-001`–`FR-011`. |

---

## 3. Design Deviations & Feedback

- `None` — All interfaces, wire layouts, state machines, and constants match `02-design.md` and `HOST_VCI_ICD_v1.1.md`.
- *Scope Note*: `pc_app/vci_perf_benchmark.py` (legacy standalone benchmark script not listed in `02-design.md` `COMP-006.2`) still passes `py_compile` cleanly, though its runtime calls were outside `TASK-009` scope and were left untouched.

---

## 4. Verification Results

| Check | Command | Result | Notes |
| :--- | :--- | :--- | :--- |
| Firmware Build | `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/platformio run` | **Pass** | 0 errors, 0 warnings in `src/`. RAM: 26.9% (88,276 / 327,680 B); Flash: 46.2% (938,417 / 2,031,616 B). |
| Host Pure-C Unit Tests | `gcc -std=c11 -Wall -Wextra -Werror -DCAN_FILTER_HOST_TEST -Isrc src/can_filter.c tests/test_can_filter_host.c -o /tmp/test_can_filter_host && /tmp/test_can_filter_host` | **Pass** | Covers direct slots `0..15`, bounds, Bit-31 `IDE` enforced & don't-care, invalid upper bits, cross-CLL ownership, `clear_cll_binding` vs `clear_cll`, and RTR rejection. |
| Python Bytecode Check | `python3 -m py_compile pc_app/*.py tests/*.py` | **Pass** | All Python files in `pc_app/` and `tests/` compile cleanly. |
| Python Unit Tests | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -m unittest discover -s pc_app -v` | **Pass (`15/15`)** | Covers ICD v1.1 Bit-31 codec, 4,104 B frame roundtrip, `MOD_GET_VERSION` 40 B parser, and full FOTA `0x70`–`0x73` state machine & CLI exit codes. |

---

## 5. Review & Feedback Resolution Log (If Iterated)

| Finding ID | Source (`code-review` / `test-report`) | Resolution |
| :--- | :--- | :--- |
| `CR-001` | `04-code-review.md` | Updated `isotp_rx_feed_frame()` (`ISOTP_PCI_FF`) in `src/isotp.c` to handle ISO 15765-2:2016 32-bit `FF_DL` escape frames (`ff_len == 0`): decodes Big-Endian `frame->data[2..5]`, ignores invalid `<= 4095` escape values, and for `ff_len > 4095` transmits `FC.OVFLW (0x32)` and returns `ISOTP_RX_ERR_OVERFLOW_DL` (`0x0005 CAN_RX_OVFLW_DL`). |
| `CR-002` | `04-code-review.md` | Guarded the second `portENTER_CRITICAL(&s_vci_spinlock)` block in `handle_start_com_primitive()` (`src/dpdu_protocol.c`) with `if (cll->state == DPDU_CLL_STATE_ONLINE)` before activating `admitted_slot->in_use = true; cll->cop_count++` (and releasing `large_tx_in_use` if the CLL was destroyed concurrently by Core 1). |
| `CR-003` | `04-code-review.md` | Updated stale `0x10..0x13` docstring in `pc_app/vci_ota.py` to ICD v1.1 `0x70..0x73` and updated menu label in `pc_app/obd_scanner_app.py` to `{len(COMPARAM_CATALOG)} ComParams`. |
| `CR-004` | `04-code-review.md` | Replaced raw `0x8000`, `0`, and `0x0001` literals in `tests/test_bt_classic_system.py` and `tests/test_phase1_ble.py` with named constants (`PDU_CLLST_OFFLINE`, `VCI_BUS_MODE_SIM_LOOPBACK`, `CP_BAUDRATE`, `PDU_STATUS_NOERROR`). |
| `CR-005` | `04-code-review.md` | Added `set_u32_range()` static helper in `src/dpdu_protocol.c` to eliminate repetitive range-check boilerplate in `handle_set_com_param()` (~100 lines removed). |

---

## 6. Handoff Notes for Code Reviewer & SW Tester

- **How to run / exercise**:
  - Firmware build: `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/platformio run`
  - Firmware flash (for `sw-tester` HIL): `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/platformio run -t upload`
  - Pure-C filter unit tests: `gcc -std=c11 -Wall -Wextra -Werror -DCAN_FILTER_HOST_TEST -Isrc src/can_filter.c tests/test_can_filter_host.c -o /tmp/test_can_filter_host && /tmp/test_can_filter_host`
  - Python unit tests: `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -m unittest discover -s pc_app -v`
  - Live-hardware ICD v1.1 conformance suite: `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 tests/test_icd_v1_1_conformance.py`
  - Live-hardware CAN DLL & BT FOTA suites: `tests/test_can_dll_hardening.py` and `tests/test_bt_ota_system.py`
- **Prerequisites / Config**:
  - Physical ESP32-OBD-VCI connected on `/dev/ttyUSB0` (and paired/in-range over BT Classic/BLE for wireless FOTA & BT suites).
  - Note safe boot (`NFR-004`): after POR the VCI boots in `VCI_BUS_MODE_PHYSICAL_CAN` (`OFFLINE_STANDBY`), so any loopback test must send `MOD_IOCTL 0xF005` (`mode=0`) before `CLL_CONNECT (0x11)`.
- **Areas worth extra scrutiny**:
  - `src/dpdu_protocol.c`: `dpdu_emit_cmd_ack()` 65 B stack buffer, `handle_set_com_param()` range boundaries vs `HOST_VCI_ICD_v1.1.md` Section 3, and `START_COM_PRIMITIVE (0x30)` `NumSend == 0` infinite cyclic scheduling & `COP_ID == 0xFF` cancellation.
  - `src/can_filter.c`: Bit-31 `Mask_ID` / `Pattern_ID` validation when `ide_enforced == false` vs `true`, and `CLL_DISCONNECT` preserving dynamic pass slots while `CLL_DESTROY` frees them.
  - `src/ota_manager.c`: `ota_verify_signature_and_hash()` Feature 6 seam and ICD error code mapping (`0x02`/`0x03`/`0x05`/`0x06`/`0x07`).
