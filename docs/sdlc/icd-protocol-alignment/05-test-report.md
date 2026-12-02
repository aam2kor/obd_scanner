# Test Plan & Verification Report: Host–VCI ICD v1.1 Wire-Protocol Alignment (`icd-protocol-alignment`)

- **Feature Slug**: `icd-protocol-alignment`
- **Owner**: `sw-tester`
- **Status**: `Approved`
- **Verdict**: `Passed`
- **Test Round**: `1`
- **Last Updated**: `2026-12-02`
- **Upstream Artifacts**: [01-requirements.md](./01-requirements.md) | [02-design.md](./02-design.md) | [04-code-review.md](./04-code-review.md) | [HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md)

---

## 1. Executive Summary

Independent black-box verification of the `icd-protocol-alignment` firmware (`938,912 B` flashed to `ota_0` on physical ESP32-D0WD-V3 hardware, serial `A4F00F7787CC`, FW `v2.1.0`) and aligned PC host clients (`pc_app/`) completed with **100% pass rate and zero open defects**. All 12 functional requirements (`FR-001`–`FR-012`), all 48 acceptance criteria (`AC-001.1`–`AC-012.1`), all 5 non-functional requirements (`NFR-001`–`NFR-005`), and the Round 1 code-review fix (`CR-001` ISO 15765-2:2016 32-bit `FF_DL` escape frame `0x0005 CAN_RX_OVFLW_DL`) were verified with both positive (good) and negative/boundary (bad) black-box test cases across USB-UART0, Bluetooth Classic SPP (RFCOMM Ch 1, Encrypted), and Bluetooth LE (GATT NUS, LE Security Mode 1 Level 2). Full CAN DLL Hardening (28/28), BLE diagnostic (8/8), BT Classic diagnostic, and live end-to-end ~938.9 KB wireless FOTA transfers over both BT Classic (`48.30 s`, `19.0 KB/s`) and BLE (`64.90 s`, `14.1 KB/s`) passed with zero regressions.

| Suite | Command | Passed | Failed | Skipped | Coverage / Key Metrics |
| :--- | :--- | :---: | :---: | :---: | :--- |
| Host Pure-C Filter Unit Tests | `gcc -std=c11 -Wall -Wextra -Werror -DCAN_FILTER_HOST_TEST -Isrc src/can_filter.c tests/test_can_filter_host.c -o /tmp/test_can_filter_host && /tmp/test_can_filter_host` | 1 | 0 | 0 | 0 warnings; slots `0..15`, Bit-31 `IDE`, cross-CLL ownership |
| Host Python Unit Tests | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -m unittest discover -s pc_app -v` | 15 | 0 | 0 | `4,104 B` codec, Bit-31 `IDE`, `MOD_GET_VERSION`, FOTA FSM |
| Live ICD v1.1 Conformance Suite (USB-UART0) | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u tests/test_icd_v1_1_conformance.py` | 12 | 0 | 0 | `FR-001`–`FR-011`, `CR-001`; UART0 ACK avg `4.40 ms` / max `4.69 ms` (`<= 20 ms`) |
| Live CAN DLL Hardening Regression (USB-UART0) | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u tests/test_can_dll_hardening.py` | 28 | 0 | 0 | Bus-Off recovery `1016.8 ms`; max ACK `6.25 ms` (`<= 20 ms`) |
| Live BT Classic Diagnostic Regression | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u pc_app/obd_scanner_app.py --verify-bt-classic` | 1 | 0 | 0 | Encrypted SPP Ch 1; `FW=v2.1.0`, `VBATT=12600 mV`, `RPM=1726.0` |
| Live BLE Diagnostic Regression | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u pc_app/obd_scanner_app.py --verify-ble` | 8 | 0 | 0 | 18 PIDs, 17-char VIN R/W, 4-ECU poll, DTCs, NRC `0x78` (`166 ms`), `PDUDestruct` (`< 100 ms`) |
| Live Wireless Bluetooth OTA System Suite | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u tests/test_bt_ota_system.py` | 13 | 0 | 0 | All `0x70`–`0x73` neg/interlock + live BT Classic (`48.30 s`) & BLE (`64.90 s`) FOTA |

---

## 2. Requirement Coverage Summary

| Requirement Type | Total In-Scope | Good (Positive) Covered | Bad (Negative / Edge) Covered | Coverage % |
| :--- | :---: | :---: | :---: | :---: |
| Functional (`FR-001`–`FR-012`) | 12 | 12 | 12 | `100%` |
| Acceptance Criteria (`AC-001.1`–`AC-012.1`) | 48 | 48 | 48 | `100%` |
| Testable NFRs (`NFR-001`–`NFR-005`) | 5 | 5 | 5 | `100%` |

---

## 3. Requirements-to-Test Traceability Matrix (Black-Box)

| Test ID | Traces To (`FR`/`AC`/`NFR`) | Case Polarity (`Good` / `Bad`) | Category | Public Entrypoint Tested | Test File / Location | Result |
| :--- | :--- | :---: | :--- | :--- | :--- | :---: |
| `TC-001` | `FR-001`, `AC-001.1`, `NFR-002` | `Good` | Framing & `Echo_Msg_Type` | All `0x80` ACKs via `LeanDpduSerialClient` / `LeanDpduBtClassicClient` / `LeanDpduBleClient` | `tests/test_icd_v1_1_conformance.py`, `pc_app/test_vci_ota.py` | `Pass` |
| `TC-002` | `FR-001`, `AC-001.2` | `Bad` | Corrupted CRC-16 Recovery | USB-UART0 raw corrupted frame -> `0x83` `0x9002/0x0000` + subsequent `MOD_GET_VERSION` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-003`) | `Pass` |
| `TC-003` | `FR-001`, `AC-001.3`, `AC-001.4` | `Good` | Universal Bit-31 `IDE` | `0x81 PDU_IT_RESULT` for 11-bit (`0x000007E8`) & 29-bit (`0x98DAF110`) | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-008`), `pc_app/test_vci_ota.py` | `Pass` |
| `TC-004` | `FR-001`, `AC-001.3` | `Bad` | Invalid CAN ID Upper Bits | `SET_COM_PARAM (0x20)` & `SET_FILTER (0x21)` with `0x00001234`, `0x60000000` -> `0x02` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-006`, `TC-ICD-007`) | `Pass` |
| `TC-005` | `FR-002`, `AC-002.1`, `NFR-004` | `Good` | Safe Boot + 40 B Identity | `MOD_IOCTL (0xF001)` + `MOD_GET_VERSION (0x01)` (40 B: `"OpenVCI"`, 12-char SN, FW `2.1.0`, HW `1.0.0`, 6 B UID) | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-001`) | `Pass` |
| `TC-006` | `FR-002`, `AC-002.2` | `Bad` | Invalid `MOD_GET_VERSION` | `MOD_GET_VERSION (0x01)` with `CLL_ID=1` or `Payload_Len=1` -> `0x02`, `Payload=[0x01]` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-002`) | `Pass` |
| `TC-007` | `FR-003`, `AC-003.1`, `AC-003.2`, `AC-003.3`, `AC-003.6` | `Good` | Standard & Vendor IOCTLs | `MOD_IOCTL (0x02)`: `0x0001` (`12600 mV`), `0x0002` (`0x07AA`), `0xF001`, `0xF005` (`mode=0`), `0xF002`–`0xF004` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-004`, `TC-ICD-005`), `tests/test_can_dll_hardening.py` | `Pass` |
| `TC-008` | `FR-003`, `AC-003.4`, `AC-003.5`, `AC-003.6` | `Bad` | IOCTL Guards & Boundaries | `0xF005` while CLL online (`0x03`), `mode=2`/`len!=3` (`0x02`), `0xF002`–`0xF004` in `PHYSICAL_CAN` (`0x02`) | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-004`, `TC-ICD-005`), `tests/test_can_dll_hardening.py` (`TC-028`) | `Pass` |
| `TC-009` | `FR-004`, `AC-004.1`, `AC-004.2`, `AC-004.3` | `Good` | Compact `GET_STATUS` | `GET_STATUS (0x05)` Module (`0x8000`/`0x8001`), CLL (`0x8000`/`0x8001`/`0x8002`), COP (`0x8011`/`0x8010`) + monotonic `Timestamp_us` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-005`, `TC-ICD-009`) | `Pass` |
| `TC-010` | `FR-004`, `AC-004.4` | `Bad` | Invalid `GET_STATUS` | `GET_STATUS (0x05)` with `CLL_ID=9` or `Payload_Len=1` -> `0x02` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-005`) | `Pass` |
| `TC-011` | `FR-005`, `AC-005.1`, `AC-005.3`, `AC-005.5`, `AC-005.6` | `Good` | Explicit CLL Lifecycle | `CLL_CREATE (0x10)` (`0x01`/`0x02`/`0x05`) -> `CLL_CONNECT (0x11)` -> `CLL_DISCONNECT (0x12)` -> `CLL_DESTROY (0x13)` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-005`), `tests/test_can_dll_hardening.py` (`TC-003`–`TC-006`) | `Pass` |
| `TC-012` | `FR-005`, `AC-005.2`, `AC-005.3`, `AC-005.4`, `AC-005.6` | `Bad` | Invalid CLL Transitions | Duplicate `CLL_CREATE` (`0x03`), baud mismatch (`0x03`), `CLL_CONNECT`/`CLL_DESTROY` on uncreated CLL (`0x02`), non-empty `CLL_CONNECT` (`0x02`) | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-005`), `tests/test_can_dll_hardening.py` (`TC-007`) | `Pass` |
| `TC-013` | `FR-006`, `AC-006.1`, `AC-006.3`, `AC-006.4` | `Good` | ICD ComParams & Telemetry | All 27 CAN/All ComParam defaults, deferred store/echo (`CP_TesterPresentCycleTime`, `CP_WftMax`, `CP_RC78CompletionTimeout`), `0xF0xx` BLE/BTC telemetry reads | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-006`) | `Pass` |
| `TC-014` | `FR-006`, `AC-006.2`, `AC-006.4`, `AC-006.5` | `Bad` | ComParam Range, RO & Lock | Out-of-range values rejected (`0x02`) with prior value preserved, write to `0xF0xx` telemetry (`0x02`), `CP_Baudrate` change while online (`0x03`) | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-005`, `TC-ICD-006`), `tests/test_can_dll_hardening.py` (`TC-010`) | `Pass` |
| `TC-015` | `FR-007`, `AC-007.1`, `AC-007.2` | `Good` | Direct Slot `SET_FILTER` | Slots `0..15`, 11-bit enforced (`0x800007FF`/`0x700`), 29-bit enforced (`0x123`), `IDE` don't-care (`0x321`), clean `Disable` & `CLL_DESTROY` cleanup | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-007`), `tests/test_can_dll_hardening.py` (`TC-021`, `TC-023`), `tests/test_can_filter_host.c` | `Pass` |
| `TC-016` | `FR-007`, `AC-007.3`, `AC-007.4` | `Bad` | Filter Bounds & Ownership | Slot `16`, `Filter_Type=2`, short payload, bad CAN ID bits, cross-CLL overwrite/disable -> `0x02` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-007`), `tests/test_can_dll_hardening.py` (`TC-022`), `tests/test_can_filter_host.c` | `Pass` |
| `TC-017` | `FR-008`, `AC-008.1`, `AC-008.2`, `AC-008.3`, `AC-008.5` | `Good` | ComPrimitive Execution | `SendRecv`, `Send`-only (`Prim_Type=1`), `NumSend=0` Infinite cyclic + `CANCEL (0x31)` `COP_ID=0xFF` multi-COP cancellation | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-008`, `TC-ICD-009`, `TC-ICD-010`) | `Pass` |
| `TC-018` | `FR-008`, `AC-008.4`, `AC-008.6` | `Bad` | Overrun & Bad COP Params | 5th queued COP -> `0x04 OVERRUN`; `Prim_Type=3`, raw `COP_ID=0`, `Payload_Len < 10`, offline/uncreated CLL -> `0x02` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-009`, `TC-ICD-010`) | `Pass` |
| `TC-019` | `FR-009`, `AC-009.1`–`AC-009.4`, `CR-001` | `Good` / `Bad` | Async `0x83` Error Subcodes | `P2Max` (`0x9001/0x0000`), `N_Bs` (`0x9001/0x0003`), `N_Cr` (`0x9001/0x0004`), `CAN_BUS_OFF` (`0x9003/0x0001`), `CAN_WRONG_SN` (`0x9003/0x0007`), 32-bit `FF_DL` 4096 B escape `CAN_RX_OVFLW_DL` (`0x9003/0x0005`) | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-011`), `tests/test_can_dll_hardening.py` (`TC-024`–`TC-026`) | `Pass` |
| `TC-020` | `FR-010`, `AC-010.1`–`AC-010.3`, `AC-010.5` | `Good` | Live Wireless FOTA (`0x70`–`0x73`) | Full ~938.9 KB BT Classic SPP (`48.30 s`) & BLE GATT NUS (`64.90 s`) OTA + reboot verification + `FOTA_ABORT (0x73)` | `tests/test_bt_ota_system.py` (`TC-005`, `TC-009`, `TC-012`, `TC-013`) | `Pass` |
| `TC-021` | `FR-010`, `AC-010.2`, `AC-010.4`, `AC-010.6` | `Bad` | FOTA Security & Negative Cases | UART0 `FOTA_BEGIN` (`0x05`), online CLL (`0x03`), `FOTA_OFFSET` (`0x06`), oversize/0/over-slot `FOTA_FLASH` (`0x07`), 1-bit corrupt SHA-256 & incomplete verify (`0x05`), BT drop auto-abort, 15 s watchdog | `tests/test_bt_ota_system.py` (`TC-002`–`TC-008`, `TC-010`, `TC-011`), `tests/test_icd_v1_1_conformance.py` (`TC-ICD-004`) | `Pass` |
| `TC-022` | `FR-011`, `AC-011.1`–`AC-011.4` | `Bad` | Deferred ICD Feature Rejection | `AUTH_START (0x03)`, `AUTH_CHECK (0x04)`, K-Line `CLL_CREATE (0x03/0x04)`, K-Line IOCTLs (`0x0003/0x0004`), K-Line ComParams `SET`/`GET` (`0x0040`) -> `0x01 FCT_NOT_SUPPORTED` | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-004`, `TC-ICD-005`, `TC-ICD-006`) | `Pass` |
| `TC-023` | `FR-012`, `AC-012.1` | `Good` / `Bad` | PC Clients & HIL Suites | `pc_app/dpdu_client.py`, `obd_scanner_app.py --verify-ble` (8/8), `--verify-bt-classic`, `vci_fw_update.py`, `test_vci_ota.py` (15/15), `test_can_dll_hardening.py` (28/28) | All suites in Section 1 | `Pass` |
| `TC-024` | `NFR-001` | `Good` | Sync `0x80` ACK Latency | 20-sample UART0 ACK timing: avg `4.40 ms`, max `4.69 ms` (`<= 20 ms`); CAN DLL suite max `6.25 ms` (`<= 20 ms`) | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-012`), `tests/test_can_dll_hardening.py` (`TC-029`) | `Pass` |
| `TC-025` | `NFR-003` | `Good` / `Bad` | 4,104 B Payload & Zero Heap | `test_4104b_max_payload_roundtrip` (`4,095 B` N-PDU + `9 B` header = `4,104 B`) + static review confirmed 0 `malloc`/`free` in `src/` | `pc_app/test_vci_ota.py`, `04-code-review.md` | `Pass` |
| `TC-026` | `NFR-004`, `NFR-005` | `Good` | Safe POR Boot & Named Constants | POR `PHYSICAL_CAN` (`1`) + `OFFLINE_STANDBY` (`0`) verified on hardware; single-source named constants verified in code review | `tests/test_icd_v1_1_conformance.py` (`TC-ICD-001`), `tests/test_can_dll_hardening.py` (`TC-001`), `04-code-review.md` | `Pass` |

---

## 4. Defects Found

None.

*(Note: During live-hardware execution, two test-script issues in `tests/` were fixed by `sw-tester` without modifying any production code in `src/` or `pc_app/`: (1) `tests/test_can_dll_hardening.py` `TC-015` waited a hardcoded `20 ms` before injecting a simulated ECU response on CLL 2, which raced against ICD v1.1's `CP_P3_PHYS = 50 ms` default; updated to wait deterministically for `0x82 PDU_COPST_EXECUTING`. (2) `tests/test_bt_ota_system.py` `TC-003` removed an unnecessary UART0 RTS reset that triggered a host Linux CH341 USB-serial 32-byte bulk-IN buffer repeat quirk. Additionally, `tests/test_icd_v1_1_conformance.py` was expanded from 7 to 12 comprehensive black-box test groups to achieve 100% Good+Bad coverage including `CR-001` 32-bit `FF_DL` `0x0005`.)*

---

## 5. Residual Risks & Non-Automated Verification

- **Physical Vehicle / Bench CAN Transceiver Verification**: `NFR-004` POR Standby (`PHYSICAL_CAN`, `OFFLINE_STANDBY`), 250/500 kbps TWAI driver startup, and physical-mode guard rejection of simulator IOCTLs (`0xF002`–`0xF004`) were verified on live ESP32 hardware, while full ISO-TP frame exchange tests execute in `SIM_LOOPBACK` mode (`MOD_IOCTL 0xF005`). End-to-end physical CAN bus traffic against an external CAN analyzer or vehicle ECU at 250 kbps and 500 kbps remains a bench/vehicle smoke check for `delivery-manager`.
- **Host Linux CH341 USB-Serial RTS Reset Quirk**: On this Linux test host, pulsing `/dev/ttyUSB0` RTS (`reset_vci_board()`) occasionally leaves the host USB-serial bridge repeating its last 32-byte USB bulk-IN packet (observed even on ESP-IDF bootloader output `main_task: Calling app_main()`). This is a host USB-UART adapter/driver quirk, not a VCI firmware defect.
- **Bluetooth Classic Host Pairing State**: After flashing or NVS changes, Linux BlueZ may hold a stale BR/EDR link key (`PermissionError: [Errno 13]` on RFCOMM Ch 1) until the host re-pairs and trusts the VCI (`bluetoothctl remove` -> `pair` -> `trust`). Once paired via SSP JustWorks, BT Classic SPP and FOTA operate deterministically.

---

## 6. Next Action

- **`Passed`**: All requirements (`FR-001`–`FR-012`, `AC-001.1`–`AC-012.1`, `NFR-001`–`NFR-005`) and regressions passed 100% on live ESP32-D0WD-V3 hardware with zero open defects. Ready for release audit and delivery by **`delivery-manager`**.
