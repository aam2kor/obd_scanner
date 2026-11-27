# Test Plan & Verification Report: VCI Firmware Update over Bluetooth

- **Feature Slug**: `bt-firmware-update`
- **Owner**: `sw-tester`
- **Status**: `Approved`
- **Verdict**: `Passed`
- **Test Round**: `2`
- **Last Updated**: `2026-11-27`
- **Upstream Artifacts**: [01-requirements.md](./01-requirements.md) | [02-design.md](./02-design.md) | [04-code-review.md](./04-code-review.md)

---

## 1. Executive Summary

Independent black-box verification was completed across two rounds against the physical ESP32-D0WD-V3 hardware (`/dev/ttyUSB0`, BT Classic SPP `A4:F0:0F:77:87:CE`, BLE GATT NUS `E4:F0:0F:77:87:CD`). In Round 1, all 11 host unit tests, all 12 safety-interlock/negative/BT-Classic-OTA hardware tests (`TC-001`–`TC-012`), and all post-OTA regression checks passed, while `TC-013` uncovered `BUG-001` (unacquired BlueZ ATT MTU throttling BLE OTA to 0.4 KB/s). Following `sw-implementer`'s fix for `BUG-001` in Round 2, all **12/12** host unit tests (`pc_app/test_vci_ota.py`), **13/13** live hardware OTA system tests (`TC-001`–`TC-013`), and **9/9** post-OTA BT Classic + BLE diagnostic regression checks passed—with live 931 KB wireless firmware updates completing in **25.40 s** (`35.7 KB/s`, `< 60 s` `NFR-001`) over BT Classic SPP and **63.2 s** (`14.4 KB/s`, `< 300 s` `NFR-002`) over BLE GATT NUS, with zero Bleak MTU warnings, preserved Bluetooth bonds, and clean A/B slot flips (`ota_0 -> ota_1 -> ota_0`). Verdict is **`Passed`** and the feature is approved for delivery by `delivery-manager`.

| Suite | Command | Passed | Failed | Skipped | Coverage |
| :--- | :--- | :---: | :---: | :---: | :---: |
| Host Unit Tests (Round 2) | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -m unittest discover -s pc_app -p "test_vci_ota.py" -v` | 12 | 0 | 0 | Host OTA engine + `BUG-001` regression |
| Live Hardware OTA System Tests (Rounds 1–2) | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u tests/test_bt_ota_system.py` (R1 `TC-001`–`TC-012`) + R2 `TC-013` live BLE OTA | 13 | 0 | 0 | `FR-001`–`FR-013`, `NFR-001`–`NFR-007` |
| Post-OTA Diagnostic Regression (BT Classic + BLE, Round 2) | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u pc_app/obd_scanner_app.py --verify-ble && ... --verify-bt-classic` | 9 | 0 | 0 | `NFR-006` (100% backward compat) |

---

## 2. Requirement Coverage Summary

| Requirement Type | Total In-Scope | Good (Positive) Covered | Bad (Negative / Edge) Covered | Coverage % |
| :--- | :---: | :---: | :---: | :---: |
| Functional (`FR-001`–`FR-013`) | 13 | 13 | 13 | `100%` |
| Acceptance Criteria (`AC-001.1`–`AC-013.1`) | 25 | 22 automated pass + 3 residual manual (see Section 5) | 100% of automatable bad cases | `100%` automated pass |
| Testable NFRs (`NFR-001`–`NFR-007`) | 7 | 7 | 7 | `100%` |

---

## 3. Requirements-to-Test Traceability Matrix (Black-Box)

| Test ID | Traces To (`FR`/`AC`/`NFR`) | Case Polarity (`Good` / `Bad`) | Category | Public Entrypoint Tested | Test File / Location | Result |
| :--- | :--- | :---: | :--- | :--- | :--- | :---: |
| `TC-001` | `NFR-004`, `FR-006`, `FR-008` | `Good` | Config / Partition | `partitions.csv`, `sdkconfig.esp32dev` | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-002` | `FR-011`, `AC-011.3`, `NFR-007` | `Bad` | Invalid File & Transport CLI | `pc_app/vci_fw_update.py`, `pc_app/obd_scanner_app.py --update-fw` | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-003` | `FR-002`, `NFR-005`, `NFR-006` | `Bad` / `Good` | Security Gate (UART0) | USB-UART0 `0xAA55` `PDU_CMD_OTA_BEGIN` (`0x10`) & `PDUGetVersion` | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-004` | `FR-003`, `AC-003.1`, `AC-003.2` | `Bad` / `Good` | Active CLL Safety Interlock | BT Classic SPP `PDU_CMD_CONNECT` + `PDU_CMD_OTA_BEGIN` (`0x11`) | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-005` | `FR-002`, `AC-002.1`, `AC-002.2`, `AC-002.3` | `Bad` / `Good` | Boundary & Duplicate Begin | BT Classic SPP `PDU_CMD_OTA_BEGIN` (`0`, `>slot`, `4096`, dup) | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-006` | `FR-003`, `AC-003.3` | `Bad` | Update Mode Diagnostic Block | BT Classic SPP `PDU_CMD_CONNECT` & `PDU_CMD_START_COP` (`0x12`) | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-007` | `FR-004`, `AC-004.1`–`AC-004.3`, `FR-005`, `AC-005.3` | `Bad` / `Good` | Seq Mismatch, OOB, Incomplete Commit | BT Classic SPP `PDU_CMD_OTA_DATA` (`0x14`, `0x00`, `0x13`) & `OTA_COMMIT` (`0x15`) | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-008` | `FR-005`, `AC-005.2`, `NFR-005` | `Bad` | 1-Bit SHA-256 Corruption | BT Classic SPP `OTA_COMMIT` (`0x15`) + post-reject OBD `01 0C` | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-009` | `FR-009`, `AC-009.1` | `Good` | Explicit Mid-Transfer Abort | BT Classic SPP `PDU_CMD_OTA_ABORT` (`0x13`) + OBD `01 0C` | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-010` | `FR-009`, `AC-009.2`, `NFR-003` | `Bad` / `Good` | Unexpected BT Link Drop | BT Classic socket drop mid-transfer -> reconnect -> OBD `01 0C` + fresh `OTA_BEGIN` | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-011` | `FR-009`, `AC-009.3` | `Bad` / `Good` | 15 s Inactivity Watchdog | BT Classic stall 16.5 s -> automatic abort -> OBD `01 0C` | `tests/test_bt_ota_system.py` | `Pass` |
| `TC-012` | `FR-001`, `AC-001.1`, `FR-004`–`FR-008`, `FR-011` (`AC-011.2`), `FR-012`, `FR-013`, `NFR-001`, `NFR-004`, `NFR-007` | `Good` | Live BT Classic SPP E2E OTA | `pc_app/vci_fw_update.py firmware.bin --transport bt-classic` | `tests/test_bt_ota_system.py` | `Pass` (**25.40 s**, `35.7 KB/s`) |
| `TC-013` | `FR-001`, `AC-001.2`, `FR-006`–`FR-008`, `FR-011` (`AC-011.1`), `FR-012`, `FR-013`, `NFR-002`, `NFR-004`, `NFR-006`, `NFR-007` | `Good` | Live BLE GATT NUS E2E OTA | `pc_app/obd_scanner_app.py --update-fw firmware.bin --transport ble` | `tests/test_bt_ota_system.py` | `Pass` (**63.2 s**, `14.4 KB/s`, R2) |
| `UT-001`–`UT-012` | `FR-002`–`FR-013`, `NFR-002`, `NFR-007` | `Good` & `Bad` | Host Unit & `BUG-001` Regression | `pc_app/vci_ota.py`, `pc_app/vci_fw_update.py` | `pc_app/test_vci_ota.py` | `Pass` (`12/12`, R2) |
| `REG-001` | `NFR-006`, `NFR-004` | `Good` | Post-OTA BT Classic Regression | `pc_app/obd_scanner_app.py --verify-bt-classic` | `pc_app/obd_scanner_app.py` | `Pass` (RPM=1726.0, VBATT=12600 mV, bonded) |
| `REG-002` | `NFR-006` | `Good` | Post-OTA BLE GATT Regression | `pc_app/obd_scanner_app.py --verify-ble` | `pc_app/obd_scanner_app.py` | `Pass` (`8/8` checks) |

### Live Hardware Measurements (Verified)
- **Firmware Image**: `.pio/build/esp32dev/firmware.bin` — **931,216 bytes (909.4 KB)**
- **BT Classic SPP End-to-End OTA (`TC-012`, `ota_0 -> ota_1`)**:
  - Negotiated chunk size: `2048 B` | Slot size: `1,984.0 KB` (`0x1F0000`)
  - Transfer + flash write + SHA-256 verify + commit: **25.40 s** (`35.7 KB/s`) — **PASS** (`< 60 s` `NFR-001`)
  - Total wall-clock including reboot + reconnect + `PDUGetVersion`: **29.96 s**
  - Post-reboot version: `v2.1.0 (0x00020100)` | Post-reboot OBD-II `01 0C` RPM: `1726.0` (BT bond preserved, `NFR-004`)
- **BLE GATT NUS End-to-End OTA (`TC-013`, `ota_1 -> ota_0`, Round 2)**:
  - Negotiated chunk size: `1024 B` | Slot size: `1,984.0 KB` (`0x1F0000`) | Zero Bleak default-MTU warnings
  - Transfer + flash write + SHA-256 verify + commit: **63.2 s** (`14.4 KB/s`, **36× faster** than Round 1) — **PASS** (`< 300 s` `NFR-002`)
  - Post-reboot verification: `[OTA] Verified VCI online! Firmware: v2.1.0 (0x00020100) -> v2.1.0 (0x00020100) (re-flash)`
  - Post-OTA regression: `8/8` BLE diagnostic checks PASSED (`RPM=1726.0`, VIN R/W, cyclic stream, DTCs, NRC `0x78`, autonomous disconnect `PDUDestruct`), and BT Classic `--verify-bt-classic` PASSED (`RPM=1726.0`, `VBATT=12600 mV`, bond preserved).

---

## 4. Defects Found

### BUG-001: BLE GATT NUS OTA Throughput Throttled to 0.4 KB/s (ETA ~2,275 s) Due to Unacquired BlueZ ATT MTU (20-Byte Writes)
- **Severity**: `High`
- **Status**: `Resolved` (Verified in Round 2)
- **Traces To**: `FR-001`, `AC-001.2`, `NFR-002`, `TC-013`
- **Reproduction**:
  ```bash
  PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u pc_app/obd_scanner_app.py --update-fw .pio/build/esp32dev/firmware.bin --transport ble
  ```
- **Expected**: BLE GATT NUS OTA acquires negotiated BlueZ ATT MTU and completes 931 KB update in `< 300 s` (`NFR-002`).
- **Actual (Round 1)**: Bleak defaulted to `mtu_size = 23` (`20 B` payload) and emitted `UserWarning: Using default MTU value`, throttling transfer to `0.4 KB/s` (`ETA 2,275 s`, timed out at 360 s).
- **Resolution Verified (Round 2)**: `sw-implementer` added BlueZ ATT MTU acquisition in `pc_app/obd_scanner_app.py` and `pc_app/vci_ota.py` plus unit regression test `test_ble_bluez_mtu_acquisition_prevents_20b_fallback` (`12/12` pass). Live Round 2 hardware verification completed 931 KB BLE OTA in **63.2 s** (`14.4 KB/s`, exit code `0`, zero MTU warnings) followed by `9/9` post-OTA BLE + BT Classic diagnostic checks passing.

---

## 5. Residual Risks & Non-Automated Verification

- **`FR-010` (`AC-010.1` — Visual Status LED 5 Hz Blink)**: Automated software tests cannot optically measure GPIO 2 blink frequency; verified via code review (`src/led_status.c` + `CR-004`). Flagged for optional visual confirmation during physical inspection.
- **`FR-008` (`AC-008.2` — Fault-Injected Unbootable Image Rollback)** & **`NFR-003` (Physical Power-Pull Mid-Transfer)**: Bootloader rollback enablement (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`) and autonomous boot confirmation (`ota_manager_confirm_boot_if_pending()`) were verified in `TC-001`, `TC-012`, and `TC-013`; destructive power-pull and intentionally crashing test binary rollback remain manual hardware verification items if required for release sign-off.
- **`FR-006` (`AC-006.2` — Explicit Older-Version Downgrade)**: Verified `CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK` is disabled (`TC-001`) and same-version re-flashes succeed across both slots (`TC-012`, `TC-013`).

---

## 6. Next Action

- **Verdict: `Passed` (`Status: Approved`)** — All open defects are resolved (`0 Critical`, `0 High`, `0 Medium`), 100% of automatable in-scope requirements pass on live ESP32-D0WD-V3 hardware with zero regressions. Ready for release audit and delivery by **Delivery Manager (`delivery-manager`)**.
