# Delivery & Release Package: VCI Firmware Update over Bluetooth

- **Feature Slug**: `bt-firmware-update`
- **Owner**: `delivery-manager`
- **Status**: `Approved`
- **Verdict**: `Go`
- **Last Updated**: `2026-11-27`
- **Target Branch / Commit**: `main` / `<pending>`

---

## 1. Phase Gate Audit

| Phase | Artifact | Owner | Status | Blocking Issues |
| :--- | :--- | :--- | :---: | :---: |
| Requirements | [01-requirements.md](./01-requirements.md) | `requirements-engineer` | `Approved` | 0 |
| Design | [02-design.md](./02-design.md) | `sw-designer` | `Approved` | 0 |
| Implementation | [03-implementation.md](./03-implementation.md) | `sw-implementer` | `In Review` | 0 (`8/8` tasks Done; `CR-001`–`006` & `BUG-001` resolved) |
| Code Review | [04-code-review.md](./04-code-review.md) | `sw-code-reviewer` | `Approved` | 0 (Round 3; `0` Blocker, `0` Major) |
| Verification | [05-test-report.md](./05-test-report.md) | `sw-tester` | `Approved` | 0 (Round 2 `Passed`; `BUG-001` resolved & verified) |

**Workspace Hygiene Audit**:
- Checked `git status -uall --short`, `git branch -vv`, `git diff --stat`, and scanned all new/modified files for accidental secrets or stray debug artifacts.
- All 13 modified tracked files and 12 new files (including this delivery package) belong strictly to `bt-firmware-update`. Zero stray files, zero unrelated edits, zero secrets detected.

---

## 2. End-to-End Traceability Summary

| Req ID | Priority | Design Component | Test Case(s) | Verified |
| :--- | :--- | :--- | :--- | :---: |
| `FR-001` | `Must` | `bt_spp.c`, `ble_nus.c`, `pc_app/vci_ota.py` (`connect_vci_auto` SPP -> BLE) | `TC-012`, `TC-013`, `UT-001`–`UT-012` | `Yes` |
| `FR-002` | `Must` | `PDU_CMD_OTA_BEGIN` (`0x10`) in `src/ota_manager.c` | `TC-003`, `TC-005`, `UT-*` | `Yes` |
| `FR-003` | `Must` | Active-CLL & Update-Mode interlocks in `src/ota_manager.c` & `src/dpdu_protocol.c` | `TC-004`, `TC-006` | `Yes` |
| `FR-004` | `Must` | `PDU_CMD_OTA_DATA` (`0x11`), sequential offset check, `esp_ota_write()`, PSA SHA-256 | `TC-007`, `TC-012`, `TC-013`, `UT-*` | `Yes` |
| `FR-005` | `Must` | `PDU_CMD_OTA_COMMIT` (`0x12`), constant-time SHA-256 compare, `esp_ota_end()` | `TC-007`, `TC-008`, `TC-012`, `TC-013` | `Yes` |
| `FR-006` | `Must` | Anti-rollback disabled (`CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK` unset) | `TC-001`, `TC-012`, `TC-013` | `Yes` (same-version verified; older-version downgrade config-verified) |
| `FR-007` | `Must` | `esp_ota_set_boot_partition()`, `0x80` ACK, 500 ms deferred `esp_restart()` | `TC-012`, `TC-013` | `Yes` |
| `FR-008` | `Must` | `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` + `ota_manager_confirm_boot_if_pending()` | `TC-001`, `TC-012`, `TC-013` | `Yes` / `Manual` (`AC-008.2` fault-injected crash rollback) |
| `FR-009` | `Must` | `PDU_CMD_OTA_ABORT` (`0x13`), disconnect hook, 15 s inactivity `esp_timer` | `TC-009`, `TC-010`, `TC-011`, `UT-*` | `Yes` |
| `FR-010` | `Must` | `VCI_LED_OTA_UPDATE` (5 Hz blink) in `src/led_status.{h,c}` + `CR-004` guard | Code review + `CR-004` | `Manual` (visual GPIO 2 check) |
| `FR-011` | `Must` | `pc_app/vci_ota.py`, `pc_app/vci_fw_update.py`, `pc_app/obd_scanner_app.py` (`--update-fw` & menu `[9]`) | `TC-002`, `TC-012`, `TC-013`, `UT-*` | `Yes` |
| `FR-012` | `Must` | Live progress (`%`, KB, `KB/s`, `ETA` <= 0.5 s) + post-reboot `PDUGetVersion` | `TC-012`, `TC-013`, `UT-*` | `Yes` |
| `FR-013` | `Should` | Pre-update `PDUGetVersion` query in `pc_app/vci_ota.py` | `TC-012`, `TC-013`, `UT-*` | `Yes` |
| `NFR-001` | `Must` | `2048 B` chunks over BT Classic SPP + `OTA_WITH_SEQUENTIAL_WRITES` | `TC-012` (**25.40 s** / `35.7 KB/s` < 60 s) | `Yes` |
| `NFR-002` | `Must` | `1024 B` chunks over BLE NUS + BlueZ ATT MTU acquisition (`244 B` writes) | `TC-013` (**63.2 s** / `14.4 KB/s` < 300 s) | `Yes` |
| `NFR-003` | `Must` | Inactive-slot writes + atomic `otadata` flip + bootloader rollback | `TC-008`, `TC-010`, `TC-012`, `TC-013` | `Yes` / `Manual` (physical power-pull) |
| `NFR-004` | `Must` | `partitions.csv` (`ota_0`/`ota_1` 1.94 MB each; `nvs` `0x9000` & `phy_init` `0xf000` preserved) | `TC-001`, `TC-012`, `TC-013`, `REG-001` | `Yes` |
| `NFR-005` | `Must` | `from_wireless` + encrypted BT gate + full-image PSA SHA-256 verification | `TC-003`, `TC-008` | `Yes` |
| `NFR-006` | `Must` | Unchanged `0x01`–`0x08` opcodes, `0x80`–`0x83` events, `0xAA55` framing, UART0 | `TC-003`, `REG-001`, `REG-002` (`9/9` pass) | `Yes` |
| `NFR-007` | `Must` | <= 0.5 s progress refresh; exit codes `0` (success), `1`–`4` (errors) | `TC-002`, `TC-012`, `TC-013`, `UT-*` | `Yes` |

---

## 3. Release Notes / Changelog Entry

```markdown
### Added
- **Wireless VCI Firmware Update over Bluetooth (`bt-firmware-update`)**:
  - Added zero-brick dual-slot (A/B) OTA firmware update support over both **Bluetooth Classic SPP** (~25.4 s for 931 KB, 35.7 KB/s) and **Bluetooth LE GATT NUS** (~63.2 s for 931 KB, 14.4 KB/s), preserving NVS Bluetooth bonds across updates.
  - Extended the `0xAA55` App-Device IF protocol with vendor OTA opcodes (`0x10`–`0x13`) and status codes (`0x10`–`0x16`), enforcing an encrypted-wireless-only gate, active-CLL diagnostic safety interlock, hardware-accelerated PSA SHA-256 + ESP32 app header verification, 15 s inactivity watchdog, disconnect abort, 5 Hz `VCI_LED_OTA_UPDATE` status LED indication, and autonomous boot self-check with automatic bootloader rollback (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`).
  - Added shared async PC host OTA engine (`pc_app/vci_ota.py`), standalone CLI updater (`pc_app/vci_fw_update.py`), and integrated CLI flag (`--update-fw <path>`) + interactive menu option `[9]` in `pc_app/obd_scanner_app.py` with live progress (`%`, KB, `KB/s`, `ETA`) and post-reboot `PDUGetVersion` verification.
  - Added host unit tests (`pc_app/test_vci_ota.py`, 12/12 passing) and live hardware OTA system test suite (`tests/test_bt_ota_system.py`, 13/13 passing).

### Changed
- **4 MB Flash Partition Table (`partitions.csv`)**: Migrated from single 2 MB `factory` partition to dual 1.94 MB OTA slots (`ota_0` at `0x20000`, `ota_1` at `0x210000`) plus `otadata` (`0x10000`), preserving `nvs` (`0x9000`) and `phy_init` (`0xf000`) offsets.
- **BLE RX Ring Buffer (`src/vci_config.h`)**: Increased `VCI_BLE_RX_RING_SIZE` from `2048 B` to `4096 B` to accommodate `2048 B` OTA chunk frames without overrun.
- **BlueZ BLE ATT MTU Acquisition (`pc_app/obd_scanner_app.py`, `pc_app/vci_ota.py`)**: Explicitly acquires negotiated BlueZ ATT MTU on connect to sustain full 244-byte Write-Without-Response throughput.
```

---

## 4. Rollout & Rollback Plan

### Rollout Steps
1. **One-Time Wired Partition Migration (Required for Existing Single-`factory` Boards)**:
   - Existing ESP32-OBD-VCI units running the legacy single 2 MB `factory` partition layout MUST be flashed **once** over USB-UART0 (`/dev/ttyUSB0`) to install the new dual-slot `partitions.bin`, rollback-enabled `bootloader.bin`, `ota_data_initial.bin`, and OTA-capable `firmware.bin`:
     ```bash
     PYTHONPATH=.venv/lib/python3.11/site-packages .venv/bin/platformio run -t upload
     ```
   - Because `nvs` (`0x9000`, 24 KB) and `phy_init` (`0xf000`, 4 KB) remain at identical offsets, existing Bluetooth bonds stored in NVS are preserved during and after migration.
2. **Subsequent Wireless Firmware Updates (BT Classic SPP default, BLE NUS fallback)**:
   - Standalone CLI:
     ```bash
     PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 pc_app/vci_fw_update.py .pio/build/esp32dev/firmware.bin [--transport auto|bt-classic|ble]
     ```
   - Integrated scanner CLI or interactive menu `[9]`:
     ```bash
     PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 pc_app/obd_scanner_app.py --update-fw .pio/build/esp32dev/firmware.bin
     ```
3. **Post-Deploy Smoke Check**:
   - Confirm CLI exits with code `0` and prints post-reboot `PDUGetVersion` confirmation.
   - Optionally run `--verify-bt-classic` and `--verify-ble` to confirm full OBD-II diagnostic health.

### Rollback Plan
1. **Device-Level Automatic Rollback (Runtime)**:
   - If a newly flashed OTA image crashes, hangs, or fails Bluetooth initialization before `ota_manager_confirm_boot_if_pending()` completes, the ESP32 bootloader automatically reverts to the previous confirmed slot on the next reset.
   - Because anti-rollback is disabled (`FR-006`), operators can also wirelessly downgrade to any previously known-good `.bin` image at any time using `pc_app/vci_fw_update.py`.
2. **Repository-Level Revert**:
   - Execute `git revert <commit-sha>` on `main` and push to `origin/main` to restore the pre-OTA codebase.
   - If reverting a physical board back to the legacy single-`factory` partition table, perform a wired USB-UART0 flash (`platformio run -t upload`) from the reverted commit (`nvs` offset `0x9000` remains intact).

---

## 5. Residual Risks & Follow-Ups

- **`FR-010` (`AC-010.1` — Visual GPIO 2 5 Hz Blink)**: Verified by code review (`src/led_status.c`, `CR-004` guard); optional visual confirmation on physical hardware can be done during operator inspection.
- **`FR-008` (`AC-008.2` — Fault-Injected Crash Rollback) & `NFR-003` (Physical Power-Pull Mid-Transfer)**: Native ESP-IDF rollback (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`) and autonomous boot confirmation (`ota_manager_confirm_boot_if_pending()`) are verified in `TC-001`, `TC-012`, and `TC-013`; destructive physical power-pull and intentionally crashing test-image rollback remain optional manual hardware exercises.
- **`FR-006` (`AC-006.2` — Explicit Older-Version Downgrade)**: Anti-rollback is verified disabled (`TC-001`) and same-version re-flashes pass across both slots (`TC-012`, `TC-013`).
- **Documented Design Deviation**: `src/ota_manager.c` uses ESP-IDF 6.1.0's hardware-accelerated PSA Crypto streaming SHA-256 API (`psa/crypto.h`) rather than legacy `mbedtls/sha256.h` (removed from public paths in ESP-IDF 6.1.0 / mbedTLS 4.0); approved by `sw-code-reviewer` with zero functional or security impact.

---

## 6. Git Delivery Plan

- **Branch**: `main` (per repository rule in `AGENTS.md`: commit and push to `origin main`)
- **Commit Message**:
  ```text
  feat(bt-firmware-update): add dual-slot A/B wireless OTA over BT Classic SPP & BLE NUS
  ```
- **Files to Stage** (explicit paths):
  - `partitions.csv`
  - `platformio.ini`
  - `sdkconfig.defaults`
  - `sdkconfig.esp32dev`
  - `src/CMakeLists.txt`
  - `src/vci_config.h`
  - `src/led_status.h`
  - `src/led_status.c`
  - `src/dpdu_protocol.h`
  - `src/dpdu_protocol.c`
  - `src/main.c`
  - `src/ota_manager.h`
  - `src/ota_manager.c`
  - `pc_app/dpdu_client.py`
  - `pc_app/vci_ota.py`
  - `pc_app/vci_fw_update.py`
  - `pc_app/obd_scanner_app.py`
  - `pc_app/test_vci_ota.py`
  - `tests/test_bt_ota_system.py`
  - `docs/sdlc/bt-firmware-update/01-requirements.md`
  - `docs/sdlc/bt-firmware-update/02-design.md`
  - `docs/sdlc/bt-firmware-update/03-implementation.md`
  - `docs/sdlc/bt-firmware-update/04-code-review.md`
  - `docs/sdlc/bt-firmware-update/05-test-report.md`
  - `docs/sdlc/bt-firmware-update/06-delivery.md`
- **Remote Actions Requested**: `git push origin main` (after explicit user confirmation)
