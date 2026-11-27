# Implementation Handoff: VCI Firmware Update over Bluetooth

- **Feature Slug**: `bt-firmware-update`
- **Owner**: `sw-implementer`
- **Status**: `In Review` <!-- Draft | In Review | Approved -->
- **Version**: `0.3`
- **Last Updated**: `2026-11-27`
- **Upstream Design**: [02-design.md](./02-design.md)

---

## 1. Summary of Changes

Implemented the complete zero-brick, dual-slot (A/B) wireless Bluetooth firmware update capability for the ESP32-OBD-VCI across firmware (`src/`) and PC host tooling (`pc_app/`), strictly following `02-design.md` (`TASK-001` through `TASK-008`). On the ESP32, `partitions.csv` now defines two 1.94 MB OTA slots (`ota_0`/`ota_1`) while preserving `nvs` (`0x9000`) and `phy_init` (`0xf000`) offsets, `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` is enabled in `sdkconfig.defaults`, `src/led_status.{h,c}` adds the 5 Hz `VCI_LED_OTA_UPDATE` mode, and `src/ota_manager.{h,c}` implements the Core 0 OTA state machine (opcodes `0x10`–`0x13`, encrypted-BT and active-CLL interlocks, `OTA_WITH_SEQUENTIAL_WRITES`, hardware-accelerated PSA SHA-256 verification, 15 s inactivity watchdog, disconnect abort, 500 ms deferred reboot, and autonomous boot confirmation). On the PC host, `pc_app/vci_ota.py` provides the shared async updater with BT Classic SPP + BLE NUS (ATT-MTU chunked) support, live progress reporting, and post-reboot `PDUGetVersion` verification, exposed via both `pc_app/vci_fw_update.py` and `pc_app/obd_scanner_app.py` (`--update-fw` and interactive menu option `[9]`).

---

## 2. Task Completion Matrix

| Task ID | Status | Files Created / Modified | Notes |
| :--- | :--- | :--- | :--- |
| `TASK-001` | Done | `partitions.csv`, `platformio.ini`, `sdkconfig.defaults`, `sdkconfig.esp32dev`, `src/vci_config.h` | Dual-slot 1.94 MB A/B OTA partition table preserving `nvs`/`phy_init`, `board_build.partitions = partitions.csv` in `platformio.ini`, rollback enabled, `VCI_BLE_RX_RING_SIZE=4096U`, OTA constants added. |
| `TASK-002` | Done | `src/led_status.h`, `src/led_status.c` | Added `VCI_LED_OTA_UPDATE` (5 Hz continuous blink: 100 ms ON / 100 ms OFF) with precedence over activity pulses. |
| `TASK-003` | Done | `src/dpdu_protocol.h` | Added vendor OTA opcodes `PDU_CMD_OTA_BEGIN` (`0x10`) .. `PDU_CMD_OTA_ABORT` (`0x13`), OTA status codes `0x10`–`0x16`, and `from_wireless` parameter on `dpdu_engine_handle_host_cmd`. |
| `TASK-004` | Done | `src/ota_manager.h`, `src/ota_manager.c`, `src/CMakeLists.txt` | Implemented static-memory Core 0 OTA manager with `esp_ota_*`, PSA SHA-256, constant-time digest compare, 15 s inactivity timer, 500 ms reboot timer, disconnect abort, and boot confirmation; registered in CMake. |
| `TASK-005` | Done | `src/dpdu_protocol.c`, `src/main.c` | Wired active-OTA interlock on `PDU_CMD_CONNECT` and `PDU_CMD_START_COP`, OTA opcode dispatch, `from_wireless` tagging (`true` for BT, `false` for UART0), disconnect abort hook, `ota_manager_poll()` in `host_io_task`, and `ota_manager_confirm_boot_if_pending()` in `app_main()`. |
| `TASK-006` | Done | `pc_app/dpdu_client.py`, `pc_app/vci_ota.py` | Added Python OTA constants & status formatter; implemented shared async OTA engine with file validation, SHA-256, pre/post `PDUGetVersion`, BLE ATT-MTU chunking, CRC retry, live progress, Ctrl-C abort, and post-reboot reconnect. |
| `TASK-007` | Done | `pc_app/vci_fw_update.py`, `pc_app/obd_scanner_app.py` | Created standalone CLI updater (`vci_fw_update.py`) and integrated `--update-fw <path>` CLI flag + interactive menu option `[9] Update VCI Firmware (Bluetooth OTA)`. |
| `TASK-008` | Done | `pc_app/test_vci_ota.py` | Added 9 host-side unit tests covering file validation, progress formatting, BT Classic & BLE MTU-chunked flows, CRC retry, error status handling, and CLI exit codes; verified clean PlatformIO build. |

---

## 3. Design Deviations & Feedback

- **ESP-IDF 6.1.0 SHA-256 Header (`psa/crypto.h` vs `mbedtls/sha256.h`)**: `02-design.md` referenced `mbedtls/sha256.h`, which was removed from public include paths in ESP-IDF 6.1.0 (mbedTLS 4.0 / TF-PSA-Crypto). `src/ota_manager.c` uses ESP-IDF 6.1.0's standard hardware-accelerated PSA Crypto streaming hash API (`psa/crypto.h`: `psa_hash_setup(..., PSA_ALG_SHA_256)`, `psa_hash_update`, `psa_hash_finish`, `psa_hash_abort`), matching `esp_ota_ops.c` in ESP-IDF 6.1.0. Zero functional or protocol deviation; hardware SHA acceleration and static zero-heap semantics are preserved.

---

## 4. Verification Results

| Check | Command | Result | Notes |
| :--- | :--- | :--- | :--- |
| Firmware Build & Wired Flash | `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/platformio run -t upload` | Pass | 0 errors/warnings; RAM 87,236 / 327,680 B (26.6%); Flash **930,785 / 2,031,616 B (45.8%)**; flashed `bootloader.bin` (`0x1000`), `partitions.bin` (`0x8000`), `ota_data_initial.bin` (`0x10000`), and `firmware.bin` (`0x20000` = `ota_0`). |
| Kconfig / Partition Verification | `grep -E "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE\|CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK\|CONFIG_PARTITION_TABLE_CUSTOM_FILENAME" sdkconfig.esp32dev` | Pass | `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`, `CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK` unset, `partitions.csv` active. |
| Python Syntax & CLI Check | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -m py_compile pc_app/dpdu_client.py pc_app/vci_ota.py pc_app/vci_fw_update.py pc_app/obd_scanner_app.py pc_app/test_vci_ota.py` | Pass | Clean compilation; `--help` verified on both CLI entrypoints. |
| Developer Unit Tests | `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -m unittest discover -s pc_app -p "test_vci_ota.py" -v` | Pass (`12/12`) | All 12 tests pass in ~0.97 s (including `BUG-001` BlueZ BLE MTU acquisition regression test). |

---

## 5. Review & Feedback Resolution Log (If Iterated)

| Finding ID | Source (`code-review` / `test-report`) | Resolution |
| :--- | :--- | :--- |
| `CR-001` | `04-code-review.md` | Refactored `pc_app/vci_ota.py::run_firmware_update()` into a concise top-level orchestrator by extracting `_OtaTransferError`, `_error_result()`, `_query_pre_version()`, `_ota_begin()`, `_ota_stream_chunks()`, and `_ota_commit()`. |
| `CR-002` | `04-code-review.md` | Validated local `.bin` file with `validate_firmware_file(fw_path)` in `pc_app/obd_scanner_app.py` menu option `[9]` before calling `pdu_disconnect(cll_id=0)` so invalid paths return cleanly to the menu without dropping active CLLs. |
| `CR-003` | `04-code-review.md` | Updated `src/ota_manager.c::ota_get_cmd_payload()` to return `NULL` when `cmd->length > DPDU_CMD_INLINE_MAX && cmd->ext_payload == NULL`, with explicit `NULL` guards in `ota_handle_begin()` and `ota_handle_data()`. |
| `CR-004` | `04-code-review.md` | Guarded `led_status_set_mode(VCI_LED_DISCONNECTED)` in `src/dpdu_protocol.c` (`dpdu_engine_destruct_all` and `PDU_CMD_DISCONNECT`) with `if (!ota_manager_is_active())` so `VCI_LED_OTA_UPDATE` is never overwritten mid-update. |
| `CR-005` | `04-code-review.md` | Updated `src/ota_manager.c` file header comment to reference `PSA Crypto SHA-256 (psa/crypto.h)`. |
| `CR-006` | `04-code-review.md` | Added `test_mid_transfer_data_error_sends_abort` and `test_cancelled_error_mid_transfer_sends_abort` in `pc_app/test_vci_ota.py` verifying best-effort `PDU_CMD_OTA_ABORT` and `EXIT_TRANSFER_ERR`. |
| `BUG-001` | `05-test-report.md` | Acquired negotiated BlueZ ATT MTU (`_backend._acquire_mtu()`) in `pc_app/obd_scanner_app.py::LeanDpduBleClient.connect_ble()` and in `pc_app/vci_ota.py::_resolve_ble_write_chunk_size()` (also checking `NUS_RX_CHAR_UUID`'s `max_write_without_response_size` and avoiding Bleak's default-MTU warning), slicing 1038 B frames into 244 B Write-Without-Response packets (5 writes/chunk vs. 52). Added `test_ble_bluez_mtu_acquisition_prevents_20b_fallback` in `pc_app/test_vci_ota.py`. |

---

## 6. Handoff Notes for Code Reviewer & SW Tester

- **How to run / exercise**:
  - **One-time wired partition migration** (required before first wireless OTA on existing hardware): `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/platformio run -t upload`
  - **Standalone wireless OTA CLI**: `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 pc_app/vci_fw_update.py .pio/build/esp32dev/firmware.bin [--transport auto|bt-classic|ble]`
  - **Integrated scanner CLI**: `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 pc_app/obd_scanner_app.py --update-fw .pio/build/esp32dev/firmware.bin`
  - **Unit tests**: `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -m unittest discover -s pc_app -p "test_vci_ota.py" -v`
- **Prerequisites / Config**:
  - Ensure `sdkconfig.esp32dev` is generated from the updated `sdkconfig.defaults` (already regenerated during build verification).
  - Existing ESP32 devices must be flashed once over USB-UART0 with the new `partitions.bin` + `bootloader.bin` + `firmware.bin` before testing wireless OTA.
- **Areas worth extra scrutiny**:
  - `src/ota_manager.c`: `esp_ota_end()` handle ownership (handle cleared prior to `esp_ota_end()` so `ota_cleanup_session()` never double-aborts), overflow-safe offset + chunk length bounds check, constant-time SHA-256 comparison, and deferred abort cleanup via `ota_manager_request_abort()` / `ota_manager_poll()` to avoid calling flash APIs from Bluedroid or `esp_timer` callbacks.
  - `src/dpdu_protocol.c` & `src/main.c`: `from_wireless` transport gating (rejects UART0 with `PDU_ERR_OTA_NOT_ENCRYPTED`), active-CLL interlock (`PDU_ERR_OTA_ACTIVE_CLL`), and Update Mode interlock (`PDU_ERR_OTA_IN_PROGRESS`).
  - `pc_app/vci_ota.py`: BLE Write-Without-Response ATT-MTU slicing (`_write_wire_frame`), CRC retry loop on `PDU_IT_ERROR` (`PDU_ERR_CRC_MISMATCH`), and `KeyboardInterrupt` best-effort `OTA_ABORT`.
