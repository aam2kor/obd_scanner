# Architecture & Design Specification: VCI Firmware Update over Bluetooth

- **Feature Slug**: `bt-firmware-update`
- **Owner**: `sw-designer`
- **Status**: `Approved`
- **Version**: `1.0`
- **Last Updated**: `2026-11-27`
- **Upstream Spec**: [01-requirements.md](./01-requirements.md)

---

## 1. Design Overview

This design introduces a zero-brick, dual-slot (A/B) wireless firmware update capability for the ESP32-OBD-VCI over both Bluetooth Classic (SPP) and Bluetooth LE (NUS) by extending the existing ISO 22900-2:2022 App-Device IF (`0xAA55` + CRC-16/CCITT) wire protocol with four vendor OTA command opcodes (`0x10`–`0x13`). A new firmware module (`src/ota_manager.{h,c}`) runs on Core 0 inside `host_io_task`, enforcing the active-CLL safety interlock and encrypted-Bluetooth gate, streaming chunks via `OTA_WITH_SEQUENTIAL_WRITES` into the inactive 1.94 MB OTA partition, computing a running hardware-accelerated SHA-256 digest, and triggering a controlled reboot after atomic activation. On boot, an autonomous startup self-check confirms pending images via `esp_ota_mark_app_valid_cancel_rollback()` only after core and dual-mode Bluetooth initialization succeed, ensuring automatic bootloader rollback on any boot failure. On the PC host, a shared async engine (`pc_app/vci_ota.py`) powers both `pc_app/obd_scanner_app.py` (CLI flag + interactive menu) and a standalone CLI updater (`pc_app/vci_fw_update.py`) with live progress and post-reboot `PDUGetVersion` verification.

---

## 2. Requirements Traceability Matrix

| Req ID | Priority | Design Component / Mechanism | Verification Approach |
| :--- | :--- | :--- | :--- |
| `FR-001` | `Must` | Existing `bt_spp.c` + `ble_nus.c` transports; `pc_app/bt_classic_client.py::connect_vci_auto()` used by `pc_app/vci_ota.py` (BT Classic first, BLE fallback). | End-to-end hardware update over BT Classic and BLE |
| `FR-002` | `Must` | `PDU_CMD_OTA_BEGIN` (`0x10`) in `src/ota_manager.c::ota_manager_handle_begin()` validates encrypted BT link, idle OTA state, `0 < image_size <= update_part->size`, and returns synchronous `0x80` ACK with negotiated `max_chunk_size`. | Unit + negative boundary tests (`size=0`, `size>slot`, duplicate begin) |
| `FR-003` | `Must` | `ota_manager_handle_begin()` rejects with `PDU_ERR_OTA_ACTIVE_CLL` if `state->online_cll_count > 0`; `dpdu_engine_handle_host_cmd()` rejects `PDU_CMD_CONNECT` and `PDU_CMD_START_COP` with `PDU_ERR_OTA_IN_PROGRESS` while `ota_manager_is_active()`. | Interlock integration test (CLL online -> reject; Update Mode -> reject CLL/COP) |
| `FR-004` | `Must` | `PDU_CMD_OTA_DATA` (`0x11`) in `ota_manager_handle_data()` validates exact sequential `offset == bytes_written`, bounds `offset + len <= total_size`, writes via `esp_ota_write()`, updates `mbedtls_sha256_update()`, and returns synchronous `0x80` ACK (`next_offset`). | Chunk transfer, out-of-order offset, CRC corruption, and out-of-bounds tests |
| `FR-005` | `Must` | `PDU_CMD_OTA_COMMIT` (`0x12`) in `ota_manager_handle_commit()` checks `bytes_written == total_size`, constant-time SHA-256 comparison, and `esp_ota_end()` (validates ESP32 `0xE9` image header, segments, chip ID, checksum). | Corrupted byte, truncated transfer, and non-ESP32 binary negative tests |
| `FR-006` | `Must` | `ota_manager` performs no anti-rollback version comparison and `CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK` remains disabled; same-version and older-version valid images are accepted and activated. | Same-version re-flash and downgrade hardware tests |
| `FR-007` | `Must` | `ota_manager_handle_commit()` calls `esp_ota_set_boot_partition()`, sends `0x80` `PDU_STATUS_NOERROR` ACK, and starts a 500 ms one-shot `esp_timer` calling `esp_restart()` so the ACK flushes cleanly over RFCOMM/GATT. | Post-commit ACK receipt + reboot timing (< 5 s) hardware test |
| `FR-008` | `Must` | `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` in `sdkconfig.defaults`; `ota_manager_confirm_boot_if_pending()` in `app_main()` confirms pending slot only after core, CAN/D-PDU, BT Classic SPP, and BLE NUS initialization succeed. | Normal boot confirmation test + fault-injected rollback hardware test |
| `FR-009` | `Must` | `PDU_CMD_OTA_ABORT` (`0x13`), `ota_manager_request_abort()` on BT disconnect (`on_ble_nus_disconnect()`), and 15 s `esp_timer` inactivity watchdog call `esp_ota_abort()`, reset state to `OTA_STATE_IDLE`, and restore LED mode. | Mid-transfer abort, BT drop, 15 s timeout, and power-loss recovery tests |
| `FR-010` | `Must` | `VCI_LED_OTA_UPDATE` mode added to `src/led_status.{h,c}` driving GPIO 2 at a distinct continuous 5 Hz blink (100 ms ON / 100 ms OFF) with precedence over normal activity pulses while Update Mode is active. | Visual / logic-analyzer LED state verification |
| `FR-011` | `Must` | `pc_app/vci_ota.py` (pre-transfer local `.bin` validation + transport selection) wired into `pc_app/obd_scanner_app.py` (`--update-fw <path>` + menu option `9`) and standalone `pc_app/vci_fw_update.py`. | CLI + interactive menu + invalid-file negative tests |
| `FR-012` | `Must` | `pc_app/vci_ota.py` renders live progress (`%`, `KB / total KB`, `KB/s`, `ETA`) throttled to `<= 0.5 s` intervals, waits for reboot, reconnects via `connect_vci_auto()` within 30 s, and verifies via `PDUGetVersion`. | End-to-end CLI progress & post-reboot version verification test |
| `FR-013` | `Should` | `pc_app/vci_ota.py` queries and prints current VCI firmware version via `PDUGetVersion` (`PDU_IOCTL_GET_VERSION`) before sending `PDU_CMD_OTA_BEGIN`. | Pre-update output verification |
| `NFR-001` | `Must` | Stop-and-wait with `2048 B` chunks over BT Classic SPP + `OTA_WITH_SEQUENTIAL_WRITES` + `bt_spp_notify_activity()` keep-alive (~25–40 s for 1.5 MB, well under 60 s). | Hardware benchmark test (< 60 s) |
| `NFR-002` | `Must` | Stop-and-wait with `1024 B` chunks over BLE GATT NUS (Write-Without-Response multi-packet + 1 ACK notify) + `ble_nus_notify_activity()` keep-alive (~80–140 s for 1.5 MB, well under 300 s). | Hardware benchmark test (< 300 s) |
| `NFR-003` | `Must` | Inactive-slot-only writes + atomic `esp_ota_set_boot_partition()` + `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` + autonomous self-check guarantee 0% bricking. | Mid-transfer power-pull & unbootable image rollback tests |
| `NFR-004` | `Must` | `partitions.csv` preserves `nvs` (`0x9000`, `24 KB`) and `phy_init` (`0xf000`, `4 KB`) at exact existing offsets; `otadata` (`0x10000`, `8 KB`), `ota_0` (`0x20000`, `1.94 MB`), `ota_1` (`0x210000`, `1.94 MB`). | Partition table inspection & post-update BT bond retention test |
| `NFR-005` | `Must` | `ota_manager` enforces `from_wireless && (bt_spp_is_encrypted() || ble_nus_is_encrypted())` (rejecting UART0 and unencrypted links) + full-image SHA-256 verification before activation. | Security gate & 1-bit corruption negative tests |
| `NFR-006` | `Must` | Existing opcodes `0x01`–`0x08`, events `0x80`–`0x83`, `0xAA55` framing, and USB-UART0 paths remain untouched when `ota_manager_is_active()` is `false`. | Existing BLE, BT Classic, and Serial diagnostic regression suites |
| `NFR-007` | `Must` | Progress callback refreshes every `<= 0.5 s` (exceeding `<= 1.0 s` target); both CLI entrypoints return exit code `0` on verified success and non-zero (`1`–`4`) on any error. | CLI integration & exit-code test |

---

## 3. Technology Stack & Toolchain

Brownfield repository — no new external firmware libraries or Python packages are introduced.

| Layer / Tool | Choice & Version | Status (`Existing` / `New`) | Rationale / ADR |
| :--- | :--- | :---: | :--- |
| Firmware Language & SDK | C11 on **ESP-IDF 6.1.0** via PlatformIO (`espressif32`) | `Existing` | Matches existing VCI firmware codebase |
| Firmware OTA & Crypto | ESP-IDF built-in `app_update` (`esp_ota_ops.h`), `esp_image_format.h`, `mbedtls/sha256.h` (ESP32 HW SHA) | `Existing` (IDF built-in) | Native A/B partition management, rollback, and hardware SHA-256 (`ADR-001`, `ADR-002`, `ADR-004`) |
| Bluetooth Stack | Bluedroid Dual-Mode (`bt_spp.c` SPP v1.2 + `ble_nus.c` GATT NUS) | `Existing` | Zero GATT/SDP changes required (`ADR-001`) |
| PC Host Language & Runtime | Python 3 (`asyncio`, `hashlib`, `argparse`, `struct`) | `Existing` | Matches `pc_app/` stack |
| PC Bluetooth Libraries | `bleak`, `dbus-fast` (BlueZ D-Bus), stdlib `socket` (`AF_BLUETOOTH`) | `Existing` | Reuses `LeanDpduBtClassicClient` and `LeanDpduBleClient` |
| Build / Flash / Test Tools | PlatformIO (`pio run`), Python `unittest` / `pytest`, live hardware test harness | `Existing` | Standard repo build & verification toolchain |

---

## 4. System Architecture

### Component Diagram

```mermaid
flowchart TD
    subgraph PC["PC Host (Python 3 asyncio)"]
        CLI["pc_app/vci_fw_update.py\n(Standalone CLI)"]
        APP["pc_app/obd_scanner_app.py\n(--update-fw & Menu #9)"]
        OTA_PY["pc_app/vci_ota.py\n(Shared OTA Engine & Progress)"]
        BT_CLI["pc_app/bt_classic_client.py\n(connect_vci_auto: SPP -> BLE)"]
        DPDU_PY["pc_app/dpdu_client.py\n(0xAA55 Framing + 0x10..0x13)"]
        CLI --> OTA_PY
        APP --> OTA_PY
        OTA_PY --> BT_CLI
        OTA_PY --> DPDU_PY
    end

    subgraph ESP32["ESP32-OBD-VCI Firmware"]
        subgraph CORE0["Core 0 (PRO_CPU)"]
            SPP["bt_spp.c (RFCOMM Ch 1)"]
            BLE["ble_nus.c (GATT NUS)"]
            RING["s_ble_rx_ring (4096 B SPSC)"]
            HOST_IO["host_io_task (Prio 10)\n0xAA55 Stream Parser"]
            DPDU_C["dpdu_protocol.c\n(0x01..0x08 + OTA Dispatch)"]
            OTA_MGR["ota_manager.c\n(State Machine, SHA-256, 15s WDT)"]
            LED["led_status.c\n(GPIO 2: VCI_LED_OTA_UPDATE)"]
            SPP --> RING
            BLE --> RING
            RING --> HOST_IO
            HOST_IO --> DPDU_C
            DPDU_C --> OTA_MGR
            OTA_MGR --> LED
        end

        subgraph CORE1["Core 1 (APP_CPU)"]
            RT["vci_rt_task (Idle during OTA)\n8-CLL D-PDU / ISO-TP / CAN"]
        end

        subgraph FLASH["4 MB SPI Flash"]
            NVS["nvs (0x9000, 24 KB)\nBT Bonds Preserved"]
            OTADATA["otadata (0x10000, 8 KB)"]
            OTA0["ota_0 (0x20000, 1.94 MB)"]
            OTA1["ota_1 (0x210000, 1.94 MB)"]
        end

        OTA_MGR --> OTADATA
        OTA_MGR --> OTA0
        OTA_MGR --> OTA1
    end

    BT_CLI <-->|"Encrypted BT Classic SPP\nor BLE GATT NUS (0xAA55)"| SPP
    BT_CLI <-->|"Fallback Encrypted BLE"| BLE
```

### Key Sequence Flows

#### Happy Path: Full Wireless Firmware Update & Autonomous Boot Confirmation

```mermaid
sequenceDiagram
    participant Host as PC Host (vci_ota.py)
    participant BT as VCI BT Stack & host_io_task
    participant OTA as VCI ota_manager.c
    participant Flash as SPI Flash (Inactive Slot)

    Host->>Host: Validate local .bin (exists, non-empty, compute SHA-256)
    Host->>BT: Connect (BT Classic SPP first, BLE NUS fallback)
    Host->>BT: PDU_CMD_MOD_CTRL (PDU_IOCTL_GET_VERSION)
    BT-->>Host: 0x80 ACK [Current FW Version]
    Host->>BT: PDU_CMD_OTA_BEGIN (0x10) [total_size, sha256(32B)]
    BT->>OTA: ota_manager_handle_begin(from_wireless=true)
    OTA->>OTA: Check encrypted BT, 0 online CLLs, idle, size <= slot
    OTA->>Flash: esp_ota_begin(inactive_part, OTA_WITH_SEQUENTIAL_WRITES)
    OTA->>OTA: Set LED = VCI_LED_OTA_UPDATE, start 15s inactivity timer
    OTA-->>Host: 0x80 ACK [max_chunk_size, slot_size]

    loop offset = 0 .. total_size (step = max_chunk_size)
        Host->>BT: PDU_CMD_OTA_DATA (0x11) [offset(4B), chunk_bytes]
        BT->>OTA: ota_manager_handle_data()
        OTA->>OTA: Reset 15s timer, check offset == bytes_written
        OTA->>Flash: esp_ota_write(handle, chunk, len)
        OTA->>OTA: mbedtls_sha256_update(chunk, len)
        OTA-->>Host: 0x80 ACK [next_offset(4B)]
        Host->>Host: Update live progress (%, KB/s, ETA)
    end

    Host->>BT: PDU_CMD_OTA_COMMIT (0x12) []
    BT->>OTA: ota_manager_handle_commit()
    OTA->>OTA: Verify bytes_written == total_size & SHA-256 match
    OTA->>Flash: esp_ota_end(handle) (validates ESP32 header & checksum)
    OTA->>Flash: esp_ota_set_boot_partition(inactive_part)
    OTA-->>Host: 0x80 ACK [NOERROR]
    OTA->>OTA: Schedule 500 ms one-shot timer -> esp_restart()
    Note over BT,Flash: VCI reboots into newly flashed slot (ESP_OTA_IMG_PENDING_VERIFY)
    Note over BT,Flash: app_main() initializes NVS, CAN, D-PDU, BT SPP, BLE NUS -> esp_ota_mark_app_valid_cancel_rollback()
    Host->>BT: Wait for disconnect, reconnect over BT (<= 30s timeout)
    Host->>BT: PDU_CMD_MOD_CTRL (PDU_IOCTL_GET_VERSION)
    BT-->>Host: 0x80 ACK [New FW Version]
```

#### Failure Path: Corrupted Image / Link Drop / Boot Rollback

```mermaid
sequenceDiagram
    participant Host as PC Host (vci_ota.py)
    participant OTA as VCI ota_manager.c
    participant Boot as ESP32 Bootloader

    alt Corrupted Image at Commit
        Host->>OTA: PDU_CMD_OTA_COMMIT (0x12)
        OTA->>OTA: Computed SHA-256 != Expected SHA-256
        OTA->>OTA: esp_ota_abort(), restore LED, state = IDLE
        OTA-->>Host: 0x80 NACK [PDU_ERR_OTA_VERIFY_FAILED (0x15)]
        Note over OTA: Active boot slot unchanged; VCI stays on current FW
    else Link Drop or 15s Inactivity Timeout Mid-Transfer
        Note over OTA: on_ble_nus_disconnect() or 15s timer fires
        OTA->>OTA: esp_ota_abort(), restore LED, state = IDLE
        Note over OTA: Active boot slot unchanged; next update restarts from byte 0
    else New Image Fails Autonomous Boot Self-Check
        Note over Boot: Bootloader boots pending slot
        Note over OTA: Crash / WDT / BT init failure before confirm
        Note over Boot: Next reset -> Bootloader auto-rolls back to previous confirmed slot
    end
```

---

## 5. Architecture Decision Records (ADRs)

### ADR-001: Extend Existing `0xAA55` App-Device IF with Vendor OTA Opcodes (`0x10`–`0x13`)
- **Context**: The VCI already communicates over encrypted Bluetooth Classic SPP (RFCOMM Ch 1) and Bluetooth LE GATT NUS using a binary `0xAA55` + CRC-16/CCITT wire protocol. We needed to decide whether to tunnel OTA over this existing interface or introduce a dedicated sideband BLE GATT service and second RFCOMM channel.
- **Options Considered**:
  1. **Option 1 (Selected)**: Extend `0xAA55` App-Device IF with vendor opcodes `0x10`–`0x13` (`CLL_ID=0x00`) and stop-and-wait flow control. — *Pros*: 100% transport-agnostic across BT Classic & BLE, zero GATT/SDP changes, reuses existing parser/CRC/encryption/4 KB static buffer, smallest footprint. | *Cons*: 10 B framing overhead per chunk (< 1%); slightly lower theoretical ceiling than sliding window.
  2. **Option 2**: Same `0xAA55` protocol + sliding-window pipelining and Core 1 double-buffered writer task. — *Pros*: Slightly faster (~15–25 s BT Classic). | *Cons*: ~8 KB extra static RAM, complex window/retry state machine, limited real-world gain due to ESP32 single-SPI-flash cache stalls.
  3. **Option 3**: Separate BLE GATT OTA Service + second BT Classic RFCOMM Channel 2. — *Pros*: Strict protocol separation. | *Cons*: Doubles Bluetooth transport plumbing on firmware & host, higher flash/RAM usage, more BlueZ/Bluedroid edge cases.
- **Decision**: **Option 1** (selected by stakeholder). Meets all performance (`NFR-001` < 60 s, `NFR-002` < 300 s) and compatibility (`NFR-006`) targets with minimal complexity and zero new dependencies.
- **Consequences**: `VCI_BLE_RX_RING_SIZE` increases from `2048 B` to `4096 B` (+2 KB static `.bss` RAM) so full `2048 B` OTA chunk frames never overrun the SPSC ring buffer.

### ADR-002: 4 MB Dual-Slot OTA Partition Layout Preserving NVS & PHY Init Offsets
- **Context**: The current `partitions.csv` has a single 2 MB `factory` partition at `0x10000`, which cannot support zero-brick A/B updates. `NFR-004` requires two OTA slots `>= 1.5 MB` each while preserving NVS Bluetooth bonds.
- **Options Considered**:
  1. **Preserve `nvs` (`0x9000`) & `phy_init` (`0xf000`), add `otadata` (`0x10000`, `8 KB`), and split `0x20000`–`0x400000` into two 1.94 MB slots (`ota_0` & `ota_1`)** — *Pros*: Exact NVS offset preservation (bonds survive migration & OTA), 1.94 MB per slot (>1 MB headroom over current ~896 KB firmware), 64 KB aligned app partitions. | *Cons*: Drops `factory` partition; requires one-time USB-UART flash to migrate existing devices.
  2. **Keep a smaller `factory` + two 1.1 MB OTA slots** — *Pros*: Retains factory fallback. | *Cons*: Violates `NFR-004` (`>= 1.5 MB` per slot) and leaves inadequate growth headroom for dual-mode BT firmware.
- **Decision**: Adopt Option 1 (`nvs` `0x9000`/`0x6000`, `phy_init` `0xf000`/`0x1000`, `otadata` `0x10000`/`0x2000`, `ota_0` `0x20000`/`0x1F0000`, `ota_1` `0x210000`/`0x1F0000`).
- **Consequences**: Devices running the legacy single-`factory` layout require a one-time wired USB-UART flash of the new partition table + OTA-capable firmware.

### ADR-003: `OTA_WITH_SEQUENTIAL_WRITES` & Core 0 Execution for Flash-Stall Safety
- **Context**: On ESP32, SPI flash erase/write disables the flash cache on both cores. Erasing an entire 1.94 MB partition upfront inside `esp_ota_begin()` blocks for ~4–8 seconds, which can trip the 5.0 s BT Classic Link Supervision Timeout (LSTO) or BLE supervision timeout.
- **Options Considered**:
  1. **Use `OTA_WITH_SEQUENTIAL_WRITES` inside `host_io_task` (Core 0, Priority 10)** — *Pros*: Erases only one 4 KB sector on demand (~30–50 ms), never stalls BT links or triggers WDT, zero extra task stack/synchronization overhead. | *Cons*: `host_io_task` blocks for ~5–50 ms per chunk (acceptable because stop-and-wait pauses the host until the ACK is sent).
  2. **Upfront full-partition erase (`OTA_SIZE_UNKNOWN`)** — *Pros*: Simpler write path. | *Cons*: Multi-second stall during `OTA_BEGIN` risks BT link drop and host ACK timeout.
- **Decision**: Use `esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &s_ota_handle)` executed in `host_io_task` (Core 0, priority 10 — below Bluedroid/BT controller priorities).
- **Consequences**: `OTA_BEGIN` responds in `< 50 ms`; each `OTA_DATA` chunk ACK takes ~10–60 ms (including occasional 4 KB sector erase), staying two orders of magnitude below the 5.0 s LSTO.

### ADR-004: Autonomous Boot Self-Check & Native ESP-IDF Rollback Confirmation
- **Context**: `FR-008` and `NFR-003` require automatic rollback if a newly flashed image crashes, hangs, or fails Bluetooth initialization after reboot.
- **Options Considered**:
  1. **Enable `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` and call `esp_ota_mark_app_valid_cancel_rollback()` at the end of `app_main()` after core + BT Classic SPP + BLE NUS init succeed** — *Pros*: Native bootloader guarantee, zero custom NVS boot-counter logic, catches crashes/panics/init failures automatically. | *Cons*: Requires `app_main()` init sequence to remain deterministic and complete cleanly.
  2. **Require the PC host to send an explicit "Confirm" command after reconnecting** — *Pros*: Confirms end-to-end host RF reachability. | *Cons*: Violates `FR-008` ("autonomous startup self-check") and would spuriously roll back if the PC host disconnects or powers off during reboot.
- **Decision**: Adopt Option 1. `ota_manager_confirm_boot_if_pending()` runs in `app_main()` immediately after NVS, LED, CAN HAL, ECU sim, D-PDU engine, `vci_rt_task`, UART0, `tx_pq_init()`, `bt_dual_mode_init()`, `bt_spp_init()`, `ble_nus_init()`, and `host_io_task` all succeed.
- **Consequences**: Any fatal `ESP_ERROR_CHECK`, panic, or watchdog reset during startup leaves the slot in `ESP_OTA_IMG_PENDING_VERIFY`, causing the bootloader to automatically revert to the prior confirmed slot on the next reset.

---

## 6. Detailed Design

### 6.1 Module & File Breakdown

| File / Module Path | Action | Responsibility | Dependencies |
| :--- | :---: | :--- | :--- |
| `partitions.csv` | Modify | Define 4 MB A/B OTA partition table (`nvs`, `phy_init`, `otadata`, `ota_0`, `ota_1`) preserving `nvs`/`phy_init` offsets. | ESP-IDF partition generator |
| `sdkconfig.defaults` | Modify | Enable `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` and ensure OTA app update defaults are active. | ESP-IDF Kconfig |
| `src/vci_config.h` | Modify | Bump `VCI_BLE_RX_RING_SIZE` from `2048U` to `4096U`; add OTA chunk/timeout constants (`VCI_OTA_MAX_CHUNK_BTC`, `VCI_OTA_MAX_CHUNK_BLE`, `VCI_OTA_INACTIVITY_TIMEOUT_US`, `VCI_OTA_REBOOT_DELAY_US`). | — |
| `src/led_status.h`, `src/led_status.c` | Modify | Add `VCI_LED_OTA_UPDATE` mode (5 Hz continuous blink, 100 ms ON / 100 ms OFF) taking precedence over activity pulses while active. | `vci_config.h`, `esp_timer.h` |
| `src/ota_manager.h`, `src/ota_manager.c` | Create | Own OTA session state machine, pre-checks (encrypted BT, 0 CLLs, slot capacity), `esp_ota_*` lifecycle, running `mbedtls_sha256` digest, 15 s inactivity `esp_timer`, 500 ms deferred reboot timer, disconnect abort hook, and boot self-check confirmation. | `esp_ota_ops.h`, `mbedtls/sha256.h`, `esp_timer.h`, `dpdu_protocol.h`, `bt_spp.h`, `ble_nus.h`, `led_status.h` |
| `src/dpdu_protocol.h`, `src/dpdu_protocol.c` | Modify | Add vendor OTA opcodes `PDU_CMD_OTA_BEGIN` (`0x10`) .. `PDU_CMD_OTA_ABORT` (`0x13`) and OTA status codes (`0x10`–`0x17`); gate `PDU_CMD_CONNECT` & `PDU_CMD_START_COP` when `ota_manager_is_active()`; route `0x10`–`0x13` to `ota_manager_handle_cmd()`. | `ota_manager.h` |
| `src/main.c` | Modify | Pass transport source (`from_wireless`) or gate UART0 OTA commands; invoke `ota_manager_request_abort()` on BT disconnect (`on_ble_nus_disconnect()`) and poll `ota_manager_poll()` in `host_io_task`; call `ota_manager_init()` and `ota_manager_confirm_boot_if_pending()` in `app_main()`. | `ota_manager.h` |
| `src/CMakeLists.txt` | Modify | Register `"ota_manager.c"` in `idf_component_register(SRCS ...)`. | — |
| `pc_app/dpdu_client.py` | Modify | Add Python constants for `PDU_CMD_OTA_BEGIN`..`PDU_CMD_OTA_ABORT` and `PDU_ERR_OTA_*` status codes + human-readable status names. | — |
| `pc_app/vci_ota.py` | Create | Shared async OTA client: local `.bin` validation & SHA-256 computation, pre-update `PDUGetVersion`, `OTA_BEGIN`/`OTA_DATA`/`OTA_COMMIT`/`OTA_ABORT` protocol execution, live progress reporting (`%`, KB, `KB/s`, `ETA`), post-reboot reconnect (`<= 30 s`) & `PDUGetVersion` verification. | `dpdu_client.py`, `bt_classic_client.py`, `obd_scanner_app.py` |
| `pc_app/vci_fw_update.py` | Create | Standalone CLI script (`--file`, `--transport`, `--address`, `--no-verify`) calling `vci_ota.py` with deterministic exit codes (`0` success, non-zero error). | `vci_ota.py` |
| `pc_app/obd_scanner_app.py` | Modify | Add `--update-fw <path>` CLI flag and interactive menu option `[9] Update VCI Firmware (Bluetooth OTA)` calling `vci_ota.py`. | `vci_ota.py` |

---

### 6.2 Interfaces, Contracts & Data Models

#### A. Partition Table (`partitions.csv`)

```csv
# Name,   Type, SubType, Offset,   Size,     Flags
nvs,      data, nvs,     0x9000,   0x6000,
phy_init, data, phy,     0xf000,   0x1000,
otadata,  data, ota,     0x10000,  0x2000,
ota_0,    app,  ota_0,   0x20000,  0x1F0000,
ota_1,    app,  ota_1,   0x210000, 0x1F0000,
```

- `nvs` (`0x9000`, 24 KB) and `phy_init` (`0xf000`, 4 KB): **unchanged offsets** -> existing Bluetooth bonds preserved.
- `otadata` (`0x10000`, 8 KB): stores active boot slot and `ESP_OTA_IMG_PENDING_VERIFY` state.
- `ota_0` (`0x20000`, `0x1F0000` = 2,031,616 B = **1.9375 MB**) and `ota_1` (`0x210000`, `0x1F0000` = **1.9375 MB**): total flash end = `0x400000` (exact 4 MB).

#### B. Wire Protocol Extension (`0xAA55` Framing, `CLL_ID = 0x00`)

All OTA commands reuse the standard App-Device IF frame:
`[ SOF (2B: 0xAA55) | Msg_Type (1B) | CLL_ID (1B = 0x00) | COP_ID (1B) | Status (1B = 0x00) | Payload_Len (2B LE) | Payload | CRC16-CCITT (2B LE) ]`

All OTA responses are standard synchronous `PDU_EVT_CMD_ACK` (`0x80`) frames echoing `CLL_ID = 0x00` and `COP_ID`, with status in Header Byte 5:

| Command Opcode | Name | Request Payload (Host -> VCI) | Success (`0x00`) ACK Payload (VCI -> Host) |
| :--- | :--- | :--- | :--- |
| `0x10` | `PDU_CMD_OTA_BEGIN` | `[image_size: 4B LE][sha256: 32B]` (36 B total) | `[max_chunk_size: 2B LE][slot_size: 4B LE]` (6 B total) |
| `0x11` | `PDU_CMD_OTA_DATA` | `[offset: 4B LE][chunk_data: 1..max_chunk_size B]` | `[next_offset: 4B LE]` (4 B total) |
| `0x12` | `PDU_CMD_OTA_COMMIT` | *(empty, 0 B)* | *(empty, 0 B)* — VCI reboots 500 ms after ACK |
| `0x13` | `PDU_CMD_OTA_ABORT` | *(empty, 0 B)* | *(empty, 0 B)* |

**Negotiated `max_chunk_size` returned by `PDU_CMD_OTA_BEGIN`**:
- When `bt_spp_is_connected()`: `VCI_OTA_MAX_CHUNK_BTC = 2048U` bytes (wire frame = `8 + 4 + 2048 + 2 = 2062 B`, comfortably inside 4,096 B `s_ble_rx_ring` and 4,104 B `ext_payload`).
- When `ble_nus_is_connected()`: `VCI_OTA_MAX_CHUNK_BLE = 1024U` bytes (wire frame = `8 + 4 + 1024 + 2 = 1038 B`, ~5 BLE Write-Without-Response packets per ACK).

**New Synchronous `0x80` Status Codes (`dpdu_status_t` in `src/dpdu_protocol.h` & `pc_app/dpdu_client.py`)**:

| Code | Constant Name | Meaning |
| :--- | :--- | :--- |
| `0x10` | `PDU_ERR_OTA_NOT_ENCRYPTED` | OTA rejected: link is not an encrypted Bluetooth connection (e.g., UART0 or unencrypted link) |
| `0x11` | `PDU_ERR_OTA_ACTIVE_CLL` | OTA rejected: one or more OBD-II CLLs are currently online (`FR-003`) |
| `0x12` | `PDU_ERR_OTA_IN_PROGRESS` | OTA already active (duplicate `OTA_BEGIN`), or diagnostic command (`CLL_Connect` / `StartComPrimitive`) rejected during Update Mode (`FR-002`, `FR-003`) |
| `0x13` | `PDU_ERR_OTA_SIZE_INVALID` | Declared `image_size == 0` or `image_size > update_partition->size`, or chunk writes past `image_size` (`FR-002`, `FR-004`) |
| `0x14` | `PDU_ERR_OTA_SEQ_MISMATCH` | Chunk `offset != expected_offset` (or `OTA_DATA`/`OTA_COMMIT` received when not in Update Mode) (`FR-004`) |
| `0x15` | `PDU_ERR_OTA_VERIFY_FAILED` | `OTA_COMMIT` failed: incomplete byte count, SHA-256 digest mismatch, or invalid ESP32 app image header (`FR-005`) |
| `0x16` | `PDU_ERR_OTA_FLASH_ERR` | Underlying `esp_ota_begin` / `esp_ota_write` / `esp_ota_set_boot_partition` flash error |

#### C. Firmware Module Interface (`src/ota_manager.h`)

```c
#ifndef OTA_MANAGER_H
#define OTA_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "dpdu_protocol.h"

typedef enum {
    VCI_OTA_STATE_IDLE = 0,
    VCI_OTA_STATE_RECEIVING,
    VCI_OTA_STATE_REBOOTING,
} vci_ota_state_t;

/** Initialize OTA manager resources (inactivity & reboot esp_timers). */
esp_err_t ota_manager_init(void);

/**
 * Autonomous boot self-check (FR-008): if running partition is in
 * ESP_OTA_IMG_PENDING_VERIFY, confirm it via esp_ota_mark_app_valid_cancel_rollback().
 * Must be called in app_main() only after core + BT Classic + BLE init succeed.
 */
void ota_manager_confirm_boot_if_pending(void);

/** Returns true while an OTA update session is active or pending reboot. */
bool ota_manager_is_active(void);

/**
 * Handle an incoming vendor OTA command (0x10..0x13) on Core 0 (host_io_task).
 * @param state         VCI D-PDU engine state (used to verify online_cll_count == 0).
 * @param cmd           Parsed 0xAA55 command frame.
 * @param send_fn       Synchronous 0x80 ACK/NACK packet sender.
 * @param from_wireless True if frame arrived over BT Classic SPP or BLE NUS; false if UART0.
 */
void ota_manager_handle_cmd(
    const dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn,
    bool from_wireless
);

/**
 * Non-blocking abort request safe to call from Bluedroid disconnect callbacks
 * or esp_timer callbacks. Actual esp_ota_abort() cleanup executes in ota_manager_poll().
 */
void ota_manager_request_abort(void);

/**
 * Periodic poll called in host_io_task loop to execute deferred abort cleanup
 * (disconnect or 15 s inactivity timeout) safely outside BT/timer callbacks.
 */
void ota_manager_poll(void);

#endif /* OTA_MANAGER_H */
```

#### D. Status LED Mode Extension (`src/led_status.h`)

```c
typedef enum {
    VCI_LED_DISCONNECTED = 0,   /* Double-blink heartbeat every 1s */
    VCI_LED_CONNECTED_IDLE,     /* Steady 1 Hz blink (500ms ON / 500ms OFF) */
    VCI_LED_OTA_UPDATE,         /* Continuous 5 Hz blink (100ms ON / 100ms OFF; overrides activity pulse) */
} vci_led_mode_t;
```

In `led_status_task()` (50 ms tick):
- Check `if (s_led_mode == VCI_LED_OTA_UPDATE)` **before** `s_activity_until_us`: `level = ((tick / 2U) & 1U) ? 1U : 0U;` (100 ms ON, 100 ms OFF).
- On exiting Update Mode (via abort, error, or disconnect), `ota_manager` restores `VCI_LED_CONNECTED_IDLE` if wireless is still connected or `VCI_LED_DISCONNECTED` otherwise.

#### E. PC Host Shared OTA Engine (`pc_app/vci_ota.py`)

```python
@dataclass
class OtaResult:
    success: bool
    transport_used: str
    pre_fw_version: Optional[int]
    post_fw_version: Optional[int]
    bytes_sent: int
    elapsed_s: float
    error_message: Optional[str] = None

def validate_firmware_file(bin_path: str) -> Tuple[bytes, bytes]:
    """Read and validate local .bin file (exists, readable, non-empty).
    Returns (firmware_bytes, sha256_digest_32b). Raises ValueError/OSError on failure.
    """

async def run_firmware_update(
    bin_path: str,
    transport: str = "auto",          # "auto" | "bt-classic" | "ble"
    address: Optional[str] = None,
    device_name: str = VCI_BLE_NAME,
    verify_reboot: bool = True,
    reboot_timeout_s: float = 30.0,
    existing_client: Optional[LeanDpduBleClient] = None,
    existing_transport: Optional[str] = None,
) -> OtaResult:
    """Execute full end-to-end OTA update workflow:
    1. Validate local .bin & compute SHA-256.
    2. Connect (or reuse existing wireless client; disconnect any active CLLs first if in menu).
    3. Query & display current FW version (PDUGetVersion).
    4. Send PDU_CMD_OTA_BEGIN -> read negotiated max_chunk_size & slot_size.
    5. Stream PDU_CMD_OTA_DATA chunks with stop-and-wait ACK, refreshing progress <= 0.5 s.
    6. Send PDU_CMD_OTA_COMMIT -> wait for final ACK.
    7. Close link, wait 2.5 s for reboot, reconnect within reboot_timeout_s, query PDUGetVersion.
    """
```

**CLI Interfaces**:
- Standalone script: `python3 pc_app/vci_fw_update.py <firmware.bin> [--transport auto|bt-classic|ble] [--address MAC] [--no-verify]`
- Integrated scanner CLI: `python3 pc_app/obd_scanner_app.py --update-fw <firmware.bin> [--transport auto|bt-classic|ble] [--address MAC]`
- Integrated scanner interactive menu: Option `[9] Update VCI Firmware (Bluetooth OTA)` — prompts for `.bin` path, disconnects all active CLLs (`pdu_disconnect(cll_id=0)`), runs `run_firmware_update()`, and reconnects/exits cleanly.
- Exit codes (`NFR-007`): `0` = verified success; `1` = invalid local file; `2` = connection/transport error; `3` = VCI rejected / transfer / verification error; `4` = post-reboot reconnection/verification timeout.

---

### 6.3 Error Handling, Edge Cases & Observability

- **Validation & Input Boundaries**:
  - `OTA_BEGIN`: Must have `cmd->length == 36`, `cmd->cll_id == 0`, `from_wireless == true`, encrypted BT link, `state->online_cll_count == 0`, `s_ota_state == VCI_OTA_STATE_IDLE`, `image_size > 0 && image_size <= update_part->size`.
  - `OTA_DATA`: Must have `s_ota_state == VCI_OTA_STATE_RECEIVING`, `cmd->length > 4`, `offset == s_bytes_written`, `chunk_len <= s_max_chunk_size`, and `(uint64_t)offset + chunk_len <= s_total_size` (overflow-safe bounds check).
  - `OTA_COMMIT`: Must have `s_ota_state == VCI_OTA_STATE_RECEIVING`, `s_bytes_written == s_total_size`, constant-time 32-byte SHA-256 match, and `esp_ota_end()` returning `ESP_OK`.
  - `OTA_ABORT`: Idempotent — if `VCI_OTA_STATE_RECEIVING`, aborts and cleans up; if `VCI_OTA_STATE_IDLE`, still returns `PDU_STATUS_NOERROR` ACK.
- **Failure Modes & Recovery**:
  - **15 s Inactivity Watchdog**: `esp_timer` armed on `OTA_BEGIN` and restarted on every valid `OTA_DATA`. On expiry, sets `s_abort_pending = true` and notifies `host_io_task` so `ota_manager_poll()` executes `esp_ota_abort()` cleanly.
  - **Bluetooth Disconnect**: `on_ble_nus_disconnect()` calls `ota_manager_request_abort()` and wakes `host_io_task`, aborting within `< 50 ms` and leaving the active slot untouched.
  - **BT Power-Save Prevention**: Every `OTA_BEGIN` and `OTA_DATA` calls `bt_spp_notify_activity()` / `ble_nus_notify_activity()` so neither BT Classic Sniff Mode nor BLE Idle Latency activates mid-transfer.
  - **BLE Write Pacing**: On BLE NUS, `LeanDpduBleClient` splits each `1038 B` wire frame into ATT-MTU-sized `write_gatt_char(..., response=False)` writes (e.g., `244 B` each), followed by waiting for the VCI's `0x80` ACK notification (timeout `5.0 s`). If a single chunk fails with CRC error (`0x83` `PDU_ERR_CRC_MISMATCH`) or timeout, the host can retry the same offset up to 2 times before aborting cleanly with `PDU_CMD_OTA_ABORT`.
  - **KeyboardInterrupt (Ctrl-C)**: PC host catches `KeyboardInterrupt`, attempts best-effort `PDU_CMD_OTA_ABORT`, closes the BT link, and exits non-zero.
- **Observability**:
  - Live PC terminal progress line: `[OTA] 45.2% (416.0 / 920.0 KB) | 42.8 KB/s | ETA 12s` updated at most every `0.25 s` (and guaranteed `<= 1.0 s`).
  - Pre-update & post-update firmware versions printed clearly (`v2.1.0 -> v2.2.0` or `v2.1.0 -> v2.1.0 (re-flash)`).
  - VCI status LED provides unmistakable visual feedback (`5 Hz` continuous blink during Update Mode).

---

### 6.4 Security & NFR Realization

- **Encrypted-Only Wireless Gate (`NFR-005`)**: `ota_manager_handle_cmd()` rejects any frame where `!from_wireless` (blocks USB-UART0) or `!(bt_spp_is_encrypted() || ble_nus_is_encrypted())` with `PDU_ERR_OTA_NOT_ENCRYPTED`.
- **Full-Image Integrity (`NFR-005`)**: Running hardware-accelerated `mbedtls_sha256` over every written byte + constant-time digest comparison + `esp_ota_end()` ESP32 image header & checksum verification guarantees 100% detection of bit-level corruption or non-ESP32 binaries before boot partition activation.
- **Zero-Brick Reliability (`NFR-003`, `NFR-004`)**: Writes target only `esp_ota_get_next_update_partition(NULL)` (never the running slot); `otadata` is updated atomically only at commit; `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` + autonomous boot self-check guarantees automatic fallback on boot failure; `nvs` offset `0x9000` is unchanged so Bluetooth bonds survive updates.
- **Performance Budgets (`NFR-001`, `NFR-002`)**:
  - BT Classic SPP (`2048 B` chunks): ~750 chunks for 1.5 MB × ~35–45 ms/chunk (RF + sequential flash write + ACK) ≈ **26–34 seconds** (`< 60 s`).
  - BLE GATT NUS (`1024 B` chunks, MTU 247): ~1,500 chunks for 1.5 MB × ~60–90 ms/chunk ≈ **90–135 seconds** (`< 300 s`).
- **Backward Compatibility (`NFR-006`)**: Zero changes to `0x01`–`0x08` payload formats, `0x80`–`0x83` event formats, BLE GATT UUIDs, or BT Classic SDP/RFCOMM Channel 1.

---

### 6.5 Migration & Rollout Considerations

- **One-Time Wired Partition Migration**: Existing devices flashed with the legacy single-`factory` `partitions.csv` (`0x10000`, 2 MB) must be flashed once over USB-UART0 (`pio run -t upload`) with the new dual-slot `partitions.csv` and OTA-capable firmware. Because `nvs` (`0x9000`, `0x6000`) and `phy_init` (`0xf000`, `0x1000`) remain at identical offsets, existing Bluetooth bonds in NVS are preserved during and after migration.
- **Subsequent Updates**: All future firmware updates (upgrades, downgrades, and same-version re-flashes) occur wirelessly over Bluetooth Classic SPP or BLE NUS.

---

## 7. Implementation Plan

Ordered tasks for **SW Implementer (`sw-implementer`)**:

| Task ID | Description | Target Files | Depends On | Traces To |
| :--- | :--- | :--- | :---: | :--- |
| `TASK-001` | Update `partitions.csv` to dual-slot 1.94 MB A/B OTA layout preserving `nvs`/`phy_init`, enable `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` in `sdkconfig.defaults`, and bump `VCI_BLE_RX_RING_SIZE` to `4096U` + add OTA constants in `src/vci_config.h`. | `partitions.csv`, `sdkconfig.defaults`, `src/vci_config.h` | — | `NFR-003`, `NFR-004`, `FR-008` |
| `TASK-002` | Add `VCI_LED_OTA_UPDATE` (5 Hz continuous blink with precedence over activity pulse) to `src/led_status.{h,c}`. | `src/led_status.h`, `src/led_status.c` | `TASK-001` | `FR-010` |
| `TASK-003` | Extend `src/dpdu_protocol.h` with vendor OTA opcodes (`0x10`–`0x13`) and OTA error status codes (`0x10`–`0x16`). | `src/dpdu_protocol.h` | `TASK-001` | `FR-002`, `FR-003`, `FR-004`, `FR-005`, `NFR-006` |
| `TASK-004` | Implement `src/ota_manager.{h,c}` (state machine, pre-checks, `OTA_WITH_SEQUENTIAL_WRITES`, `mbedtls_sha256`, `esp_ota_end()` header check, atomic activation + 500 ms reboot timer, 15 s inactivity watchdog, disconnect abort, and `ota_manager_confirm_boot_if_pending()`) and register in `src/CMakeLists.txt`. | `src/ota_manager.h`, `src/ota_manager.c`, `src/CMakeLists.txt` | `TASK-002`, `TASK-003` | `FR-002`..`FR-010`, `NFR-001`..`NFR-005` |
| `TASK-005` | Wire `ota_manager` into `src/dpdu_protocol.c` (interlock blocking `PDU_CMD_CONNECT`/`PDU_CMD_START_COP` during Update Mode, dispatch `0x10`–`0x13`) and `src/main.c` (`from_wireless` source tagging, disconnect abort hook, `ota_manager_poll()` in `host_io_task`, and `ota_manager_confirm_boot_if_pending()` in `app_main()`). | `src/dpdu_protocol.c`, `src/main.c` | `TASK-004` | `FR-003`, `FR-008`, `FR-009`, `NFR-005`, `NFR-006` |
| `TASK-006` | Add OTA protocol constants (`PDU_CMD_OTA_*`, `PDU_ERR_OTA_*`) to `pc_app/dpdu_client.py` and implement shared async updater `pc_app/vci_ota.py` (file validation, SHA-256, pre/post `PDUGetVersion`, chunk streaming, live progress, reboot reconnect, Ctrl-C abort). | `pc_app/dpdu_client.py`, `pc_app/vci_ota.py` | `TASK-003` | `FR-001`, `FR-004`, `FR-006`, `FR-011`, `FR-012`, `FR-013`, `NFR-007` |
| `TASK-007` | Create standalone CLI script `pc_app/vci_fw_update.py` and integrate `--update-fw <path>` CLI flag + interactive menu option `[9]` into `pc_app/obd_scanner_app.py`. | `pc_app/vci_fw_update.py`, `pc_app/obd_scanner_app.py` | `TASK-006` | `FR-001`, `FR-011`, `FR-012`, `FR-013`, `NFR-007` |
| `TASK-008` | Add host-side unit tests for `pc_app/vci_ota.py` (file validation, framing/ACK parsing, chunk sequencing, error code handling, exit codes) and verify clean PlatformIO firmware build (`pio run`). | `pc_app/test_vci_ota.py` | `TASK-005`, `TASK-007` | `FR-002`..`FR-013`, `NFR-006`, `NFR-007` |

---

## 8. Open Design Questions / Assumptions

- None. All architectural dimensions (interface/protocol, partition layout, flash-stall safety, rollback confirmation, and PC host integration) have been resolved and aligned with `01-requirements.md`.
