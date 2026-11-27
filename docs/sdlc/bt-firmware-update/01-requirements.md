# Requirements Specification: VCI Firmware Update over Bluetooth

- **Feature Slug**: `bt-firmware-update`
- **Owner**: `requirements-engineer`
- **Status**: `Approved`
- **Version**: `1.0`
- **Last Updated**: `2026-11-27`

---

## 1. Problem Statement & Goals

### Problem
Currently, updating the ESP32-OBD-VCI firmware requires a physical USB-UART serial connection (`/dev/ttyUSB0`) and flashing a single monolithic `factory` partition. Once the VCI is installed in a vehicle or enclosure, wired updates are inconvenient and error-prone, and an interrupted flash leaves no fallback firmware. Users need a safe, reliable, wireless firmware update mechanism over Bluetooth that preserves existing diagnostic functionality and protects the device against bricking.

### Goals & Success Criteria
- Enable end-to-end wireless firmware updates of the ESP32-OBD-VCI over both Bluetooth Classic (SPP) and Bluetooth LE (NUS) from a PC host.
- Guarantee zero-brick recovery via dual-slot (A/B) firmware storage and automatic rollback if a newly flashed image fails to boot or fails its autonomous startup self-check.
- Complete a 900 KB–1.5 MB firmware update in under 60 seconds over Bluetooth Classic SPP and under 5 minutes over Bluetooth LE NUS.
- Provide both an integrated experience inside `pc_app/obd_scanner_app.py` (CLI flag + interactive menu) and a standalone CLI updater in `pc_app/` with live progress and post-reboot version verification.

---

## 2. Scope

### In-Scope
- Dual-slot (A/B) firmware partition capability on the 4 MB SPI Flash supporting safe updates and automatic rollback, while preserving NVS data (such as Bluetooth bonds).
- Firmware update protocol support over the existing encrypted Bluetooth Classic (SPP) and Bluetooth LE (NUS) transports (BT Classic preferred, BLE fallback).
- Pre-update safety interlock rejecting updates while any OBD-II ComLogicalLink (CLL) diagnostic session is active.
- Chunked firmware image transfer with flow control, sequence validation, and full-image SHA-256 + target firmware header verification.
- Support for upgrading, downgrading, and re-flashing the same firmware version.
- Controlled reboot into the new firmware, autonomous boot self-check, permanent confirmation on pass, and automatic rollback to the prior working image on failure.
- Clean abort and restart-from-zero recovery on explicit host abort, Bluetooth disconnect, inactivity timeout, or power loss mid-transfer.
- Distinct VCI status LED pattern during firmware update and verification.
- PC Host firmware update support in `pc_app/obd_scanner_app.py` (CLI flag and interactive menu) and a standalone CLI script in `pc_app/`, including live progress reporting (percentage, KB/s, ETA) and post-reboot reconnection + version verification.

### Out-of-Scope
- Cryptographic code signing (e.g., ECDSA/RSA public-key signature verification or hardware Secure Boot eFuse burning).
- Battery voltage (`VBATT`) minimum-threshold safety interlock (omitted while `VBATT` is a nominal constant).
- Resumable mid-transfer checkpointing across disconnects or power cycles.
- Firmware updates over USB-UART0 via this Bluetooth update protocol (USB continues to use standard serial flashing).
- Mobile (Android/iOS) updater applications or cloud-hosted firmware distribution/auto-check servers.
- Updating the bootloader or partition table over Bluetooth.

---

## 3. Actors / Personas

| Actor | Description | Primary Goal |
| :--- | :--- | :--- |
| **Vehicle Technician / End User** | Operates `pc_app/obd_scanner_app.py` interactively to diagnose vehicles and maintain the VCI. | Update VCI firmware wirelessly without unplugging the device from the vehicle or opening an enclosure, with clear progress and confirmation. |
| **Firmware / QA Engineer** | Uses the standalone CLI tool or CLI flags in `pc_app/` during development, CI/hardware testing, or field recovery. | Rapidly flash new, identical, or older firmware builds over Bluetooth (including downgrades) with scriptable exit codes and automated post-reboot verification. |
| **ESP32-OBD-VCI Device** | Embedded dual-core ESP32 diagnostic interface connected to vehicle CAN and Bluetooth host. | Safely receive, verify, store, and boot firmware updates without compromising active vehicle diagnostics or bricking the device. |

---

## 4. User / System Flow

```mermaid
flowchart TD
    A["Host selects firmware .bin & connects (BT Classic first, BLE fallback)"] --> B["Host queries current version & sends Update Begin (size, SHA-256)"]
    B --> C{"VCI Pre-checks: Encrypted? No active CLL? Fits slot?"}
    C -- "No" --> D["VCI rejects with error; stays in normal mode"]
    C -- "Yes" --> E["VCI enters Update Mode (distinct LED pattern) & ACKs"]
    E --> F["Host streams ordered firmware chunks; displays %, KB/s, ETA"]
    F --> G{"Link drop / timeout / abort?"}
    G -- "Yes" --> H["VCI aborts cleanly; active slot unchanged; restart from byte 0"]
    G -- "No, all chunks sent" --> I["Host sends Update Commit"]
    I --> J{"VCI verifies full SHA-256 & valid ESP32 app header?"}
    J -- "No" --> K["VCI rejects & discards inactive slot; stays on current FW"]
    J -- "Yes" --> L["VCI marks new slot pending, ACKs host, and reboots"]
    L --> M{"New FW boots & passes autonomous self-check?"}
    M -- "No" --> N["Bootloader auto-rolls back to previous working slot"]
    M -- "Yes" --> O["VCI confirms new FW permanently"]
    O --> P["Host reconnects over BT & verifies version via PDUGetVersion"]
```

---

## 5. Functional Requirements

### FR-001: Dual-Mode Bluetooth Transport Support
- **Priority**: `Must`
- **Statement**: The system SHALL support firmware update sessions over both Bluetooth Classic (SPP) and Bluetooth LE (NUS), with the PC host attempting Bluetooth Classic first and automatically falling back to Bluetooth LE when Bluetooth Classic is unavailable.
- **Acceptance Criteria**:
  - **AC-001.1**: **Given** the VCI is discoverable over both Bluetooth Classic and BLE and no transport override is specified, **When** the host starts a firmware update, **Then** the host connects over Bluetooth Classic SPP and completes the update.
  - **AC-001.2**: **Given** Bluetooth Classic is unavailable or disabled on the host (or BLE is explicitly selected), **When** the host starts a firmware update, **Then** the host connects over Bluetooth LE NUS and completes the update.

### FR-002: Firmware Update Session Initiation & Metadata Validation
- **Priority**: `Must`
- **Statement**: WHEN the host sends a firmware update initiation request containing the image size and expected full-image SHA-256 digest, the VCI SHALL validate that the Bluetooth link is encrypted, no update session is already active, and the declared image size is non-zero and fits within the inactive application slot, and SHALL respond synchronously with either acceptance (including maximum chunk size) or a specific rejection status.
- **Acceptance Criteria**:
  - **AC-002.1**: **Given** an encrypted Bluetooth link, no active CLLs, and a valid image size fitting within the inactive slot, **When** the host sends the initiation request, **Then** the VCI prepares the inactive slot, enters Update Mode, and returns a synchronous success acknowledgment.
  - **AC-002.2**: **Given** a declared image size of `0` bytes or exceeding the inactive application slot capacity, **When** the host sends the initiation request, **Then** the VCI rejects the request with a size-invalid error and does not modify flash.
  - **AC-002.3**: **Given** a firmware update session is already in progress, **When** a duplicate initiation request arrives, **Then** the VCI rejects the duplicate request with a busy/invalid-state error without corrupting the active session.

### FR-003: Active Diagnostic Session Safety Interlock
- **Priority**: `Must`
- **Statement**: IF one or more ComLogicalLinks (CLLs) are currently online when a firmware update initiation request is received, THEN the VCI SHALL reject the request with an active-session error without disrupting the active diagnostic sessions. WHILE a firmware update session is in progress, the VCI SHALL reject any diagnostic CLL connect or ComPrimitive execution commands.
- **Acceptance Criteria**:
  - **AC-003.1**: **Given** at least one CLL is online, **When** the host sends a firmware update initiation request, **Then** the VCI rejects the request with an active-session error and all online CLLs remain intact.
  - **AC-003.2**: **Given** the host disconnects all online CLLs, **When** the host retries the firmware update initiation request, **Then** the VCI accepts the request and enters Update Mode.
  - **AC-003.3**: **Given** the VCI is in Update Mode, **When** a diagnostic `CLL_Connect` or `StartComPrimitive` command is received, **Then** the VCI rejects it with a busy/update-in-progress error.

### FR-004: Chunked Firmware Transfer & Flow Control
- **Priority**: `Must`
- **Statement**: WHILE a firmware update session is active, WHEN the VCI receives a framed firmware data chunk with its expected byte offset (or sequence number), the VCI SHALL write the chunk to the inactive application slot, update the running SHA-256 computation, and send a synchronous acknowledgment (or error) to pace the host transfer.
- **Acceptance Criteria**:
  - **AC-004.1**: **Given** an active update session, **When** the host sends consecutive valid chunks from offset `0` through the declared image size, **Then** the VCI writes all bytes accurately to the inactive slot and acknowledges each chunk.
  - **AC-004.2**: **Given** an active update session, **When** a chunk arrives with an unexpected offset/sequence number or fails wire CRC validation, **Then** the VCI does not corrupt the written stream and returns an error response indicating the failure.
  - **AC-004.3**: **Given** an active update session, **When** a chunk would write past the declared total image size, **Then** the VCI rejects the chunk with an out-of-bounds error and aborts or halts further writes.

### FR-005: Full-Image Integrity & Firmware Header Verification
- **Priority**: `Must`
- **Statement**: WHEN the host sends the firmware update commit/finalize command after transferring all bytes, the VCI SHALL verify that the received byte count matches the declared size, the written image has a valid target ESP32 application header, and the computed SHA-256 digest matches the expected digest provided at initiation.
- **Acceptance Criteria**:
  - **AC-005.1**: **Given** all bytes of a valid firmware image have been transferred with a matching SHA-256 digest, **When** the host sends the commit command, **Then** verification succeeds.
  - **AC-005.2**: **Given** a transferred image with at least 1 corrupted byte (mismatching SHA-256 digest) or an invalid ESP32 firmware header, **When** the host sends the commit command, **Then** the VCI rejects the commit with a verification-failed error, does NOT change the active boot slot, and returns to normal idle mode.
  - **AC-005.3**: **Given** fewer bytes were transferred than declared at initiation, **When** the host sends the commit command, **Then** the VCI rejects the commit with an incomplete-image error and does NOT change the active boot slot.

### FR-006: Same-Version Re-Flashing & Downgrade Support
- **Priority**: `Must`
- **Statement**: The system SHALL allow flashing firmware images whose version is identical to or older than the currently running firmware version, provided all integrity and image-validity checks pass.
- **Acceptance Criteria**:
  - **AC-006.1**: **Given** the VCI is running version `X`, **When** the host flashes a valid image of version `X` (same version), **Then** the VCI accepts, verifies, activates, and boots the newly flashed image in the alternate slot.
  - **AC-006.2**: **Given** the VCI is running version `X`, **When** the host flashes a valid image of version `Y < X` (downgrade), **Then** the VCI accepts, verifies, activates, and boots version `Y`.

### FR-007: Atomic Activation & Controlled Reboot
- **Priority**: `Must`
- **Statement**: WHEN full-image integrity and header verification succeed during commit, the VCI SHALL mark the inactive application slot as the pending boot partition, transmit a final success acknowledgment to the host, allow the acknowledgment to flush over Bluetooth, and execute a controlled device reboot.
- **Acceptance Criteria**:
  - **AC-007.1**: **Given** a valid firmware image passes commit verification, **When** the VCI activates the new slot, **Then** the host receives the final commit ACK before the Bluetooth link closes, and the VCI reboots into the newly written slot within 5 seconds.

### FR-008: Autonomous Boot Self-Check & Automatic Rollback
- **Priority**: `Must`
- **Statement**: WHEN the VCI boots into a pending (unconfirmed) firmware image, the VCI SHALL execute an autonomous startup self-check verifying core system initialization and Bluetooth stack readiness; on pass, the VCI SHALL permanently confirm the new image. IF the new firmware crashes, hangs, or fails the self-check prior to confirmation, THEN the VCI SHALL automatically roll back to the previous confirmed working firmware slot on the next reboot.
- **Acceptance Criteria**:
  - **AC-008.1**: **Given** a valid new firmware image was activated, **When** the VCI reboots and completes core and Bluetooth initialization, **Then** the VCI confirms the new image permanently and subsequent reboots continue running the new image.
  - **AC-008.2**: **Given** a flashed firmware image that passes header/SHA-256 checks but faults or fails to initialize before self-check confirmation, **When** the device resets (via crash/watchdog/power cycle), **Then** the bootloader automatically boots the previous confirmed working firmware slot and Bluetooth diagnostics remain operational.

### FR-009: Mid-Transfer Abort, Link-Drop & Power-Loss Recovery
- **Priority**: `Must`
- **Statement**: WHEN the host sends an explicit abort command, OR IF the Bluetooth connection drops, a chunk inactivity timeout elapses, or power is lost mid-transfer, THEN the VCI SHALL cleanly terminate the update session, leave the currently active firmware slot unmodified and bootable, and require any subsequent update attempt to restart from byte `0`.
- **Acceptance Criteria**:
  - **AC-009.1**: **Given** an active update session at ~50% completion, **When** the host sends an abort command, **Then** the VCI acknowledges the abort, exits Update Mode, restores normal LED indication, and remains on the existing firmware.
  - **AC-009.2**: **Given** an active update session at ~50% completion, **When** the Bluetooth link disconnects unexpectedly or power is cycled, **Then** the VCI exits Update Mode (or reboots cleanly into the existing firmware on power-up), and a subsequent update session starting from byte `0` succeeds.
  - **AC-009.3**: **Given** an active update session where the host stops sending chunks for longer than the inactivity timeout (e.g., 15 seconds), **When** the timeout expires, **Then** the VCI automatically aborts the update session and returns to normal idle mode.

### FR-010: VCI Status LED Indication During Update
- **Priority**: `Must`
- **Statement**: WHILE the VCI is in Update Mode (receiving chunks or verifying the firmware image), the VCI SHALL drive the status LED (`GPIO 2`) with a distinct blink pattern clearly distinguishable from normal idle, connected, and fault states.
- **Acceptance Criteria**:
  - **AC-010.1**: **Given** the VCI transitions into Update Mode, **When** chunks are being received and verified, **Then** the status LED displays the dedicated update blink pattern until Update Mode exits (via reboot, abort, or error).

### FR-011: PC Host Integrated & Standalone Updater Interfaces
- **Priority**: `Must`
- **Statement**: The PC host software SHALL provide firmware update functionality through BOTH: (a) a CLI flag and an interactive menu option in `pc_app/obd_scanner_app.py`, AND (b) a standalone CLI script in `pc_app/`. Both interfaces SHALL validate the local firmware file (existence, readability, non-zero size) before initiating Bluetooth transfer and support transport selection (auto BT Classic-first with BLE fallback, or explicit BT Classic / BLE).
- **Acceptance Criteria**:
  - **AC-011.1**: **Given** a valid `.bin` file path, **When** a user runs `pc_app/obd_scanner_app.py` with the firmware update CLI flag or selects the firmware update option from its interactive menu, **Then** the tool executes the full Bluetooth update workflow.
  - **AC-011.2**: **Given** a valid `.bin` file path, **When** a user runs the standalone CLI script in `pc_app/`, **Then** the tool executes the full Bluetooth update workflow and exits with code `0` on verified success or non-zero on failure.
  - **AC-011.3**: **Given** a missing, unreadable, or empty file path, **When** the user invokes either updater interface, **Then** the tool reports a clear error immediately and exits non-zero without initiating a Bluetooth update session.

### FR-012: Live Transfer Progress & Post-Reboot Version Verification
- **Priority**: `Must`
- **Statement**: WHILE transferring firmware to the VCI, the PC host tools SHALL display live progress including completion percentage, bytes transferred vs. total bytes, transfer rate (KB/s), and estimated time remaining (ETA). WHEN the VCI reboots after commit, the PC host tools SHALL wait for reboot, reconnect over Bluetooth, query the VCI firmware version via `PDUGetVersion`, and display the pre-update vs. post-update firmware version and final verification outcome.
- **Acceptance Criteria**:
  - **AC-012.1**: **Given** an active firmware transfer on either PC host interface, **When** chunks are being transmitted, **Then** the terminal updates live progress showing `%`, transferred/total KB, `KB/s`, and `ETA`.
  - **AC-012.2**: **Given** a completed commit and VCI reboot, **When** the host reconnects over Bluetooth within the post-reboot timeout (e.g., 30 seconds), **Then** the host queries `PDUGetVersion`, prints the running firmware version, and reports update success.
  - **AC-012.3**: **Given** the VCI fails to reconnect within the post-reboot timeout after commit, **When** the timeout expires, **Then** the host reports a post-reboot verification failure and exits with a non-zero exit code.

### FR-013: Pre-Update Version Reporting
- **Priority**: `Should`
- **Statement**: WHEN initiating a firmware update from the PC host tools, the host SHALL query and display the VCI's currently running firmware version (`PDUGetVersion`) prior to starting the transfer so the operator can observe the version transition (upgrade, downgrade, or same-version re-flash).
- **Acceptance Criteria**:
  - **AC-013.1**: **Given** the host connects to the VCI to perform an update, **When** the update workflow begins, **Then** the host displays the current VCI firmware version before sending the update initiation request.

---

## 6. Non-Functional Requirements

| ID | Category | Priority | Requirement (Measurable) | Verification Method |
| :--- | :--- | :--- | :--- | :--- |
| `NFR-001` | Performance (BT Classic) | `Must` | End-to-end update time (initiate + transfer + flash write + SHA-256 verify + commit) for a 900 KB–1.5 MB firmware image over Bluetooth Classic SPP SHALL be `< 60 seconds` under nominal RF conditions. | Hardware benchmark test |
| `NFR-002` | Performance (BLE) | `Must` | End-to-end update time for a 900 KB–1.5 MB firmware image over Bluetooth LE NUS SHALL be `< 300 seconds` (5 minutes) under nominal RF conditions. | Hardware benchmark test |
| `NFR-003` | Reliability (Zero-Brick) | `Must` | Any mid-transfer interruption (Bluetooth disconnect, host crash, or power loss at any point prior to commit) or unbootable flashed image SHALL result in `0%` device bricking; the VCI SHALL remain bootable into the previously confirmed working firmware. | Fault-injection & power-loss hardware test |
| `NFR-004` | Storage & Data Preservation | `Must` | The 4 MB SPI Flash partition layout SHALL provide two OTA application slots each `>= 1.5 MB` (sufficient for current ~900 KB dual-mode BT firmware plus growth headroom) while preserving NVS data (including stored Bluetooth bonds) across firmware updates. | Partition table inspection & post-update bond-retention test |
| `NFR-005` | Security & Integrity | `Must` | Firmware update operations SHALL require an encrypted Bluetooth link (BT Classic Security Mode 4 Level 2 or BLE Security Mode 1 Level 2+); full-image SHA-256 verification SHALL detect `100%` of bit-level corruption before activating any image. | Security & negative corruption test |
| `NFR-006` | Compatibility | `Must` | All existing ISO 22900-2:2022 App-Device IF diagnostic commands (`0x01`–`0x08`), events (`0x80`–`0x83`), `0xAA55` framing with CRC-16/CCITT, and USB-UART0 functionality SHALL remain `100%` backward-compatible when not in Update Mode. | Existing regression test suite |
| `NFR-007` | Usability & Automation | `Must` | PC host progress output SHALL refresh at least once every `1.0 second` during transfer, and CLI invocations SHALL return exit code `0` on verified success and non-zero on any error. | CLI integration test |

---

## 7. Constraints, Assumptions & Dependencies

### Constraints
- **Target Hardware**: ESP32-D0WD-V3 (ESP32-WROOM-32) with **4 MB SPI Flash** (`DIO` @ 40 MHz), 320 KB DRAM, Dual-Core (`PRO_CPU` Core 0 for Bluetooth/Host I/O, `APP_CPU` Core 1 for real-time CAN/D-PDU).
- **Existing Firmware Stack**: ESP-IDF 6.1.0 via PlatformIO with Bluedroid Dual-Mode Bluetooth (BR/EDR SPP v1.2 + BLE GATT NUS); current firmware binary size is ~896 KB.
- **Existing Wire Protocol**: ISO 22900-2:2022 App-Device IF binary framing (`0xAA55` SOF + 8-byte header + payload + CRC-16/CCITT) shared across Bluetooth Classic SPP, BLE NUS, and USB-UART0.
- **Partition Migration**: Transitioning an existing device from the current single 2 MB `factory` partition (`partitions.csv`) to a dual-slot OTA partition table requires a one-time wired USB-UART flash of the new partition table and OTA-capable firmware.
- **Rollback Mechanism**: Automatic rollback relies on the platform's native OTA boot-confirmation and rollback support.

### Assumptions
- None. All stakeholder decisions have been explicitly confirmed.

### Dependencies
- Host PC running Linux with Python 3, BlueZ D-Bus stack (for BT Classic SPP / BLE), and existing `pc_app/` dependencies (`bleak`, `dbus-fast`, `pyserial`).
- Existing `PDUGetVersion` (`PDU_IOCTL_GET_VERSION`) support on the VCI for pre- and post-update version reporting.

---

## 8. Edge Cases & Risk Register

| Risk / Edge Case | Impact | Expected Handling / Mitigation |
| :--- | :--- | :--- |
| **Flash write stall drops Bluetooth link** | High | SPI flash erase/write operations briefly pause flash cache; chunk sizing, pacing, and Bluetooth Link Supervision Timeout (5.0 s) must prevent false link drops during flash writes. |
| **BT Classic Sniff Mode or BLE Idle Latency activates mid-update** | Medium | Firmware update traffic must notify the Bluetooth activity manager so links stay in Active / low-latency mode throughout the transfer. |
| **Power loss during flash write or reboot** | High | Active running slot is never overwritten during transfer; OTA boot pointer is updated atomically only after full-image SHA-256 and header verification succeed. |
| **Corrupted `.bin` file or wrong target binary (e.g., non-ESP32 file)** | High | VCI validates ESP32 application image header and full-image SHA-256 before activating; host also validates basic file readability/size before transfer. |
| **Active OBD-II diagnostic session when user triggers update** | High | VCI enforces safety interlock (`FR-003`), rejecting update initiation until all CLLs are disconnected so CAN/vehicle traffic is never unexpectedly interrupted. |
| **New firmware boots but Bluetooth fails to start** | High | Autonomous boot self-check (`FR-008`) requires Bluetooth stack initialization to succeed before confirming the image; failure leaves the image unconfirmed so the next reset rolls back automatically. |
| **Bluetooth bond loss after update** | Medium | Partition table preserves `nvs` offset/data across OTA updates (`NFR-004`), allowing seamless post-reboot reconnection without re-pairing. |
| **Transfer stalls or host crashes mid-transfer** | Medium | VCI inactivity timeout (`FR-009`) cleanly aborts the session and returns to normal idle mode; next update starts cleanly from byte `0`. |

---

## 9. Open Questions

- None. All stakeholder questions have been resolved.
