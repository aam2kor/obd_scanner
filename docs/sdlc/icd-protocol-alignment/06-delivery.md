# Delivery & Release Package: Host–VCI ICD v1.1 Wire-Protocol Alignment (`icd-protocol-alignment`)

- **Feature Slug**: `icd-protocol-alignment`
- **Owner**: `delivery-manager`
- **Status**: `Approved`
- **Verdict**: `Go`
- **Last Updated**: `2026-12-02`
- **Target Branch / Commit**: `main` / `52e23fb` (`52e23fb67fb7264d78e022b52129ec622096de7c`)

---

## 1. Phase Gate Audit

| Phase | Artifact | Owner | Status | Blocking Issues |
| :--- | :--- | :--- | :---: | :---: |
| Requirements | [01-requirements.md](./01-requirements.md) | `requirements-engineer` | `Approved` | 0 |
| Design | [02-design.md](./02-design.md) | `sw-designer` | `Approved` | 0 |
| Implementation | [03-implementation.md](./03-implementation.md) | `sw-implementer` | `In Review` (10/10 tasks Done; CR-001–CR-005 resolved) | 0 |
| Code Review | [04-code-review.md](./04-code-review.md) | `sw-code-reviewer` | `Approved` (Round 2) | 0 |
| Verification | [05-test-report.md](./05-test-report.md) | `sw-tester` | `Approved` (`Passed`, 78/78 checks across 7 suites) | 0 |

### Workspace & Release Hygiene Audit
- **Branch State**: `main` at `44c606e`, up to date with `origin/main`.
- **Scope Verification**: 25 modified files (`src/`, `pc_app/`, `tests/`, `backlog.md`) and 8 untracked files (`tests/test_can_filter_host.c`, `tests/test_icd_v1_1_conformance.py`, and `docs/sdlc/icd-protocol-alignment/01-requirements.md` through `06-delivery.md`) — 33 files total, all strictly scoped to `icd-protocol-alignment` and the `backlog.md` roadmap transition (`icd-protocol-alignment` → `Done`, `isotp-uds-complete` → `Next`).
- **Hygiene Check**: Zero stray debug files, zero compiled host test binaries left in the repository (host C test binary was built in `/tmp/test_can_filter_host`), zero temporary artifacts, zero unintended edits, and zero secrets/credentials.
- **Release Docs**: Repository does not maintain a root `CHANGELOG.md`; release notes (including the breaking wire-protocol cutover) are captured in Section 3 below, and `backlog.md` marks Feature 2 (`icd-protocol-alignment`) `Done` and advances Feature 3 (`isotp-uds-complete`) to `Next`.

---

## 2. End-to-End Traceability Summary

| Req ID | Priority | Design Component(s) | Test Case(s) | Verified |
| :--- | :---: | :--- | :--- | :---: |
| `FR-001` | `Must` | `COMP-001` (`vci_config.h`, `dpdu_protocol.h`), `COMP-002` (`dpdu_protocol.c`, `main.c`), `COMP-004` (`isotp`), `COMP-005` (`ota_manager`) | `TC-001`–`TC-004` | `Yes` |
| `FR-002` | `Must` | `COMP-001`, `COMP-002` (`MOD_GET_VERSION 0x01`) | `TC-005`, `TC-006` | `Yes` |
| `FR-003` | `Must` | `COMP-001`, `COMP-002`, `COMP-003` (`MOD_IOCTL 0x02`, `0xF001`–`0xF005`) | `TC-007`, `TC-008` | `Yes` |
| `FR-004` | `Must` | `COMP-001`, `COMP-002` (`GET_STATUS 0x05`) | `TC-009`, `TC-010` | `Yes` |
| `FR-005` | `Must` | `COMP-001`, `COMP-002`, `COMP-003` (`CLL_CREATE`/`CONNECT`/`DISCONNECT`/`DESTROY` `0x10`–`0x13`) | `TC-011`, `TC-012` | `Yes` |
| `FR-006` | `Must` | `COMP-001`, `COMP-002` (`SET_COM_PARAM 0x20` / `GET_COM_PARAM 0x22`, `0xF0xx` telemetry) | `TC-013`, `TC-014` | `Yes` |
| `FR-007` | `Must` | `COMP-001`, `COMP-002`, `COMP-003` (`SET_FILTER 0x21`, `can_filter.c` slots `0..15`) | `TC-015`, `TC-016` | `Yes` |
| `FR-008` | `Must` | `COMP-001`, `COMP-002`, `COMP-004` (`START_COM_PRIMITIVE 0x30`, `CANCEL_COM_PRIMITIVE 0x31`) | `TC-017`, `TC-018` | `Yes` |
| `FR-009` | `Must` | `COMP-001`, `COMP-002`, `COMP-004` (`0x81`, `0x82`, `0x83` + `CR-001` 32-bit `FF_DL` `0x0005`) | `TC-019` | `Yes` |
| `FR-010` | `Must` | `COMP-001`, `COMP-005` (Transitional FOTA `0x70`–`0x73`, `1024 B` cap, 96 B verify) | `TC-020`, `TC-021` | `Yes` |
| `FR-011` | `Must` | `COMP-001`, `COMP-002` (Deferred `0x01 PDU_ERR_FCT_NOT_SUPPORTED` rejections) | `TC-022` | `Yes` |
| `FR-012` | `Must` | `COMP-006.1` (`dpdu_client.py`), `COMP-006.2` (`pc_app/`), `COMP-006.3` (`tests/`) | `TC-023` | `Yes` |
| `NFR-001` | `Must` | `COMP-002`, `COMP-005` (Sync `0x80` ACK latency `<= 20 ms`) | `TC-024` (UART0 avg `4.40 ms` / max `4.69 ms`; CAN DLL max `6.25 ms`) | `Yes` |
| `NFR-002` | `Must` | `COMP-001`–`COMP-006` (100% byte-level ICD v1.1 conformance) | `TC-001`–`TC-023`, `04-code-review.md` | `Yes` |
| `NFR-003` | `Must` | `COMP-001`–`COMP-005` (`4,104 B` max payload, zero heap in hot paths) | `TC-025` (`test_4104b_max_payload_roundtrip` + 0 `malloc`/`free` in `src/`) | `Yes` |
| `NFR-004` | `Must` | `COMP-002`, `COMP-003` (Safe POR boot `PHYSICAL_CAN` + `OFFLINE_STANDBY`) | `TC-005`, `TC-026` | `Yes` |
| `NFR-005` | `Should` | `COMP-001`, `COMP-006.1` (Single-source named constants, zero magic numbers) | `TC-026`, `04-code-review.md` | `Yes` |

---

## 3. Release Notes / Changelog Entry

```markdown
### BREAKING CHANGES — Host–VCI Binary ICD v1.1 Wire-Protocol Cutover
- **Clean-Break Wire Protocol Migration (`HOST_VCI_ICD_v1.1.md`, FW `v2.1.0`)**: Completely replaces the legacy pre-ICD binary protocol (`0x01`–`0x13` prior opcodes, legacy ComParam IDs, and legacy `0x80`/`0x82`/`0x83` status/error codes) with the locked **Host–VCI Binary ICD v1.1**. Legacy host clients are no longer compatible; firmware and PC host tooling (`pc_app/`) must be upgraded together.
- **Mandatory `Echo_Msg_Type` in `0x80 CMD_ACK_NACK` (`SYS-032`)**: Every synchronous `0x80` ACK/NACK now carries `Echo_Msg_Type (1B)` as `Payload[0]` followed by `0..64 B` of return data, using ICD v1.1 header `Status` codes (`0x00`–`0x08`), centralized via `dpdu_emit_cmd_ack()`.
- **Universal Bit-31 `IDE` Encoding & `4,104 B` Max Payload**: Bit 31 (`0x80000000`) is enforced as the `IDE` flag across `SET_FILTER (0x21)`, `START_COM_PRIMITIVE (0x30)`, `PDU_IT_RESULT (0x81)`, and `CP_Can*Id` ComParams, with explicit `bool is_extd` propagation through `can_filter` and `isotp` (including ISO 15765-2:2016 32-bit `FF_DL` overflow detection `0x0005 CAN_RX_OVFLW_DL`). Max packet payload expanded to `4,104 B` (`9 B` header + `4,095 B` N-PDU).
- **Safe Production Boot Default (`PHYSICAL_CAN`)**: The VCI now boots in `VCI_BUS_MODE_PHYSICAL_CAN` (`OFFLINE_STANDBY`) instead of loopback; HIL/simulator workflows explicitly switch to loopback via vendor `MOD_IOCTL 0xF005` (`SET_BUS_MODE`) while zero CLLs are online.

### Added / Changed
- **Module & Status Commands (`0x01`, `0x02`, `0x05`)**: Implemented 40-byte `MOD_GET_VERSION (0x01)` (`Vendor="OpenVCI\0"`, 12-char SN, HW `1.0.0`, FW `2.1.0`, `BD_ADDR`, 6-byte `Controller_UID`), `MOD_IOCTL (0x02)` (`0x0001 ReadVBATT`, `0x0002 GetCableID`, retained vendor `0xF001`–`0xF004`, and new `0xF005 SetBusMode`), and 7-byte `GET_STATUS (0x05)`.
- **Explicit 4-Command CLL Lifecycle (`0x10`–`0x13`)**: Implemented `CLL_CREATE (0x10)`, `CLL_CONNECT (0x11)`, `CLL_DISCONNECT (0x12)`, and `CLL_DESTROY (0x13)` with a 3-state FSM (`UNCREATED`/`OFFLINE`/`ONLINE` + derived `COMM_STARTED`), baudrate locking, and automatic per-CLL filter cleanup.
- **ICD ComParams (`0x20`/`0x22`) & Direct-Slot `SET_FILTER (0x21)`**: Aligned all 27 CAN/All ComParams (`0x0001`–`0x0034`) with validate-and-store support for deferred CAN/UDS/TesterPresent parameters, retained read-only `0xF001`–`0xF00A` / `0xF011`–`0xF01A` wireless telemetry, and refactored `SET_FILTER (0x21)` to direct slot `0..15` addressing with `Mask_ID` Bit-31 `IDE` enforcement and per-CLL ownership.
- **ComPrimitive (`0x30`/`0x31`) & Async Events (`0x81`–`0x83`)**: Added leading `Prim_Type (1B)` (`1=Send`, `2=SendRecv`), `NumSend = 0` Infinite cyclic TX, `COP_ID = 0xFF` cancel-all, 4-slot queue overrun (`0x04`), and full ICD v1.1 16-bit `0x82` status (`0x8000`–`0x8013`) and `0x83` error/subcode (`0x9001`–`0x9003` / `0x0000`–`0x000C`) mappings.
- **Transitional FOTA Wire Alignment (`0x70`–`0x73`)**: Migrated wireless BT Classic & BLE FOTA to `FOTA_BEGIN (0x70)` (`[Size(4B)|SVN(2B)]`), `FOTA_DATA (0x71)` (unified `1024 B` chunk cap), `FOTA_VERIFY (0x72)` (`[ECDSA_Sig(64B)|SHA256(32B)]` with constant-time SHA-256 verification and Feature 6 ECDSA seam), and `FOTA_ABORT (0x73)`.
- **Deferred Feature Rejection (`0x01`)**: `AUTH_START (0x03)`, `AUTH_CHECK (0x04)`, K-Line protocols (`0x03`/`0x04`), K-Line IOCTLs (`0x0003`/`0x0004`), and K-Line ComParams (`0x0040`–`0x004B`) deterministically return `0x01 PDU_ERR_FCT_NOT_SUPPORTED`.
- **PC Host Clients & Verification Suites**: Migrated `pc_app/` and `tests/` to ICD v1.1 exclusively, and added `tests/test_can_filter_host.c` (host C unit tests) and `tests/test_icd_v1_1_conformance.py` (12-group live conformance suite).
```

---

## 4. Rollout & Rollback Plan

### Rollout Steps
1. **Firmware Build & Hardware Deployment (Already Completed)**: Production firmware (`938,912 B`, FW `v2.1.0`, RAM `26.9%`, Flash `46.2%`) was built cleanly with 0 errors/0 warnings, flashed onto the physical ESP32-D0WD-V3 board (`A4F00F7787CC`), and verified end-to-end across USB-UART0 (`12/12` ICD conformance + `28/28` CAN DLL), BT Classic SPP (`1/1` diagnostic + live `48.30 s` FOTA), and BLE GATT NUS (`8/8` diagnostic + live `64.90 s` FOTA).
2. **Coordinated Host & Device Upgrade (Breaking Protocol Cutover)**:
   - Flash target VCI units via USB-UART0 (`.venv/bin/platformio run -t upload`) when upgrading from legacy pre-ICD firmware (`44c606e`), or via wireless ICD v1.1 FOTA (`pc_app/vci_fw_update.py`) on units already running `v2.1.0+`.
   - Deploy matching ICD v1.1 Host Application / `pc_app/` clients simultaneously — legacy clients cannot communicate with `v2.1.0` firmware.
3. **Config / Migrations**: None required (stateless; no NVS schema changes). Note that HIL/loopback scripts must invoke `MOD_IOCTL 0xF005` (`mode=0`) before `CLL_CONNECT (0x11)` due to the safe `PHYSICAL_CAN` POR boot default.
4. **Post-Deploy Smoke Check**:
   - Run `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u tests/test_icd_v1_1_conformance.py` (USB-UART0).
   - Run `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u pc_app/obd_scanner_app.py --verify-ble` and `--verify-bt-classic`.
   - On transceiver-equipped hardware, verify physical CAN bus communication at 250 kbps and 500 kbps against a bench CAN analyzer or vehicle ECU.

### Rollback Plan
1. **Git Revert**: Run `git revert <release-commit-sha>` on `main` and push `origin/main` (never force-push).
2. **Device Firmware Rollback (Atomic with Host Rollback)**:
   - **Wired USB-UART0 (Recommended)**: Checkout baseline commit `44c606e` (or reverted `main`) and run `.venv/bin/platformio run -t upload` so firmware and `pc_app/` revert atomically to the legacy wire protocol.
   - **Wireless A/B OTA**: While the VCI is running `v2.1.0`, stage the `44c606e` `.bin` using the ICD v1.1 `pc_app/vci_fw_update.py`; after the VCI reboots into `44c606e`, switch `pc_app/` back to `44c606e`.
3. **Data / Config Rollback**: Stateless — no NVS or persistent storage rollback required. (If Linux BlueZ holds a stale BR/EDR link key after flashing, re-pair with `bluetoothctl remove` → `pair` → `trust`.)

---

## 5. Residual Risks & Follow-Ups

- **Physical Vehicle / Bench CAN Transceiver Verification**: `NFR-004` POR Standby (`PHYSICAL_CAN`, `OFFLINE_STANDBY`), 250/500 kbps TWAI startup, and physical-mode rejection of simulator IOCTLs (`0xF002`–`0xF004`) were verified on live ESP32 hardware, while full ISO-TP traffic ran in `SIM_LOOPBACK` (`0xF005`). End-to-end physical CAN bus traffic against an external CAN analyzer or vehicle ECU at 250/500 kbps remains a bench/vehicle smoke check.
- **Host Linux CH341 USB-Serial RTS Reset Quirk**: Pulsing `/dev/ttyUSB0` RTS on this Linux host occasionally causes the host CH341 USB-serial bridge to repeat its last 32-byte bulk-IN packet (host driver/bridge quirk, not a firmware defect).
- **Linux BlueZ BR/EDR Pairing Cache**: After flashing or NVS changes, Linux BlueZ may require removing and re-pairing the VCI (`bluetoothctl remove` → `pair` → `trust`) to clear stale BR/EDR link keys.
- **Legacy Standalone Benchmark Script**: `pc_app/vci_perf_benchmark.py` (outside `COMP-006.2` scope) still compiles cleanly via `py_compile`, though its runtime calls were not migrated to ICD v1.1.
- **Next Backlog Feature**: Feature 3 (`isotp-uds-complete`) is now marked `Next` in `backlog.md` (8-channel MF RX pool, Extended `N_TA` & Mixed `N_AE` addressing, `FC.WAIT` / `CP_WftMax`, and protocol-aware OBD-II/UDS whitelists).

---

## 6. Git Delivery Plan

- **Branch**: `main` (per repository `AGENTS.md` Git Workflow policy)
- **Commit Message**:
  ```text
  feat(icd-protocol-alignment)!: align firmware, PC clients, and tests to Host-VCI Binary ICD v1.1

  BREAKING CHANGE: Replaces the legacy pre-ICD binary wire protocol with
  Host-VCI Binary ICD v1.1 (FW v2.1.0), including mandatory Echo_Msg_Type
  in all 0x80 ACKs, universal Bit-31 IDE CAN IDs, explicit 0x10-0x13 CLL
  lifecycle, remapped ComParams/filters/ComPrimitives/events, safe
  PHYSICAL_CAN POR boot with vendor IOCTL 0xF005, and 0x70-0x73 FOTA.
  ```
- **Files to Stage (33 Explicit Paths)**:
  - `src/vci_config.h`
  - `src/can_filter.h`
  - `src/can_filter.c`
  - `src/can_hal.h`
  - `src/can_hal.c`
  - `src/isotp.h`
  - `src/isotp.c`
  - `src/dpdu_protocol.h`
  - `src/dpdu_protocol.c`
  - `src/ota_manager.h`
  - `src/ota_manager.c`
  - `src/main.c`
  - `pc_app/dpdu_client.py`
  - `pc_app/bt_classic_client.py`
  - `pc_app/obd_scanner_app.py`
  - `pc_app/vci_ota.py`
  - `pc_app/test_vci_ota.py`
  - `tests/test_can_filter_host.c`
  - `tests/test_icd_v1_1_conformance.py`
  - `tests/test_can_dll_hardening.py`
  - `tests/test_bt_ota_system.py`
  - `tests/test_bt_classic_system.py`
  - `tests/benchmark_bt_classic_vs_ble.py`
  - `tests/test_phase1_ble.py`
  - `tests/test_phase2_ble.py`
  - `tests/test_phase4_system.py`
  - `backlog.md`
  - `docs/sdlc/icd-protocol-alignment/01-requirements.md`
  - `docs/sdlc/icd-protocol-alignment/02-design.md`
  - `docs/sdlc/icd-protocol-alignment/03-implementation.md`
  - `docs/sdlc/icd-protocol-alignment/04-code-review.md`
  - `docs/sdlc/icd-protocol-alignment/05-test-report.md`
  - `docs/sdlc/icd-protocol-alignment/06-delivery.md`
- **Remote Actions Requested** *(pending explicit user confirmation)*:
  1. Stage the 33 explicit files above and create the release commit on `main`.
  2. Update `docs/sdlc/icd-protocol-alignment/06-delivery.md` with the final commit SHA and `Status: Approved`, commit with `docs(icd-protocol-alignment): record delivery commit SHA in 06-delivery.md`, and run `git push origin main` (per `AGENTS.md`).
