# Delivery & Release Package: CAN Data-Link Layer Hardening (`can-dll-hardening`)

- **Feature Slug**: `can-dll-hardening`
- **Owner**: `delivery-manager`
- **Status**: `Approved`
- **Verdict**: `Go`
- **Last Updated**: `2026-12-02`
- **Target Branch / Commit**: `main` / `8c8ffbd` (`8c8ffbd7897dcf07be7bae880f6d7ebf06eb0a7b`)

---

## 1. Phase Gate Audit

| Phase | Artifact | Owner | Status | Blocking Issues |
| :--- | :--- | :--- | :---: | :---: |
| Requirements | [01-requirements.md](./01-requirements.md) | `requirements-engineer` | `Approved` | 0 |
| Design | [02-design.md](./02-design.md) | `sw-designer` | `Approved` | 0 |
| Implementation | [03-implementation.md](./03-implementation.md) | `sw-implementer` | `In Review` (7/7 tasks Done; CR-001–CR-005 resolved) | 0 |
| Code Review | [04-code-review.md](./04-code-review.md) | `sw-code-reviewer` | `Approved` (Round 2) | 0 |
| Verification | [05-test-report.md](./05-test-report.md) | `sw-tester` | `Approved` (`Passed`, 51/51) | 0 |

### Workspace & Release Hygiene Audit
- **Branch State**: `main` at `da35dfa`, up to date with `origin/main`.
- **Scope Verification**: 12 modified files and 4 untracked feature/backlog files + `docs/sdlc/can-dll-hardening/` — all strictly scoped to `can-dll-hardening` and the session `backlog.md` roadmap update.
- **Hygiene Check**: Zero stray debug files, temporary artifacts, unintended edits, or secrets/credentials found.
- **Release Docs**: Repository does not maintain a root `CHANGELOG.md`; release notes are captured in Section 3 below and `backlog.md` has Feature 1 (`can-dll-hardening`) marked `Done`.

---

## 2. End-to-End Traceability Summary

| Req ID | Priority | Design Component(s) | Test Case(s) | Verified |
| :--- | :---: | :--- | :--- | :---: |
| `FR-001` | `Must` | `COMP-001` (`vci_config.h`), `COMP-003` (`can_hal`), `COMP-005` (`dpdu_protocol`) | `TC-001`–`TC-004` | `Yes` |
| `FR-002` | `Must` | `COMP-003` (`can_hal`), `COMP-005` (`dpdu_protocol`) | `TC-005`–`TC-007` + 5 `_Static_assert`s | `Yes` |
| `FR-003` | `Must` | `COMP-005` (`dpdu_protocol`), `COMP-007` (`dpdu_client.py`) | `TC-008`–`TC-010` | `Yes` |
| `FR-004` | `Must` | `COMP-004` (`isotp`), `COMP-005` (`dpdu_protocol`), `COMP-006` (`ecu_sim`) | `TC-010`–`TC-015` | `Yes` |
| `FR-005` | `Must` | `COMP-002` (`can_filter`), `COMP-003` (`can_hal`) | `TC-016`–`TC-019` | `Yes` |
| `FR-006` | `Must` | `COMP-002` (`can_filter`), `COMP-003` (`can_hal`), `COMP-005` (`dpdu_protocol`), `COMP-007` (`dpdu_client.py`) | `TC-020`–`TC-023` | `Yes` |
| `FR-007` | `Must` | `COMP-003` (`can_hal`), `COMP-005` (`dpdu_protocol`) | `TC-024`, `TC-025` | `Yes` |
| `FR-008` | `Must` | `COMP-001` (`vci_config.h`), `COMP-003` (`can_hal`), `COMP-005` (`dpdu_protocol`) | `TC-025`–`TC-027` | `Yes` |
| `FR-009` | `Must` | `COMP-003` (`can_hal`), `COMP-005` (`dpdu_protocol`), `COMP-006` (`ecu_sim`), `COMP-007` (`dpdu_client.py`) | `TC-011`, `TC-012`, `TC-016`–`TC-019`, `TC-024`, `TC-028` | `Yes` |
| `NFR-001` | `Must` | `COMP-003` (`can_hal_poll` FSM), `COMP-005` (`dpdu_engine_poll_bus`) | `TC-026` (`1015.4 ms`, `1023.4 ms` in `1000..1100 ms`) | `Yes` |
| `NFR-002` | `Must` | `COMP-003` (`can_hal_stop`), `COMP-005` (`dpdu_engine_destruct_all`) | `TC-004`, `TC-027`, `REG-003` (`62.3–63.6 ms <= 100 ms`) | `Yes` |
| `NFR-003` | `Must` | `COMP-001`–`COMP-005` (static `.bss` allocation) | Code Review (`04-code-review.md`, 0 heap allocs) | `Yes` |
| `NFR-004` | `Must` | `COMP-005` (`dpdu_protocol`), `COMP-007` (`dpdu_client.py`) | `TC-029` (60 cmds: avg `3.94 ms`, max `4.58 ms < 20 ms`) | `Yes` |
| `NFR-005` | `Must` | `COMP-003`–`COMP-007` (backward-compatible wire & defaults) | `REG-001` (12/12), `REG-002` (BT Classic), `REG-003` (BLE 8/8) | `Yes` |
| `NFR-006` | `Must` | `COMP-002` (`can_filter` `O(16)` loop), `COMP-003` (64-frame RX FIFO) | `TC-030` (100-frame mixed burst + 20/20 OBD-II) | `Yes` |

---

## 3. Release Notes / Changelog Entry

```markdown
### Added
- **Safe Boot & Offline CAN Standby (`SYS-002`)**: CAN controller now boots and returns to `CAN_BUS_STATE_OFFLINE_STANDBY` (uninstalled TWAI / high-Z TX) whenever zero ComLogicalLinks are online, with an optional compile-time transceiver Standby GPIO hook (`VCI_CAN_STBY_GPIO`, default `GPIO_NUM_NC`).
- **ISO 11898-1 / 15765-4 Verified Bit-Timing (`SYS-002`)**: Explicit compile-time-verified (`_Static_assert`) 250 kbps and 500 kbps (default) TWAI bit-timing configurations (20 tq/bit, 80.0% sample point, `SJW = 3 <= Phase_Seg2 = 4`) with multi-CLL bitrate conflict rejection (`PDU_ERR_BAUDRATE_CONFLICT`).
- **Per-CLL Variable-DLC / Padding Control (`SYS-007`)**: Added ISO 22900-2 `CP_CAN_FILLER_BYTE_HANDLING` (`0x000E`, default `1`) alongside `CP_CAN_FILLER_BYTE` (`0x0005`, default `0xCC`) to toggle per-CLL outgoing ISO-TP SF, FC, and final CF frames between padded `DLC = 8` and unpadded variable DLC (`2..8` / `3`) per ISO 15765-2 Section 10.4.2.
- **Deterministic 16-Slot CAN RX Acceptance Filter Engine (`SYS-008`)**: Added pure-C, statically allocated `src/can_filter.{h,c}` enforcing `O(1)` `RTR = 1` rejection, strict `IDE` matching, OBD-II 11-bit (`0x7E8`–`0x7EF`) & 29-bit (`0x18DAF100`–`0x18DAF1FF`) ranges, per-CLL auto-bound response IDs, and 16 concurrent `PDU_FLT_PASS` slots via new `PDU_CMD_FILTER_CTRL` (`0x09`).
- **Bus-Off Detection & Mandatory `>= 1,000 ms` Recovery (`SYS-009`)**: Added Core 1 non-blocking `can_hal_poll()` Bus-Off FSM that immediately disables TX, emits asynchronous `PDU_IT_ERROR` (`0x83`) with `PDU_ERR_EVT_PROT_ERR` (`0x0002`) / `PDU_ERR_CAN_BUS_OFF` (`0x0003`), enforces `>= 1,000 ms` back-off, and automatically recovers without Host reconnect.
- **Loopback Verification Hooks & Host Client Support**: Added loopback-only vendor IOCTLs (`0xF001`–`0xF004`), matching `pc_app/dpdu_client.py` APIs, and live-hardware verification suite `tests/test_can_dll_hardening.py` (30 test cases).
```

---

## 4. Rollout & Rollback Plan

### Rollout Steps
1. **Firmware Deployment (Already Completed)**: Production firmware (`936,688 B`, SHA-256 `3039605b...`, RAM 26.7%, Flash 46.1%) was built cleanly with PlatformIO/ESP-IDF and **already deployed wirelessly via BT Classic A/B OTA** onto the target ESP32-D0WD-V3 board (`/dev/ttyUSB0`), then verified live across UART (`30/30`), BT Classic (`1/1`), and BLE (`8/8`).
2. **Additional Unit Deployment (Optional)**: Flash additional boards either wirelessly via `pc_app/vci_ota.py` (BT Classic SPP / BLE NUS) or over USB-UART via `.venv/bin/platformio run -t upload`.
3. **Config / Migrations**: None required. All new ComParams (`CP_CAN_FILLER_BYTE_HANDLING = 1`, `CP_CAN_FILLER_BYTE = 0xCC`) and CLL auto-bound filters default to 100% backward-compatible behavior (`NFR-005`); `VCI_CAN_STBY_GPIO` defaults to `GPIO_NUM_NC`.
4. **Post-Deploy Smoke Check**: Run `PYTHONPATH=.venv/lib/python3.11/site-packages:pc_app python3 -u tests/test_can_dll_hardening.py` (UART) and `pc_app/obd_scanner_app.py --verify-ble` / `--verify-bt-classic`.

### Rollback Plan
1. **Git Revert**: Run `git revert <release-commit-sha>` on `main` and push `origin/main` (never force-push).
2. **Device Firmware Rollback**:
   - **Wireless / Dual-Slot A/B OTA**: Re-flash the previous baseline firmware (commit `da35dfa`) over BT Classic SPP or BLE NUS via `pc_app/vci_ota.py`, or roll back the ESP-IDF OTA partition if unconfirmed.
   - **Wired Fallback**: Build and flash baseline commit `da35dfa` via `.venv/bin/platformio run -t upload`.
3. **Data / Config Rollback**: Stateless — no NVS schema changes or persistent storage migrations were introduced.

---

## 5. Residual Risks & Follow-Ups

- **Physical CAN Transceiver / Vehicle Bus Bench Verification (Hardware Bring-Up)**: The bare ESP32-D0WD-V3 dev board has `VCI_CAN_STBY_GPIO = GPIO_NUM_NC` and no external CAN transceiver attached. On transceiver-equipped PCB bring-up, perform bench verification of:
  1. Oscilloscope confirmation of high-Z CAN TX at POR and offline standby;
  2. `VCI_CAN_STBY_GPIO` pin assertion/de-assertion timing;
  3. 80.0% bit-timing sample point on a live 250 kbps / 500 kbps CAN bus;
  4. Physical CANH–CANL short-circuit Bus-Off detection and `>= 1,000 ms` ISO 11898-1 recovery.
- **Deferred Scope (Tracked in `backlog.md`)**: Protocol-aware OBD-II vs. UDS `CP_CanFillerByteHandling = 0` enforcement, 8-channel MF RX pool, Extended/Mixed ISO-TP addressing, and `FC.WAIT` / `CP_WftMax` remain scheduled for Feature 2 (`isotp-uds-complete`).

---

## 6. Git Delivery Plan

- **Branch**: `main` (per repository `AGENTS.md` Git Workflow policy)
- **Commit Message**:
  ```text
  feat(can-dll-hardening): harden CAN standby, bit-timing, variable DLC, 16-slot RX filters, and Bus-Off recovery
  ```
- **Files to Stage (Explicit Paths)**:
  - `src/vci_config.h`
  - `src/can_filter.h`
  - `src/can_filter.c`
  - `src/CMakeLists.txt`
  - `src/can_hal.h`
  - `src/can_hal.c`
  - `src/isotp.h`
  - `src/isotp.c`
  - `src/ecu_sim.h`
  - `src/ecu_sim.c`
  - `src/dpdu_protocol.h`
  - `src/dpdu_protocol.c`
  - `src/main.c`
  - `pc_app/dpdu_client.py`
  - `tests/test_can_dll_hardening.py`
  - `backlog.md`
  - `docs/sdlc/can-dll-hardening/01-requirements.md`
  - `docs/sdlc/can-dll-hardening/02-design.md`
  - `docs/sdlc/can-dll-hardening/03-implementation.md`
  - `docs/sdlc/can-dll-hardening/04-code-review.md`
  - `docs/sdlc/can-dll-hardening/05-test-report.md`
  - `docs/sdlc/can-dll-hardening/06-delivery.md`
- **Remote Actions Requested**:
  1. Stage explicit files above and create commit on `main`.
  2. Update `docs/sdlc/can-dll-hardening/06-delivery.md` with the final commit SHA and `Status: Approved`, commit with `docs(can-dll-hardening): record delivery commit SHA in 06-delivery.md`, and run `git push origin main` (per `AGENTS.md`).
