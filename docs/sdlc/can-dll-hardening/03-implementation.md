# Implementation Handoff: CAN Data-Link Layer Hardening (`can-dll-hardening`)

- **Feature Slug**: `can-dll-hardening`
- **Owner**: `sw-implementer`
- **Status**: `In Review`
- **Version**: `0.2`
- **Last Updated**: `2026-11-30`
- **Upstream Design**: [02-design.md](./02-design.md)

---

## 1. Summary of Changes

Implemented all seven ordered tasks (`TASK-001` through `TASK-007`) from [02-design.md](./02-design.md) to harden the ESP32-OBD-VCI CAN physical and data-link layers (`SYS-002`, `SYS-007`, `SYS-008`, `SYS-009`). Added a pure-C, statically allocated 16-slot CAN RX acceptance filter engine (`src/can_filter.{h,c}`), hardened `src/can_hal.{h,c}` with Safe Boot / Offline Standby + optional Standby GPIO, compile-time-verified ISO 11898-1 / 15765-4 250/500 kbps bit-timing, and a non-blocking Core 1 `can_hal_poll()` Bus-Off recovery FSM (`>= 1,000 ms` back-off). Extended ISO-TP framing (`src/isotp.{h,c}`), Virtual ECU (`src/ecu_sim.{h,c}`), D-PDU protocol (`src/dpdu_protocol.{h,c}`, `src/main.c`), and PC host client (`pc_app/dpdu_client.py`) with per-CLL `CP_CAN_FILLER_BYTE_HANDLING` (`0x000E`), `PDU_CMD_FILTER_CTRL` (`0x09`), and loopback-only verification IOCTLs (`0xF001`–`0xF004`).

---

## 2. Task Completion Matrix

| Task ID | Status | Files Created / Modified | Notes |
| :--- | :--- | :--- | :--- |
| `TASK-001` | Done | `src/vci_config.h` | Added `VCI_CAN_STBY_GPIO` (`GPIO_NUM_NC`), `VCI_CAN_STBY_ACTIVE_HIGH`, `VCI_CAN_MAX_PASS_FILTERS` (16), `VCI_CAN_BUS_OFF_BACKOFF_MS` (1000), `VCI_CAN_TWAI_RX_QUEUE_LEN` (64), `VCI_CAN_TWAI_TX_QUEUE_LEN` (16). |
| `TASK-002` | Done | `src/can_filter.h`, `src/can_filter.c`, `src/CMakeLists.txt` | Created pure-C `.bss` filter engine (O(1) RTR drop, strict IDE, OBD-II 11/29-bit ranges, 8 CLL auto-bind slots, 16 `PDU_FLT_PASS` slots, counters) and registered in `src/CMakeLists.txt`. |
| `TASK-003` | Done | `src/can_hal.h`, `src/can_hal.c` | Added `OFFLINE_STANDBY` + Standby GPIO hook, `_Static_assert`-verified 250k/500k ISO bit-timing (20 tq/bit, 80.0% SP, SJW=3), `can_hal_poll()` Bus-Off FSM, spinlock-guarded `can_filter` intake in `can_hal_recv()`, and loopback-only fault/RX injection hooks. |
| `TASK-004` | Done | `src/isotp.h`, `src/isotp.c` | Added `filler_byte_handling` to `isotp_config_t`; implemented padded `DLC=8` vs. unpadded variable-DLC (`2..8` / `3`) TX for SF, FC, and final CF while preserving `DLC=8` on FF & non-final CF and unpadded RX acceptance. |
| `TASK-005` | Done | `src/ecu_sim.h`, `src/ecu_sim.c` | Added spinlock-protected `ecu_sim_get_last_rx()` metadata capture (`rx_count`, `last_id`, `last_dlc`, `last_is_extd`, `last_filler_byte`) and unpadded CF DLC validation `(1U + chunk) <= rx.dlc`. |
| `TASK-006` | Done | `src/dpdu_protocol.h`, `src/dpdu_protocol.c`, `src/main.c` | Added `CP_CAN_FILLER_BYTE_HANDLING (0x000E)`, `PDU_CMD_FILTER_CTRL (0x09)`, CLL filter auto-bind/cleanup (including live `SetComParam` refresh and per-COP override restore), `dpdu_engine_poll_bus()` Bus-Off `0x83` reporting (`0x0002`/`0x0003`) in Core 1 loop & COP wait loop, and vendor IOCTLs `0xF001`–`0xF004`. |
| `TASK-007` | Done | `pc_app/dpdu_client.py` | Added wire constants (`PDU_CMD_FILTER_CTRL`, `CP_CAN_FILLER_BYTE_HANDLING`, `PDU_IOCTL_GET_CAN_STATE`, `PDU_IOCTL_SIM_*`, `CAN_BUS_STATE_*`) and client methods (`pdu_get_can_state`, `pdu_sim_inject_bus_off`, `pdu_sim_get_last_rx`, `pdu_sim_inject_rx_frame`, `pdu_filter_*`). |

---

## 3. Design Deviations & Feedback

- **Minor host-test portability guard in `src/can_filter.h`**: Added `#ifdef CAN_FILTER_HOST_TEST` fallback defaults for `VCI_MAX_CLLS` and `VCI_CAN_MAX_PASS_FILTERS` (otherwise `#include "vci_config.h"` is used unchanged in ESP-IDF builds) so `src/can_filter.c` can be directly compiled and unit-tested with host `gcc` without ESP-IDF headers. Zero impact on target firmware behavior or contracts.
- **Per-COP `req_can_id` filter auto-bind & restore**: In `dpdu_engine_step_round_robin()` / `execute_one_cop_cycle()`, if a `StartComPrimitive` specifies an explicit `req_can_id` differing from the CLL's `can_req_id`, the CLL auto-binding is temporarily updated for that cycle and restored upon completion so legacy per-COP 29-bit overrides work without leaking filter state.

---

## 4. Verification Results

| Check | Command | Result | Notes |
| :--- | :--- | :--- | :--- |
| Firmware Build (ESP-IDF / PlatformIO) | `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/platformio run` | **Pass** | Exit 0 (Round 2); 0 warnings in `src/`; all 5 `_Static_assert` bit-timing checks passed; RAM 26.7% (87,652 B), Flash 46.1% (936,253 B). |
| Host C Unit Test (`can_filter.c`) | `gcc -std=c11 -Wall -Wextra -Werror -DCAN_FILTER_HOST_TEST -Isrc src/can_filter.c .../test_can_filter.c -o .../test_can_filter && .../test_can_filter` | **Pass** | Verified RTR drop, strict IDE, OBD-II 11/29-bit ranges, 16-slot `PDU_FLT_PASS` + 17th-slot rejection, ownership checks, CLL disconnect cleanup, and stats. |
| Python Unit / Regression Suite | `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/python -m unittest discover -s pc_app -p "test_*.py" -v` | **Pass (`12/12`)** | All 12 `test_vci_ota.py` unit tests passed with zero regressions. |
| Python Wire-Format Sanity Check | `PYTHONPATH=...:pc_app .venv/bin/python -c "..."` | **Pass** | Verified all new opcodes, IOCTL IDs, ComParam ID `0x000E`, and struct packing sizes (`24B`, `12B`, `12B`, `10B`). |

---

## 5. Review & Feedback Resolution Log (If Iterated)

| Finding ID | Source (`code-review` / `test-report`) | Resolution |
| :--- | :--- | :--- |
| `CR-001` | `04-code-review.md` (Round 1 — Major) | Added `s_twai_mutex` in `src/can_hal.c` (created in `can_hal_init()`), guarding TWAI install/start in `can_hal_start()` and TWAI stop/uninstall in `can_hal_stop()` (`portMAX_DELAY`) and non-blocking `0`-tick acquisition in `can_hal_poll()` via single-exit helper `poll_physical_twai_locked()`. Checked `twai_driver_uninstall()` return status (and `twai_get_status_info()`) before clearing `s_twai_installed`. |
| `CR-002` | `04-code-review.md` (Round 1 — Major) | Added `else` branch in `poll_physical_twai_locked()` when `twai_start()` fails after `TWAI_ALERT_BUS_RECOVERED` to re-enter `CAN_BUS_STATE_BUS_OFF_BACKOFF` via `enter_bus_off_locked(now_us)`, preventing a permanent `CAN_BUS_STATE_RECOVERING` wedge. |
| `CR-003` | `04-code-review.md` (Round 1 — Minor) | Updated `execute_one_cop_cycle()` in `src/dpdu_protocol.c` to emit vendor subcode `PDU_ERR_CAN_BUS_OFF` instead of `PDU_ERR_MALFORMED_FRAME` when `ISOTP_RX_ERR_FC_TX` occurs while `can_hal_get_state() != CAN_BUS_STATE_ONLINE_NORMAL`. |
| `CR-004` | `04-code-review.md` (Round 1 — Minor) | Removed `set_transceiver_standby(false)` from the `VCI_BUS_MODE_SIM_LOOPBACK` branch of `can_hal_start()` in `src/can_hal.c` so the physical transceiver remains in Standby during loopback simulation. |
| `CR-005` | `04-code-review.md` (Round 1 — Nit) | Updated `isotp_send_pdu()` First Frame in `src/isotp.c` to use `ISOTP_TX_TIMEOUT_MS`, `VCI_CAN_MAX_DLC`, and explicit `.is_rtr = false`; updated ComParam count comment from `13` to `14` in `pc_app/dpdu_client.py`. |

---

## 6. Handoff Notes for Code Reviewer & SW Tester

- **How to run / exercise**:
  - Firmware build: `PYTHONPATH=/home/abey/Documents/obd_scanner/.venv/lib/python3.11/site-packages .venv/bin/platformio run`
  - Flash & live hardware verification (for `sw-tester`): flash via PlatformIO upload to `/dev/ttyUSB0`, then exercise `pc_app/dpdu_client.py` existing regression suite + new `can-dll-hardening` test cases (`FR-001`–`FR-009`, `NFR-001`–`NFR-006`) using `PDU_IOCTL_GET_CAN_STATE (0xF001)`, `PDU_IOCTL_SIM_INJECT_BUS_OFF (0xF002)`, `PDU_IOCTL_SIM_GET_LAST_RX (0xF003)`, `PDU_IOCTL_SIM_INJECT_RX_FRAME (0xF004)`, `PDU_CMD_FILTER_CTRL (0x09)`, and `CP_CAN_FILLER_BYTE_HANDLING (0x000E)`.
- **Prerequisites / Config**:
  - Bare ESP32 DevKit has `VCI_CAN_STBY_GPIO = GPIO_NUM_NC` (safe no-op); physical CAN mode (`VCI_BUS_MODE_PHYSICAL_CAN = 0x01`) is usable on TWAI pins GPIO21/GPIO22 and rejects loopback-only IOCTLs (`0xF002`–`0xF004`) with `PDU_STATUS_INVALID_ARG`.
- **Areas worth extra scrutiny**:
  - Spinlock discipline in `src/can_hal.c` (`s_hal_spinlock` and `s_filter_spinlock` are strictly independent and never nested; TWAI API calls happen outside spinlocks).
  - Bus-Off recovery state transitions in `can_hal_poll()` and cancellation in `can_hal_stop()` (`OFFLINE_STANDBY` immediately resets `s_bus_off_entered_us` and `s_bus_off_event_pending`).
  - `can_hal_recv()` filter-drain loop under remaining timeout when non-matching or `RTR=1` frames arrive.
  - Zero dynamic heap allocation (`malloc`/`free`) across all new/modified CAN, filter, ISO-TP, and D-PDU paths.
