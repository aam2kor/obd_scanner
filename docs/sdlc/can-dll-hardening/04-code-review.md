# Code Review Report: CAN Data-Link Layer Hardening (`can-dll-hardening`)

- **Feature Slug**: `can-dll-hardening`
- **Owner**: `sw-code-reviewer`
- **Status**: `Approved`
- **Verdict**: `Approved`
- **Review Round**: `2`
- **Last Updated**: `2026-11-30`
- **Upstream Artifacts**: [02-design.md](./02-design.md) | [03-implementation.md](./03-implementation.md)

---

## 1. Executive Summary

All five findings from Round 1 (`CR-001` through `CR-005`, including both `Major` findings) have been cleanly resolved in Round 2 with zero regressions and a clean ESP-IDF build (0 warnings/errors). `src/can_hal.c` now serializes TWAI lifecycle operations across Core 0 and Core 1 via `s_twai_mutex` (with non-blocking `0`-tick acquisition in Core 1 `can_hal_poll()`), checks `twai_driver_uninstall()` status safely, and handles `twai_start()` failure after `TWAI_ALERT_BUS_RECOVERED` without wedging the Bus-Off FSM. The implementation fully conforms to [02-design.md](./02-design.md), maintains zero dynamic heap allocation in hot paths (`NFR-003`), and is **Approved** for independent hardware verification by `sw-tester`.

| Severity | Open | Resolved |
| :--- | :---: | :---: |
| `Blocker` | 0 | 0 |
| `Major` | 0 | 2 |
| `Minor` | 0 | 2 |
| `Nit` | 0 | 1 |

---

## 2. Strengths Observed

- **Pure-C, Deterministic Filter Engine (`src/can_filter.{h,c}`)**: Statically allocated in `.bss` with zero ESP-IDF/FreeRTOS coupling, `O(1)` `RTR = 1` rejection, strict `IDE` matching, clean helper decomposition (`is_valid_can_id`, `matches_cll_auto_bindings`, `matches_pass_filters`), and full host-side unit testability.
- **Compile-Time Bit-Timing Invariants (`src/can_hal.c:32-42`)**: Five `_Static_assert` checks enforce 16–20 tq/bit, 75.0%–83.5% sample point, `SJW in [3, 4]` with `SJW <= Phase_Seg2`, and exact 500 kbps / 250 kbps APB clock division at build time.
- **Disciplined Cross-Core Concurrency (`src/can_hal.c`, `src/ecu_sim.c`)**: `s_twai_mutex` (blocking on Core 0 lifecycle, non-blocking `0`-tick in Core 1 `can_hal_poll()` via single-exit `poll_physical_twai_locked()`) is cleanly ordered outside `s_hal_spinlock`; `s_hal_spinlock` and `s_filter_spinlock` remain strictly independent and never nested.
- **Strict Loopback-Only Gating & Wire Parity (`src/dpdu_protocol.c`, `pc_app/dpdu_client.py`)**: All loopback verification IOCTLs (`0xF002`–`0xF004`) reject `VCI_BUS_MODE_PHYSICAL_CAN` with `PDU_STATUS_INVALID_ARG`, and every struct layout matches byte-for-byte between C firmware and Python client.
- **Zero Dynamic Allocation (`NFR-003`)**: Verified zero `malloc`/`calloc`/`realloc`/`free` calls across all new and modified C modules.

---

## 3. Clean-Coding Rubric Summary

| Dimension | Assessment (`Pass` / `Needs Work`) | Notes |
| :--- | :--- | :--- |
| Design Conformance | `Pass` | All 7 components (`COMP-001`–`COMP-007`), wire opcodes, ComParams, IOCTLs, and ADRs match `02-design.md`. |
| Naming & Readability | `Pass` | Clear, intention-revealing symbols and well-scoped constants; all Round 1 nits resolved (`CR-005`). |
| Modularity, Cohesion & SOLID | `Pass` | Acyclic dependency graph (`vci_config` <- `can_filter` <- `can_hal` <- `isotp` <- `dpdu_protocol`); cohesive helpers (`poll_physical_twai_locked`). |
| Error Handling & Resource Safety | `Pass` | `twai_start()` failure re-enters `BUS_OFF_BACKOFF` (`CR-002`); `twai_driver_uninstall()` status verified (`CR-001`); `ISOTP_RX_ERR_FC_TX` Bus-Off subcode accurate (`CR-003`). |
| Security & Correctness Hygiene | `Pass` | Cross-core TWAI lifecycle race resolved via `s_twai_mutex` with deadlock-free lock ordering (`CR-001`); physical transceiver stays in Standby during loopback (`CR-004`). |
| Testability & Unit Test Quality | `Pass` | Pure-C `can_filter.c` host unit test + 12/12 Python regression tests + wire-format sanity checks passed. |

---

## 4. Findings

### CR-001: Cross-Core TWAI Lifecycle Race & Unguarded `s_twai_installed` Between Core 0 and Core 1
- **Severity**: `Major`
- **Category**: `Security`
- **Status**: `Resolved`
- **Location**: `src/can_hal.c:47, 150-152, 208-234, 260-277, 402-480`
- **Observation**: `s_twai_installed` and TWAI driver install/stop/uninstall calls were previously unguarded across Core 0 (`can_hal_start`/`can_hal_stop`) and Core 1 (`can_hal_poll`), and `s_twai_installed` was unconditionally cleared without checking `twai_driver_uninstall()`.
- **Why It Matters**: Disconnecting the last CLL or triggering `PDUDestruct` during active Bus-Off recovery (`AC-008.3`) in `VCI_BUS_MODE_PHYSICAL_CAN` could race TWAI teardown against Core 1 alert/recovery calls or leak driver state.
- **Suggested Fix**: Guard TWAI lifecycle with `s_twai_mutex` (blocking in `can_hal_start`/`can_hal_stop`, non-blocking `0`-tick in `can_hal_poll`) and verify `twai_driver_uninstall()` status before clearing `s_twai_installed`.
- **Round 2 Verification**: Verified `s_twai_mutex` creation in `can_hal_init()`, blocking protection in `can_hal_start()`/`can_hal_stop()` with `twai_driver_uninstall()` + `twai_get_status_info()` check, and non-blocking `xSemaphoreTake(s_twai_mutex, 0)` around `poll_physical_twai_locked()` in `can_hal_poll()`. Cleanly resolved.

### CR-002: Bus-Off FSM Wedges in `CAN_BUS_STATE_RECOVERING` if `twai_start()` Fails After `TWAI_ALERT_BUS_RECOVERED`
- **Severity**: `Major`
- **Category**: `Error Handling`
- **Status**: `Resolved`
- **Location**: `src/can_hal.c:417-432`
- **Observation**: Previously, if `twai_start()` returned an error after `TWAI_ALERT_BUS_RECOVERED` was consumed, `s_bus_state` remained permanently stuck in `CAN_BUS_STATE_RECOVERING`.
- **Why It Matters**: Violated `FR-008` automatic recovery resilience by permanently disabling CAN TX on a transient `twai_start()` failure.
- **Suggested Fix**: Re-enter `CAN_BUS_STATE_BUS_OFF_BACKOFF` via `enter_bus_off_locked(now_us)` on `twai_start() != ESP_OK`.
- **Round 2 Verification**: Verified `else` branch in `poll_physical_twai_locked()` (`src/can_hal.c:425-431`) re-enters `CAN_BUS_STATE_BUS_OFF_BACKOFF` under `s_hal_spinlock`. Cleanly resolved.

### CR-003: `ISOTP_RX_ERR_FC_TX` Caused by Bus-Off Reports `PDU_ERR_MALFORMED_FRAME` Instead of `PDU_ERR_CAN_BUS_OFF`
- **Severity**: `Minor`
- **Category**: `Error Handling`
- **Status**: `Resolved`
- **Location**: `src/dpdu_protocol.c:1307-1318`
- **Observation**: `ISOTP_RX_ERR_FC_TX` previously emitted `PDU_ERR_MALFORMED_FRAME` unconditionally.
- **Why It Matters**: `FR-007` requires Bus-Off-aborted transmissions to report `PDU_ERR_EVT_PROT_ERR` / `PDU_ERR_CAN_BUS_OFF`.
- **Suggested Fix**: Emit `PDU_ERR_CAN_BUS_OFF` when `status == ISOTP_RX_ERR_FC_TX && can_hal_get_state() != CAN_BUS_STATE_ONLINE_NORMAL`.
- **Round 2 Verification**: Verified at `src/dpdu_protocol.c:1308-1314`. Cleanly resolved.

### CR-004: `can_hal_start()` De-Asserts Physical Transceiver Standby GPIO in `VCI_BUS_MODE_SIM_LOOPBACK`
- **Severity**: `Minor`
- **Category**: `Design`
- **Status**: `Resolved`
- **Location**: `src/can_hal.c:174-189, 243`
- **Observation**: `can_hal_start()` previously called `set_transceiver_standby(false)` in `VCI_BUS_MODE_SIM_LOOPBACK`.
- **Why It Matters**: Waking a physical transceiver while TWAI is uninstalled leaves the transceiver active without TWAI controlling TX.
- **Suggested Fix**: Only de-assert Standby in `VCI_BUS_MODE_PHYSICAL_CAN`.
- **Round 2 Verification**: Verified removed from `VCI_BUS_MODE_SIM_LOOPBACK` and retained only in `VCI_BUS_MODE_PHYSICAL_CAN` (`src/can_hal.c:243`). Cleanly resolved.

### CR-005: Minor Consistency & Comment Polish (`isotp.c` & `pc_app/dpdu_client.py`)
- **Severity**: `Nit`
- **Category**: `Naming`
- **Status**: `Resolved`
- **Location**: `src/isotp.c:228-238`, `pc_app/dpdu_client.py:139`
- **Observation**: Literal `20` and omitted `.is_rtr = false` on FF in `isotp.c`, and stale ComParam count `13` comment in `pc_app/dpdu_client.py`.
- **Why It Matters**: Minor consistency polish.
- **Suggested Fix**: Use `ISOTP_TX_TIMEOUT_MS`, `VCI_CAN_MAX_DLC`, `.is_rtr = false`, and update comment to `14`.
- **Round 2 Verification**: Verified in `src/isotp.c:228-238` and `pc_app/dpdu_client.py:139`. Cleanly resolved.

---

## 5. Next Action

- **`Approved`**: Zero open `Blocker` or `Major` findings remain. Code is clean, well-structured, and ready for independent verification by **`sw-tester`**.
