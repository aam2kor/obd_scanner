# Code Review Report: Host–VCI ICD v1.1 Wire-Protocol Alignment (`icd-protocol-alignment`)

- **Feature Slug**: `icd-protocol-alignment`
- **Owner**: `sw-code-reviewer`
- **Status**: `Approved`
- **Verdict**: `Approved`
- **Review Round**: `2`
- **Last Updated**: `2026-12-02`
- **Upstream Artifacts**: [02-design.md](./02-design.md) | [03-implementation.md](./03-implementation.md) | [HOST_VCI_ICD_v1.1.md](../../HOST_VCI_ICD_v1.1.md)

---

## 1. Executive Summary

All 5 findings from Round 1 (`CR-001` through `CR-005` — including both `Major` findings) have been cleanly resolved and independently verified in Round 2. The ESP32 firmware (`src/`), PC host clients (`pc_app/`), and automated verification suites (`tests/`) conform cleanly to `HOST_VCI_ICD_v1.1.md` and `02-design.md` with zero open findings, zero dynamic heap allocation in hot paths, 100% centralized `Echo_Msg_Type` coverage on `0x80` ACKs, explicit Bit-31 `IDE` propagation, safe POR boot in `PHYSICAL_CAN` (`OFFLINE_STANDBY`), and clean build/unit-test results. The implementation is **Approved** for independent verification by `sw-tester`.

| Severity | Open | Resolved |
| :--- | :---: | :---: |
| `Blocker` | 0 | 0 |
| `Major` | 0 | 2 |
| `Minor` | 0 | 2 |
| `Nit` | 0 | 1 |

---

## 2. Strengths Observed

- **Structural `Echo_Msg_Type` Guarantee (`ADR-001`)**: `dpdu_emit_cmd_ack()` (`src/dpdu_protocol.c:120-143`) is the sole emitter of `0x80 PDU_EVT_CMD_ACK` across the entire firmware, using a stack-local 65 B buffer with zero heap allocation and clamping return data to 64 B.
- **Clean Universal Bit-31 `IDE` Codec & Direct Slot Filter Engine (`ADR-002`)**: `src/can_filter.c` cleanly separates `ide_enforced` (`Mask_ID` Bit 31) from `is_extd` (`Pattern_ID` Bit 31), handles 29-bit CAN IDs `<= 0x7FF`, enforces cross-CLL slot ownership, and is verified by a zero-warning pure-C host unit test (`tests/test_can_filter_host.c`).
- **Deterministic Embedded Resource Hygiene (`NFR-003`, `NFR-004`)**: Zero `malloc`/`calloc`/`realloc`/`free` calls in `src/`; `VCI_MAX_PACKET_PAYLOAD = 4104U` reuses the existing contiguous `s_mf_pool[2]` buffer; safe POR boot defaults to `VCI_BUS_MODE_PHYSICAL_CAN` in `CAN_BUS_STATE_OFFLINE_STANDBY`.
- **Clean Feature 6 FOTA Seam (`ADR-005`)**: `ota_verify_signature_and_hash()` (`src/ota_manager.c:85-96`) uses constant-time comparison (`ota_constant_time_equal()`) over the 32-byte SHA-256 digest while cleanly isolating the future ECDSA P-256 + SVN anti-rollback plug-in point.
- **Strict Host-Side `Echo_Msg_Type` Assertions**: `pc_app/dpdu_client.py`, `pc_app/obd_scanner_app.py`, `pc_app/bt_classic_client.py`, and `pc_app/vci_ota.py` all assert `Payload[0] == msg_type` on every `0x80` ACK/NACK.

---

## 3. Clean-Coding Rubric Summary

| Dimension | Assessment (`Pass` / `Needs Work`) | Notes |
| :--- | :--- | :--- |
| Design Conformance | `Pass` | All wire formats, opcodes, ComParams, ADRs, and `AC-009.4` (`CAN_RX_OVFLW_DL`) conform to `02-design.md` and `HOST_VCI_ICD_v1.1.md`. |
| Naming & Readability | `Pass` | Single-source ICD-aligned constants across firmware and Python; stale docstrings/literals resolved (`CR-003`, `CR-004`). |
| Modularity, Cohesion & SOLID | `Pass` | Well-decomposed handlers; `set_u32_range()` removed ~100 lines of ComParam validation boilerplate (`CR-005`). |
| Error Handling & Resource Safety | `Pass` | Dual-core race on wireless disconnect guarded (`CR-002`); all boundary validations and cleanup paths are sound. |
| Security & Correctness Hygiene | `Pass` | Constant-time SHA-256 comparison, encrypted wireless FOTA gate, strict CAN ID upper-bit validation, zero heap in hot paths. |
| Testability & Unit Test Quality | `Pass` | Pure-C host filter tests (`tests/test_can_filter_host.c`) and Python unit tests (`pc_app/test_vci_ota.py`, 15/15) pass cleanly. |

---

## 4. Findings

### CR-001: `ISOTP_RX_ERR_OVERFLOW_DL` (`0x0005 CAN_RX_OVFLW_DL`) Is Mathematically Unreachable Dead Code
- **Severity**: `Major`
- **Category**: `Design`
- **Status**: `Resolved`
- **Location**: `src/isotp.c:391-412`
- **Observation**: 12-bit `ff_len` could never exceed `ISOTP_MAX_PDU_LEN` (`4095U`), and ISO 15765-2:2016 32-bit `FF_DL` escape frames (`ff_len == 0`) were dropped by `if (ff_len < 8U)`.
- **Round 2 Verification**: Verified `src/isotp.c:391-412` now widens `ff_len` to `uint32_t`, decodes the 4-byte Big-Endian `FF_DL` when `ff_len == 0UL`, ignores invalid `<= 4095` escape values, and transmits `FC.OVFLW` + returns `ISOTP_RX_ERR_OVERFLOW_DL` when `ff_len > ISOTP_MAX_PDU_LEN`.

### CR-002: Dual-Core Race Condition in `handle_start_com_primitive()` During Wireless Disconnect
- **Severity**: `Major`
- **Category**: `Error Handling`
- **Status**: `Resolved`
- **Location**: `src/dpdu_protocol.c:1405-1414`
- **Observation**: Core 0 unconditionally set `admitted_slot->in_use = true; cll->cop_count++` after emitting `0x80` ACK even if Core 1 ran `dpdu_engine_destruct_all()` concurrently on wireless disconnect.
- **Round 2 Verification**: Verified `src/dpdu_protocol.c:1405-1414` now checks `if (cll->state == DPDU_CLL_STATE_ONLINE)` inside the critical section before activating the slot and releases `state->large_tx_in_use` if the CLL was destroyed concurrently.

### CR-003: Stale Legacy Protocol References in Docstrings/Menu Labels
- **Severity**: `Minor`
- **Category**: `Naming`
- **Status**: `Resolved`
- **Location**: `pc_app/vci_ota.py:5`, `pc_app/obd_scanner_app.py:1052`
- **Round 2 Verification**: Verified `pc_app/vci_ota.py:5` references ICD v1.1 FOTA opcodes `0x70..0x73` and `pc_app/obd_scanner_app.py:1052` uses `{len(COMPARAM_CATALOG)} ComParams`.

### CR-004: Residual Magic Numbers in Updated HIL Test Scripts
- **Severity**: `Minor`
- **Category**: `Naming`
- **Status**: `Resolved`
- **Location**: `tests/test_bt_classic_system.py:242`, `tests/test_phase1_ble.py:205-209`
- **Round 2 Verification**: Verified raw literals replaced with `PDU_CLLST_OFFLINE`, `VCI_BUS_MODE_SIM_LOOPBACK`, `CP_BAUDRATE`, and `PDU_STATUS_NOERROR`.

### CR-005: `handle_set_com_param()` Boilerplate Range Checks
- **Severity**: `Nit`
- **Category**: `SOLID / Modularity`
- **Status**: `Resolved`
- **Location**: `src/dpdu_protocol.c:970-1154`
- **Round 2 Verification**: Verified `set_u32_range()` static helper cleanly reduces `handle_set_com_param()` by ~100 lines with identical validation semantics.

---

## 5. Next Action

- **`Approved`**: Ready for independent verification (including live-hardware HIL testing) by **`sw-tester`**.
