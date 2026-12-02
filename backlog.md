# ESP32-OBD-VCI Firmware Feature Backlog (`SYS-001` – `SYS-061` Gap Analysis)

**Last Updated:** 2026-11-30  
**Baseline Commit:** `da35dfa` (`main`)

---

## 1. Feature Roadmap (Ordered Execution Plan via `sw-dev-team`)

| # | Feature Slug | Target Requirements | Status | Scope Summary |
| :---: | :--- | :--- | :---: | :--- |
| **1** | `can-dll-hardening` | `SYS-002`, `SYS-007`, `SYS-008`, `SYS-009` | `Done` | Safe boot Standby/Listen-Only CAN state, `CP_CanFillerByteHandling` (padded DLC=8 vs. variable DLC 1..8), dynamic Hardware RX Acceptance Filters (OBD-II 11/29-bit + 16-slot `PDU_FLT_PASS` coexistence), and Bus-Off detection (`PDU_ERR_EVT_PROT_ERR`) with >= 1,000 ms recovery back-off. |
| **2** | `isotp-uds-complete` | `SYS-011`, `SYS-012`, `SYS-015`, `SYS-016`, `SYS-044`, `SYS-045` | `Pending` | Expand MF RX pool from 3 to **8 concurrent 4,095 B channels** + `FC.OVFLW (0x32)` TX; add **Extended (`N_TA`)** & **Mixed (`N_AE`)** addressing + Functional SF limit enforcement; full `CP_P2Max` (50 ms) multi-ECU collection window; protocol-aware OBD-II whitelist vs. UDS (`ISO_14229_3_on_ISO_15765_2`) dynamic CAN IDs; `FC.WAIT` / `CP_WftMax` / `CP_BlockSizeOverride` / `CP_StMinOverride` & dedicated 4,095 B TX staging buffer. |
| **3** | `dpdu-tester-present-and-info` | `SYS-027`, `SYS-028`, `SYS-029`, `SYS-033`, `SYS-043` | `Pending` | Per-CLL autonomous **TesterPresent (`0x3E 0x80`)** with silent `0x7E` consumption; `CP_RC78Handling` / `CP_RC78CompletionTimeout` + bus release during `P2*`; 64 B per-CLL SF buffer; dynamic FW SemVer from `esp_app_get_description()`; Controller UID + Vendor Name in `MOD_GET_VERSION`; `Echo_Msg_Type` alignment in `0x80` ACK; real ADC `VBATT` sampling hook. |
| **4** | `app-mutual-auth` | `SYS-033`, `SYS-061` | `Pending` | Application-layer symmetric **HMAC-SHA256 Host–VCI mutual authentication** (`AUTH_START` / `AUTH_CHECK`), default locked state (`PDU_ERR_AUTH_REQUIRED`), per-device `K_device` in NVS, 3-fail / 30 s brute-force lockout, session reset on disconnect/POR, and PC host handshake integration. |
| **5** | `fota-ecdsa-signing` | `SYS-042`, `SYS-060` | `Pending` | Upgrade dual-slot Bluetooth OTA (`ota_manager`) with **ECDSA P-256 cryptographic signature verification** against an immutable embedded public key (rejecting unsigned/tampered images), plus opt-in production `sdkconfig.prod` profile for Flash Encryption / Secure Boot v2 / JTAG disable (keeping dev boards unlocked). |
| **6** | `kline-kwp2000-iso9141` | `SYS-046`, `SYS-047`, `SYS-048`, `SYS-049` | `Pending` | Full K-Line subsystem on J1962 Pin 7: 10.4k/9.6k UART + local echo cancellation, `IOCTL_FAST_INIT` (25 ms / 50 ms), `IOCTL_FIVE_BAUD_INIT` (5 bps bit-bang + `0x55` sync + `KB1/KB2`), 260 B checksummed framing, P1–P4 / W1–W5 timers, K-Line TesterPresent, and single active K-Line CLL lock. |
| **7** | `bt-perf-and-3led-status` | `SYS-024`, `SYS-035`, `SYS-037`, `SYS-040`, `SYS-041`, `SYS-052` | `Pending` | Route BLE TX through `tx_priority_queue` (`SYS-037`), enforce BLE 4-LTK LRU eviction (`SYS-041`), optimize BT Classic TX batching & verify raw >= 500 kbps streaming (`SYS-024`), and implement 3-LED (`PWR`, `BT` with 120 s-closed 3 s heartbeat & 4 Hz FOTA, `BUS` >= 20 ms flash) status controller (`SYS-052`). |

---

## 2. Requirements Compliance Summary (`SYS-001` – `SYS-061`)

- **Implemented (`✅`)**: `SYS-005`, `SYS-006`, `SYS-010`, `SYS-013`, `SYS-017`, `SYS-018`, `SYS-020`, `SYS-021`, `SYS-022`, `SYS-023`, `SYS-025`, `SYS-026`, `SYS-030`, `SYS-031`, `SYS-032`, `SYS-034`, `SYS-036`, `SYS-038`, `SYS-039`, `SYS-041`
- **Partially Implemented (`🟡` — tracked in Features 1–7)**: `SYS-002`, `SYS-007`, `SYS-011`, `SYS-012`, `SYS-014`, `SYS-015`, `SYS-016`, `SYS-019`, `SYS-024`, `SYS-027`, `SYS-028`, `SYS-029`, `SYS-033`, `SYS-035`, `SYS-037`, `SYS-040`, `SYS-042`, `SYS-043`, `SYS-044`, `SYS-045`, `SYS-052`
- **Not Implemented (`❌` — tracked in Features 1, 4, 5, 6)**: `SYS-008`, `SYS-009`, `SYS-046`, `SYS-047`, `SYS-048`, `SYS-049`, `SYS-060`, `SYS-061`
- **Hardware / Mechanical / Certification (`🔧` — outside firmware scope)**: `SYS-001`, `SYS-003`, `SYS-004`, `SYS-050`, `SYS-051`, `SYS-053`, `SYS-054`, `SYS-055`, `SYS-056`, `SYS-057`, `SYS-058`, `SYS-059`

---

## 3. Hardware & Intentional Deviation Notes
- **Device Naming (`SYS-019`, `SYS-035`, `SYS-040`):** Project currently uses `ESP32-OBD-VCI-[XXXXXXXX]` and `"OpenVCI"` per earlier user decision (can be switched via compile-time config in `vci_config.h` for OEM builds).
- **BLE Static Random Address (`SYS-040`):** BLE currently uses a deterministic Static Random Address to avoid Linux BlueZ dual-mode `br-connection-profile-unavailable` collisions while sharing the same NVM serial.
- **ESP32-D0WD-V3 Silicon Limitation (`SYS-037`):** ESP32-D0WD-V3 supports LE 1M PHY only (LE 2M PHY requires ESP32-S3/C3/C6 or dual-mode target MCU).
