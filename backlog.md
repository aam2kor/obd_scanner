# ESP32-OBD-VCI Firmware Feature Backlog (`SYS-001` – `SYS-061` & Official App ICD Alignment)

**Last Updated:** 2026-12-02  
**Baseline Commit:** `a7eaf81` (`main`)

---

## 1. Feature Roadmap (Ordered Execution Plan via `sw-dev-team`)

| # | Feature Slug | Target Requirements | Status | Scope Summary |
| :---: | :--- | :--- | :---: | :--- |
| **1** | `can-dll-hardening` | `SYS-002`, `SYS-007`, `SYS-008`, `SYS-009` | `Done` | Safe boot Standby/Listen-Only CAN state, `CP_CanFillerByteHandling` (padded DLC=8 vs. variable DLC 1..8), dynamic Hardware RX Acceptance Filters (OBD-II 11/29-bit + 16-slot `PDU_FLT_PASS` coexistence), and Bus-Off detection (`PDU_ERR_EVT_PROT_ERR`) with >= 1,000 ms recovery back-off. (`8c8ffbd`) |
| **2** | **`icd-protocol-alignment`** *(NEW — Highest Priority)* | Official App ICD (`SYS-032`, `SYS-033`, `SYS-043`) | `Next` | **Breaking Wire-Protocol Alignment to App Developer ICD before building further features:** Remap all `Msg_Type` opcodes (`0x01`–`0x04`, `0x10`–`0x13` CLL lifecycle, `0x20`–`0x21`, `0x30`–`0x31`, `0x70`–`0x72` FOTA), add `Echo_Msg_Type (1B)` to `0x80` ACK, align `0x80` Status codes (`0x00`–`0x05`), `0x82` Status codes (`0x8001`/`0x8010`/`0x8011`), `0x83` Error codes (`0x9001`–`0x9003`), remap all `SET_COM_PARAM` `Param_ID`s (`0x0001`–`0x0042`), align `MOD_GET_VERSION` (`0x01`) payload (`Vendor(8B)\|SN(12B)\|HW(3B)\|FW(3B)\|BD_ADDR(6B)\|UID`), align `START_COM_PRIMITIVE` (`Prim_Type` byte) & `SET_FILTER` (`0x21`) payloads, and update `pc_app/` + test suites. |
| **3** | `isotp-uds-complete` | `SYS-011`, `SYS-012`, `SYS-015`, `SYS-016`, `SYS-044`, `SYS-045` | `Pending` | Expand MF RX pool from 3 to **8 concurrent 4,095 B channels** + `FC.OVFLW (0x32)` TX; add **Extended (`N_TA`)** & **Mixed (`N_AE`)** addressing + Functional SF limit enforcement; full `CP_P2Max` (50 ms) multi-ECU collection window; protocol-aware `CLL_CREATE` (`0x10`) OBD-II whitelist vs. UDS (`0x02`) / KWP-CAN (`0x05`) dynamic CAN IDs; `FC.WAIT` / `CP_WftMax` (`0x0015`) / `CP_BlockSizeOverride` (`0x0016`) / `CP_StMinOverride` (`0x0017`) & dedicated 4,095 B TX staging buffer. |
| **4** | `dpdu-tester-present-and-info` | `SYS-027`, `SYS-028`, `SYS-029`, `SYS-033`, `SYS-043` | `Pending` | Per-CLL autonomous **TesterPresent** (`0x0030`–`0x0033`, `0x3E 0x80` / `0x3E 0x00` with silent `0x7E` consumption); `CP_RC78Handling` (`0x0023`) / `CP_RC78CompletionTimeout` (`0x0024`) + bus release during `P2*`; 64 B per-CLL SF buffer; dynamic FW SemVer from `esp_app_get_description()`; real ADC `VBATT` sampling hook. |
| **5** | `app-mutual-auth` | `SYS-033`, `SYS-061` | `Pending` | Application-layer symmetric **HMAC-SHA256 Host–VCI mutual authentication** (`AUTH_START 0x03` / `AUTH_CHECK 0x04`), default locked state (`0x05 PDU_ERR_AUTH_REQUIRED`), per-device `K_device` in NVS, 3-fail / 30 s brute-force lockout, session reset on disconnect/POR, and PC host handshake integration. |
| **6** | `fota-ecdsa-signing` | `SYS-042`, `SYS-060` | `Pending` | Upgrade dual-slot Bluetooth OTA (`0x70` `FOTA_BEGIN [Size(4B)\|SVN(2B)]`, `0x71` `FOTA_DATA [Offset(4B)\|Chunk<=1024B]`, `0x72` `FOTA_VERIFY [ECDSA_Sig(64B)\|SHA256(32B)]`) with **ECDSA P-256 signature verification** against an immutable public key + opt-in production `sdkconfig.prod` profile for Flash Encryption / Secure Boot v2 / JTAG disable (`SYS-060`). |
| **7** | `kline-kwp2000-iso9141` | `SYS-046`, `SYS-047`, `SYS-048`, `SYS-049` | `Pending` | Full K-Line subsystem on J1962 Pin 7 (`CLL_CREATE` `0x03`/`0x04`, `MOD_IOCTL` `0x0003 FastInit` / `0x0004 FiveBaudInit`, ComParams `0x0040`–`0x0042`): 10.4k/9.6k UART + local echo cancellation, 25 ms/50 ms Fast Init, 5 bps Five-Baud Init, 260 B checksummed framing, P1–P4 / W1–W5 timers, K-Line TesterPresent, and single active K-Line CLL lock. |
| **8** | `bt-perf-and-3led-status` | `SYS-024`, `SYS-035`, `SYS-037`, `SYS-040`, `SYS-041`, `SYS-052` | `Pending` | Route BLE TX through `tx_priority_queue` (`SYS-037`), enforce BLE 4-LTK LRU eviction (`SYS-041`), optimize BT Classic TX batching & verify raw >= 500 kbps streaming (`SYS-024`), and implement 3-LED (`PWR`, `BT` with 120 s-closed 3 s heartbeat & 4 Hz FOTA, `BUS` >= 20 ms flash) status controller (`SYS-052`). |

---

## 1A. Critical App-ICD Alignment Conflicts (Tracked in Feature 2: `icd-protocol-alignment`)

- **Command Opcode (`Msg_Type`) Collisions:** Current firmware uses `0x01`–`0x09` for diagnostics and `0x10`–`0x13` for OTA, whereas the App ICD assigns `0x01`–`0x04` to `MOD_GET_VERSION`/`MOD_IOCTL`/`AUTH_START`/`AUTH_CHECK`, **`0x10`–`0x13` to `CLL_CREATE`/`CLL_CONNECT`/`CLL_DISCONNECT`/`CLL_DESTROY`**, `0x20`–`0x21` to `SET_COM_PARAM`/`SET_FILTER`, `0x30`–`0x31` to `START/CANCEL_COM_PRIMITIVE`, and **`0x70`–`0x72` to `FOTA_BEGIN`/`DATA`/`VERIFY`**.
- **Event & Status Code Collisions:** `0x80` ACK requires a leading `Echo_Msg_Type (1B)` byte; `0x80` Status codes (`0x01`–`0x05`), `0x82` Status codes (`0x8001`/`0x8010`/`0x8011`), and `0x83` Error codes (`0x9001`–`0x9003`) differ from current firmware enumerations.
- **ComParam ID Collisions:** All `Param_ID` values after `0x0001` (`CP_Baudrate`) differ (`0x0002`–`0x0007`, `0x0010`–`0x0017`, `0x0020`–`0x0024`, `0x0030`–`0x0033`, `0x0040`–`0x0042`).
- **Payload Format Differences:** `MOD_GET_VERSION` (`0x01` returns 33+ B structured identity), `START_COM_PRIMITIVE` (`0x30` adds leading `Prim_Type (1B)`), `CANCEL_COM_PRIMITIVE` (`0x31` uses `COP_ID = 0xFF` for cancel-all), `SET_FILTER` (`0x21` uses `[Filter_Num|Type|Mask|Pattern]`), and `FOTA` (`0x70`–`0x72` moves SHA-256 + ECDSA signature to `0x72`).
- **ICD Clarifications to Confirm with App Developer:**
  1. `SET_FILTER (0x21)` 11-bit vs 29-bit `IDE` bit encoding (e.g., bit 31 of `Pattern_ID` vs. inherited from CLL `CP_AddressingMode`).
  2. `CP_AddressingMode (0x0002)` values for Extended (`N_TA`) / Mixed (`N_AE`) addressing (`SYS-011`).
  3. Bit-packing of shared `Param_ID`s (`0x0010` `CP_As/Ar`, `0x0022` `CP_P3Phys/Func`, `0x0040` `CP_EcuAddress/TesterAddress`, `0x0042` `CP_P1Max/P4Min`).
  4. Optional `0x73` `FOTA_ABORT` opcode (or disconnect-only abort).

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
