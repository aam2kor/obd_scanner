#!/usr/bin/env python3
"""
ESP32-OBD-VCI — Wireless Bluetooth Firmware Update (OTA) System-Level Hardware Test Suite.

Strictly black-box end-to-end verification mapped to docs/sdlc/bt-firmware-update/01-requirements.md
(FR-001..FR-013, NFR-001..NFR-007) against the physical ESP32-D0WD-V3 board over:
  - USB-UART0 (/dev/ttyUSB0)
  - Bluetooth Classic (BR/EDR SPP v1.2 RFCOMM Ch 1)
  - Bluetooth LE (GATT NUS)
  - Public CLI entrypoints (pc_app/vci_fw_update.py, pc_app/obd_scanner_app.py --update-fw)
"""

import asyncio
import hashlib
import os
import re
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "pc_app"))

from bt_classic_client import (
    LeanDpduBtClassicClient,
    connect_vci_auto,
    discover_bredr_vci_bluez,
)
from dpdu_client import (
    DpduFrame,
    LeanDpduSerialClient,
    PDU_CMD_CLL_CONNECT,
    PDU_CMD_FOTA_ABORT,
    PDU_CMD_FOTA_BEGIN,
    PDU_CMD_FOTA_DATA,
    PDU_CMD_FOTA_VERIFY,
    PDU_CMD_START_COM_PRIMITIVE,
    PDU_ERR_AUTH_REQUIRED,
    PDU_ERR_CLL_CONNECTED,
    PDU_ERR_FOTA_FLASH,
    PDU_ERR_FOTA_OFFSET,
    PDU_EVT_CMD_ACK,
    PDU_PROT_OBD_CAN,
    PDU_STATUS_NOERROR,
    VCI_BUS_MODE_SIM_LOOPBACK,
    VCI_OTA_ECDSA_SIG_LEN,
    VCI_OTA_MAX_CHUNK_SIZE,
    ack_payload,
    encode_can_id,
    format_status_code,
)
from obd_scanner_app import format_version_u32
from vci_ota import send_ota_command

FIRMWARE_BIN = ROOT / ".pio" / "build" / "esp32dev" / "firmware.bin"
PARTITIONS_CSV = ROOT / "partitions.csv"
SDKCONFIG_ESP32 = ROOT / "sdkconfig.esp32dev"
SERIAL_PORT = "/dev/ttyUSB0"
EXPECTED_SLOT_SIZE = 0x1F0000  # 1,984 KB = 1.9375 MB


def reset_esp32_uart(port: str = SERIAL_PORT) -> None:
    import serial

    ser = serial.Serial(port, 115200, timeout=0.2)
    try:
        ser.dtr = False
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
    finally:
        ser.close()


def run_cli(args: List[str], timeout: float = 360.0) -> Tuple[int, str, str, float]:
    """Run a pc_app CLI command as an isolated black-box subprocess."""
    env = os.environ.copy()
    env["PYTHONPATH"] = f"{ROOT / '.venv/lib/python3.11/site-packages'}:{ROOT / 'pc_app'}"
    t0 = time.monotonic()
    proc = subprocess.run(
        [sys.executable, "-u", *args],
        cwd=str(ROOT),
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    elapsed = time.monotonic() - t0
    return proc.returncode, proc.stdout, proc.stderr, elapsed


async def verify_obd_rpm(client, cll_id: int = 1) -> Tuple[bool, float]:
    """Verify full ICD v1.1 diagnostic session (SET_BUS_MODE + CREATE + CONNECT + Mode 01 PID 0C RPM)."""
    await client.set_bus_mode(VCI_BUS_MODE_SIM_LOOPBACK)
    await client.cll_create(cll_id=cll_id, protocol_id=PDU_PROT_OBD_CAN)
    await client.cll_connect(cll_id=cll_id)
    try:
        _, evt_rpm = await client.pdu_start_com_primitive(
            b"\x01\x0C", cll_id=cll_id, can_id=encode_can_id(0x7DF, False)
        )
        res = client.parse_result_event(evt_rpm)
        rpm = ((res.pdu[2] << 8) | res.pdu[3]) / 4.0
        return (rpm > 0.0), rpm
    finally:
        await client.cll_destroy(cll_id=cll_id)


class BtOtaSystemTestSuite:
    def __init__(self) -> None:
        self.results: List[Tuple[str, str, str, bool, str]] = []
        self.target_mac: str = ""
        self.fw_bytes: bytes = b""
        self.fw_sha256: bytes = b""
        self.btc_ota_elapsed_s: float = 0.0
        self.ble_ota_elapsed_s: float = 0.0

    def record(self, tc_id: str, traces: str, title: str, passed: bool, details: str) -> None:
        tag = "PASS" if passed else "FAIL"
        self.results.append((tc_id, traces, title, passed, details))
        print(f"[{tag}] {tc_id} ({traces}): {title}")
        print(f"       {details}")

    async def run(self) -> bool:
        print("=" * 80)
        print("ESP32-OBD-VCI — WIRELESS BLUETOOTH OTA SYSTEM-LEVEL HARDWARE TEST SUITE")
        print("=" * 80)

        if not FIRMWARE_BIN.is_file():
            print(f"[FATAL] Missing firmware binary: {FIRMWARE_BIN}")
            return False
        self.fw_bytes = FIRMWARE_BIN.read_bytes()
        self.fw_sha256 = hashlib.sha256(self.fw_bytes).digest()
        print(f"[INFO] Firmware image: {FIRMWARE_BIN} ({len(self.fw_bytes):,} B / {len(self.fw_bytes)/1024:.1f} KB)")

        # ------------------------------------------------------------------
        # TC-001: Partition Table & Rollback Kconfig Verification (NFR-004, FR-006, FR-008)
        # ------------------------------------------------------------------
        part_text = PARTITIONS_CSV.read_text()
        sdk_text = SDKCONFIG_ESP32.read_text()
        nvs_ok = bool(re.search(r"^nvs,\s*data,\s*nvs,\s*0x9000,\s*0x6000", part_text, re.M))
        phy_ok = bool(re.search(r"^phy_init,\s*data,\s*phy,\s*0xf000,\s*0x1000", part_text, re.M))
        otadata_ok = bool(re.search(r"^otadata,\s*data,\s*ota,\s*0x10000,\s*0x2000", part_text, re.M))
        ota0_ok = bool(re.search(r"^ota_0,\s*app,\s*ota_0,\s*0x20000,\s*0x1F0000", part_text, re.M))
        ota1_ok = bool(re.search(r"^ota_1,\s*app,\s*ota_1,\s*0x210000,\s*0x1F0000", part_text, re.M))
        rollback_ok = "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y" in sdk_text
        no_anti_rb = "CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK=y" not in sdk_text
        self.record(
            "TC-001",
            "NFR-004, FR-006, FR-008",
            "Dual-Slot 1.94 MB Partition Table, NVS Preservation & Rollback Config",
            all([nvs_ok, phy_ok, otadata_ok, ota0_ok, ota1_ok, rollback_ok, no_anti_rb]),
            f"nvs={nvs_ok}, phy={phy_ok}, otadata={otadata_ok}, ota_0={ota0_ok}, ota_1={ota1_ok}, "
            f"rollback_en={rollback_ok}, anti_rollback_off={no_anti_rb}",
        )

        # ------------------------------------------------------------------
        # TC-002: CLI Bad Input & Transport Validation (FR-011, AC-011.3, NFR-007)
        # ------------------------------------------------------------------
        rc_miss, _, err_miss, _ = run_cli(["pc_app/vci_fw_update.py", "/nonexistent/vci_fw.bin"])
        with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as tf:
            empty_path = tf.name
        try:
            rc_empty, _, err_empty, _ = run_cli(["pc_app/vci_fw_update.py", empty_path])
        finally:
            os.unlink(empty_path)
        rc_app_miss, _, err_app_miss, _ = run_cli(
            ["pc_app/obd_scanner_app.py", "--update-fw", "/nonexistent/vci_fw.bin"]
        )
        rc_app_ser, _, err_app_ser, _ = run_cli(
            ["pc_app/obd_scanner_app.py", "--update-fw", str(FIRMWARE_BIN), "--transport", "serial"]
        )
        cli_bad_ok = (rc_miss == 1 and rc_empty == 1 and rc_app_miss == 1 and rc_app_ser == 2)
        self.record(
            "TC-002",
            "FR-011, AC-011.3, NFR-007",
            "CLI Rejects Missing/Empty Files & Serial Transport with Deterministic Exit Codes",
            cli_bad_ok,
            f"missing_rc={rc_miss}, empty_rc={rc_empty}, app_missing_rc={rc_app_miss}, app_serial_rc={rc_app_ser}",
        )

        # ------------------------------------------------------------------
        # TC-003: USB-UART0 Security Gate Rejects OTA_BEGIN (FR-002, NFR-005, NFR-006)
        # ------------------------------------------------------------------
        ser_client = LeanDpduSerialClient(port=SERIAL_PORT)
        try:
            ser_client.ser.reset_input_buffer()
            ser_client.parser.reset()
            ser_client._rx_queue.clear()
            ser_ver = ser_client.mod_get_version()
            ota_begin_pld = struct.pack("<IH", 4096, 0)
            ack = ser_client.send_and_recv_ack(
                PDU_CMD_FOTA_BEGIN, payload=ota_begin_pld, cll_id=0, timeout=3.0
            )
            uart_gate_ok = (
                ser_ver["vendor"] == "OpenVCI"
                and ack.msg_type == PDU_EVT_CMD_ACK
                and ack.status == PDU_ERR_AUTH_REQUIRED
            )
            self.record(
                "TC-003",
                "FR-010, AC-010.5",
                "USB-UART0 Rejects FOTA_BEGIN (0x05 AUTH_REQUIRED) While Diagnostics Work",
                uart_gate_ok,
                f"UART0 FW={ser_ver['fw_version']}, FOTA_BEGIN status={format_status_code(ack.status)}",
            )
        finally:
            ser_client.close()

        # Discover ESP32 over BT Classic for protocol interlock & negative tests
        found = await discover_bredr_vci_bluez(scan_timeout=8.0)
        if found is None:
            self.record("TC-004", "FR-001", "BR/EDR Discovery", False, "ESP32-OBD-VCI not found over BT Classic")
            return False
        self.target_mac, target_name, _ = found
        print(f"[INFO] Discovered VCI: {target_name} ({self.target_mac})")

        btc = LeanDpduBtClassicClient(address=self.target_mac)
        try:
            await btc.connect_bt_classic(scan_timeout=6.0)

            # --------------------------------------------------------------
            # TC-004: Active CLL Safety Interlock (FR-010)
            # --------------------------------------------------------------
            await btc.set_bus_mode(VCI_BUS_MODE_SIM_LOOPBACK)
            await btc.cll_create(cll_id=1, protocol_id=PDU_PROT_OBD_CAN)
            await btc.cll_connect(cll_id=1)
            ack_active_cll = await send_ota_command(
                btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 4096, 0)
            )
            _, evt_rpm = await btc.pdu_start_com_primitive(
                b"\x01\x0C", cll_id=1, can_id=encode_can_id(0x7DF, False)
            )
            res_rpm = btc.parse_result_event(evt_rpm)
            rpm_intact = ((res_rpm.pdu[2] << 8) | res_rpm.pdu[3]) / 4.0
            await btc.cll_destroy(cll_id=1)

            tc004_ok = (ack_active_cll.status == PDU_ERR_CLL_CONNECTED and rpm_intact > 0.0)
            self.record(
                "TC-004",
                "FR-010",
                "Reject FOTA_BEGIN While CLL 1 Online (0x03) Without Disrupting Diagnostics",
                tc004_ok,
                f"status={format_status_code(ack_active_cll.status)}, CLL1 RPM intact={rpm_intact:.1f}",
            )

            # --------------------------------------------------------------
            # TC-005: Invalid Size Boundaries & Duplicate Begin (FR-010)
            # --------------------------------------------------------------
            ack_zero = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 0, 0))
            ack_over = await send_ota_command(
                btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", EXPECTED_SLOT_SIZE + 1, 0)
            )
            ack_ok = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 4096, 0))
            ok_data = ack_payload(ack_ok) if ack_ok.status == PDU_STATUS_NOERROR else b""
            max_chunk, slot_sz = struct.unpack("<HI", ok_data[:6]) if len(ok_data) >= 6 else (0, 0)
            ack_dup = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 4096, 0))
            tc005_ok = (
                ack_zero.status == PDU_ERR_FOTA_FLASH
                and ack_over.status == PDU_ERR_FOTA_FLASH
                and ack_ok.status == PDU_STATUS_NOERROR
                and max_chunk == VCI_OTA_MAX_CHUNK_SIZE
                and slot_sz == EXPECTED_SLOT_SIZE
                and ack_dup.status == PDU_ERR_CLL_CONNECTED
            )
            self.record(
                "TC-005",
                "FR-010, AC-010.1",
                "FOTA_BEGIN Boundary Validation (0, >Slot, Valid 1024B/1.94MB, Duplicate Busy)",
                tc005_ok,
                f"zero={format_status_code(ack_zero.status)}, over={format_status_code(ack_over.status)}, "
                f"valid={format_status_code(ack_ok.status)} (chunk={max_chunk}B, slot=0x{slot_sz:X}), "
                f"dup={format_status_code(ack_dup.status)}",
            )

            # --------------------------------------------------------------
            # TC-006: Block Diagnostic Commands During Update Mode (FR-010)
            # --------------------------------------------------------------
            await btc.cll_create(cll_id=1, protocol_id=PDU_PROT_OBD_CAN)
            ack_conn_blk = await btc.send_and_recv_ack(PDU_CMD_CLL_CONNECT, b"", cll_id=1, cop_id=0)
            ack_cop_blk = await btc.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                b"\x02\x01\x01\x00\x00\xDF\x07\x00\x00\x01\x0C",
                cll_id=1,
                cop_id=1,
            )
            await btc.cll_destroy(cll_id=1)

            tc006_ok = (
                ack_conn_blk.status == PDU_ERR_CLL_CONNECTED
                and ack_cop_blk.status == PDU_ERR_CLL_CONNECTED
            )
            self.record(
                "TC-006",
                "FR-010",
                "Block CLL_CONNECT & START_COM_PRIMITIVE While Update Mode Active (0x03)",
                tc006_ok,
                f"CONNECT={format_status_code(ack_conn_blk.status)}, START_COP={format_status_code(ack_cop_blk.status)}",
            )

            # --------------------------------------------------------------
            # TC-007: Offset Mismatch, Oversize Chunk & Incomplete Verify (FR-010)
            # --------------------------------------------------------------
            ack_seq_bad = await send_ota_command(
                btc, PDU_CMD_FOTA_DATA, struct.pack("<I", 1024) + self.fw_bytes[:1024]
            )
            ack_chunk0 = await send_ota_command(
                btc, PDU_CMD_FOTA_DATA, struct.pack("<I", 0) + self.fw_bytes[:1024]
            )
            c0_data = ack_payload(ack_chunk0) if ack_chunk0.status == PDU_STATUS_NOERROR else b""
            next_off0 = struct.unpack("<I", c0_data[:4])[0] if len(c0_data) >= 4 else -1
            ack_oob = await send_ota_command(
                btc, PDU_CMD_FOTA_DATA, struct.pack("<I", 1024) + (b"\xAA" * 1025)
            )
            ack_incomp = await send_ota_command(
                btc, PDU_CMD_FOTA_VERIFY, (b"\x00" * VCI_OTA_ECDSA_SIG_LEN) + self.fw_sha256
            )

            tc007_ok = (
                ack_seq_bad.status == PDU_ERR_FOTA_OFFSET
                and ack_chunk0.status == PDU_STATUS_NOERROR
                and next_off0 == 1024
                and ack_oob.status == PDU_ERR_FOTA_FLASH
                and ack_incomp.status == PDU_ERR_AUTH_REQUIRED
            )
            self.record(
                "TC-007",
                "FR-010, AC-010.2, AC-010.5",
                "Offset Mismatch (0x06), Valid 1024B Chunk ACK, Oversize (0x07) & Incomplete Verify (0x05)",
                tc007_ok,
                f"seq_bad={format_status_code(ack_seq_bad.status)}, chunk0={format_status_code(ack_chunk0.status)} "
                f"(next={next_off0}), oob={format_status_code(ack_oob.status)}, "
                f"incomplete_verify={format_status_code(ack_incomp.status)}",
            )

            # --------------------------------------------------------------
            # TC-008: Corrupt SHA-256 on FOTA_VERIFY Leaves Firmware Intact
            # --------------------------------------------------------------
            sample_4k = self.fw_bytes[:4096]
            bad_sha = bytearray(hashlib.sha256(sample_4k).digest())
            bad_sha[0] ^= 0x01
            ack_b8 = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", len(sample_4k), 0))
            d8_ok = True
            for off in range(0, len(sample_4k), 1024):
                ad = await send_ota_command(btc, PDU_CMD_FOTA_DATA, struct.pack("<I", off) + sample_4k[off : off + 1024])
                if ad.status != PDU_STATUS_NOERROR:
                    d8_ok = False
            ack_c8 = await send_ota_command(
                btc, PDU_CMD_FOTA_VERIFY, (b"\x00" * VCI_OTA_ECDSA_SIG_LEN) + bytes(bad_sha)
            )
            diag_ok8, rpm8 = await verify_obd_rpm(btc, cll_id=1)

            tc008_ok = (
                ack_b8.status == PDU_STATUS_NOERROR
                and d8_ok
                and ack_c8.status == PDU_ERR_AUTH_REQUIRED
                and diag_ok8
            )
            self.record(
                "TC-008",
                "FR-010, AC-010.3",
                "1-Bit Corrupt SHA-256 Rejected on FOTA_VERIFY (0x05); Running Firmware Intact",
                tc008_ok,
                f"verify={format_status_code(ack_c8.status)}, post-reject diagnostics OK={diag_ok8} (RPM={rpm8:.1f})",
            )

            # --------------------------------------------------------------
            # TC-009: Clean FOTA_ABORT Restores Normal Diagnostics Immediately
            # --------------------------------------------------------------
            ack_b9 = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 4096, 0))
            ack_d9 = await send_ota_command(btc, PDU_CMD_FOTA_DATA, struct.pack("<I", 0) + sample_4k[:1024])
            ack_ab9 = await send_ota_command(btc, PDU_CMD_FOTA_ABORT, b"")
            diag_ok9, rpm9 = await verify_obd_rpm(btc, cll_id=1)

            tc009_ok = (
                ack_b9.status == PDU_STATUS_NOERROR
                and ack_d9.status == PDU_STATUS_NOERROR
                and ack_ab9.status == PDU_STATUS_NOERROR
                and diag_ok9
            )
            self.record(
                "TC-009",
                "FR-010, AC-010.4",
                "Clean Mid-Transfer FOTA_ABORT Immediately Restores Normal Diagnostics",
                tc009_ok,
                f"abort={format_status_code(ack_ab9.status)}, post-abort diagnostics OK={diag_ok9} (RPM={rpm9:.1f})",
            )

            # --------------------------------------------------------------
            # TC-010: Unexpected BT Disconnect Mid-Transfer Aborts & Recovers
            # --------------------------------------------------------------
            ack_b10 = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 4096, 0))
            ack_d10 = await send_ota_command(btc, PDU_CMD_FOTA_DATA, struct.pack("<I", 0) + sample_4k[:1024])
            await btc.close()
            await asyncio.sleep(1.2)

            btc = LeanDpduBtClassicClient(address=self.target_mac)
            await btc.connect_bt_classic(scan_timeout=6.0)
            diag_ok10, rpm10 = await verify_obd_rpm(btc, cll_id=1)
            ack_rebegin = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 4096, 0))
            ack_reabort = await send_ota_command(btc, PDU_CMD_FOTA_ABORT, b"")

            tc010_ok = (
                ack_b10.status == PDU_STATUS_NOERROR
                and ack_d10.status == PDU_STATUS_NOERROR
                and diag_ok10
                and ack_rebegin.status == PDU_STATUS_NOERROR
                and ack_reabort.status == PDU_STATUS_NOERROR
            )
            self.record(
                "TC-010",
                "FR-010",
                "Unexpected BT Disconnect Mid-Transfer Auto-Aborts & Allows Restart From Byte 0",
                tc010_ok,
                f"post-drop diagnostics OK={diag_ok10} (RPM={rpm10:.1f}), restart_begin={format_status_code(ack_rebegin.status)}",
            )

            # --------------------------------------------------------------
            # TC-011: 15s Inactivity Watchdog Auto-Aborts Stalled Session
            # --------------------------------------------------------------
            print("[WAIT] Testing 15s OTA inactivity timeout on live ESP32 (sleeping 16.5s)...")
            ack_b11 = await send_ota_command(btc, PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 4096, 0))
            ack_d11 = await send_ota_command(btc, PDU_CMD_FOTA_DATA, struct.pack("<I", 0) + sample_4k[:1024])
            await asyncio.sleep(16.5)
            diag_ok11, rpm11 = await verify_obd_rpm(btc, cll_id=1)

            tc011_ok = (
                ack_b11.status == PDU_STATUS_NOERROR
                and ack_d11.status == PDU_STATUS_NOERROR
                and diag_ok11
            )
            self.record(
                "TC-011",
                "FR-010",
                "15s Inactivity Watchdog Automatically Aborts Stalled Update Session",
                tc011_ok,
                f"post-timeout diagnostics OK={diag_ok11} (RPM={rpm11:.1f})",
            )
        finally:
            await btc.close()

        await asyncio.sleep(1.0)

        # ------------------------------------------------------------------
        # TC-012: Live End-to-End OTA over BT Classic SPP via Standalone CLI
        # (FR-001, AC-001.1, FR-004..008, FR-011, AC-011.2, FR-012, FR-013, NFR-001, NFR-004, NFR-007)
        # ------------------------------------------------------------------
        print("[LIVE] Starting full ~931 KB OTA over BT Classic SPP via pc_app/vci_fw_update.py...")
        rc_btc, out_btc, err_btc, wall_btc = run_cli(
            [
                "pc_app/vci_fw_update.py",
                str(FIRMWARE_BIN),
                "--transport",
                "bt-classic",
                "--address",
                self.target_mac,
            ],
            timeout=120.0,
        )
        m_xfer_btc = re.search(r"Transfer completed in ([0-9.]+)s \(([0-9.]+) KB/s\)", out_btc)
        xfer_btc_s = float(m_xfer_btc.group(1)) if m_xfer_btc else wall_btc
        rate_btc_kbps = float(m_xfer_btc.group(2)) if m_xfer_btc else 0.0
        self.btc_ota_elapsed_s = xfer_btc_s

        has_pre_ver_btc = "Current VCI FW" in out_btc
        has_progress_btc = bool(re.search(r"\[OTA\]\s+[0-9.]+%.*KB/s.*ETA", out_btc))
        has_verified_btc = "Verified VCI online!" in out_btc

        # Post-OTA BT Classic diagnostic verification (NFR-004 bond preservation, NFR-006 compat)
        await asyncio.sleep(1.0)
        vci_post_btc, tr_post_btc, _ = await connect_vci_auto(
            address=self.target_mac, transport="bt-classic"
        )
        try:
            ver_post_btc = await vci_post_btc.get_version_info()
            rpm_ok_btc, rpm_val_btc = await verify_obd_rpm(vci_post_btc, cll_id=1)
        finally:
            await vci_post_btc.close()

        tc012_ok = (
            rc_btc == 0
            and xfer_btc_s < 60.0
            and has_pre_ver_btc
            and has_progress_btc
            and has_verified_btc
            and rpm_ok_btc
        )
        self.record(
            "TC-012",
            "FR-001, AC-001.1, FR-004..008, FR-011..013, NFR-001, NFR-004, NFR-007",
            "Live End-to-End OTA (~931 KB) over BT Classic SPP via vci_fw_update.py",
            tc012_ok,
            f"exit_code={rc_btc}, transfer={xfer_btc_s:.2f}s (<60s), rate={rate_btc_kbps:.1f} KB/s, "
            f"wall={wall_btc:.2f}s, pre_ver={has_pre_ver_btc}, progress={has_progress_btc}, "
            f"verified={has_verified_btc}, post_FW={format_version_u32(ver_post_btc['fw_version'])}, "
            f"post_RPM={rpm_val_btc:.1f} ({tr_post_btc})",
        )
        if not tc012_ok:
            print("  [DEBUG BT Classic stdout]:", out_btc[-600:])
            print("  [DEBUG BT Classic stderr]:", err_btc[-600:])

        await asyncio.sleep(1.5)

        # ------------------------------------------------------------------
        # TC-013: Live End-to-End OTA over BLE GATT NUS via Integrated CLI
        # (FR-001, AC-001.2, FR-006..008, FR-011, AC-011.1, FR-012, FR-013, NFR-002, NFR-004, NFR-006, NFR-007)
        # ------------------------------------------------------------------
        print("[LIVE] Starting full ~931 KB OTA over BLE GATT NUS via pc_app/obd_scanner_app.py --update-fw...")
        rc_ble, out_ble, err_ble, wall_ble = run_cli(
            [
                "pc_app/obd_scanner_app.py",
                "--update-fw",
                str(FIRMWARE_BIN),
                "--transport",
                "ble",
            ],
            timeout=360.0,
        )
        m_xfer_ble = re.search(r"Transfer completed in ([0-9.]+)s \(([0-9.]+) KB/s\)", out_ble)
        xfer_ble_s = float(m_xfer_ble.group(1)) if m_xfer_ble else wall_ble
        rate_ble_kbps = float(m_xfer_ble.group(2)) if m_xfer_ble else 0.0
        self.ble_ota_elapsed_s = xfer_ble_s

        has_pre_ver_ble = "Current VCI FW" in out_ble
        has_progress_ble = bool(re.search(r"\[OTA\]\s+[0-9.]+%.*KB/s.*ETA", out_ble))
        has_verified_ble = "Verified VCI online!" in out_ble

        # Post-OTA BLE & BT Classic dual-transport regression check (NFR-006)
        await asyncio.sleep(1.0)
        vci_post_ble, tr_post_ble, _ = await connect_vci_auto(transport="ble")
        try:
            ver_post_ble = await vci_post_ble.get_version_info()
            rpm_ok_ble, rpm_val_ble = await verify_obd_rpm(vci_post_ble, cll_id=1)
        finally:
            await vci_post_ble.close()

        await asyncio.sleep(1.0)
        vci_reg_btc, tr_reg_btc, _ = await connect_vci_auto(
            address=self.target_mac, transport="bt-classic"
        )
        try:
            rpm_ok_reg_btc, rpm_val_reg_btc = await verify_obd_rpm(vci_reg_btc, cll_id=1)
        finally:
            await vci_reg_btc.close()

        tc013_ok = (
            rc_ble == 0
            and xfer_ble_s < 300.0
            and has_pre_ver_ble
            and has_progress_ble
            and has_verified_ble
            and rpm_ok_ble
            and rpm_ok_reg_btc
        )
        self.record(
            "TC-013",
            "FR-001, AC-001.2, FR-006..008, FR-011..013, NFR-002, NFR-004, NFR-006, NFR-007",
            "Live End-to-End OTA (~931 KB) over BLE GATT NUS via obd_scanner_app.py --update-fw + Post-OTA Regression",
            tc013_ok,
            f"exit_code={rc_ble}, transfer={xfer_ble_s:.2f}s (<300s), rate={rate_ble_kbps:.1f} KB/s, "
            f"wall={wall_ble:.2f}s, pre_ver={has_pre_ver_ble}, progress={has_progress_ble}, "
            f"verified={has_verified_ble}, post_FW={format_version_u32(ver_post_ble['fw_version'])}, "
            f"BLE_RPM={rpm_val_ble:.1f} ({tr_post_ble}), BTC_RPM={rpm_val_reg_btc:.1f} ({tr_reg_btc})",
        )
        if not tc013_ok:
            print("  [DEBUG BLE stdout]:", out_ble[-600:])
            print("  [DEBUG BLE stderr]:", err_ble[-600:])

        # Summary
        passed_cnt = sum(1 for _, _, _, ok, _ in self.results if ok)
        total_cnt = len(self.results)
        print("=" * 80)
        print(f"SUMMARY: {passed_cnt}/{total_cnt} SYSTEM HARDWARE TESTS PASSED")
        print(f"  BT Classic SPP OTA Transfer Time : {self.btc_ota_elapsed_s:.2f} s (target < 60 s)")
        print(f"  BLE GATT NUS OTA Transfer Time   : {self.ble_ota_elapsed_s:.2f} s (target < 300 s)")
        print("=" * 80)
        return passed_cnt == total_cnt


if __name__ == "__main__":
    suite = BtOtaSystemTestSuite()
    ok = asyncio.run(suite.run())
    sys.exit(0 if ok else 1)
