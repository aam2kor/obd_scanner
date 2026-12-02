#!/usr/bin/env python3
"""
tests/test_can_dll_hardening.py — Live-Hardware Black-Box Verification Suite
for CAN Data-Link Layer Hardening (`can-dll-hardening`).

Maps 100% of FR-001..FR-009, AC-001.1..AC-009.4, and locally testable NFR-001..NFR-006
(both Good/positive and Bad/negative/boundary cases) strictly through public D-PDU
wire-protocol entrypoints (`pc_app/dpdu_client.py`) on the physical ESP32 board.
"""

import struct
import sys
import time
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "pc_app"))

from dpdu_client import (
    CAN_BUS_STATE_BUS_OFF_BACKOFF,
    CAN_BUS_STATE_OFFLINE_STANDBY,
    CAN_BUS_STATE_ONLINE_NORMAL,
    CP_ADDRESSING_TYPE,
    CP_BAUDRATE,
    CP_CAN_FILLER_BYTE,
    CP_CAN_FILLER_BYTE_HANDLING,
    CP_CAN_PHYS_REQ_ID,
    CP_CAN_RESP_USDT_ID,
    CP_P2_MAX_MS,
    DPDU_ADDR_FUNCTIONAL,
    DPDU_ADDR_PHYSICAL,
    LeanDpduSerialClient,
    PDU_CMD_FILTER_CTRL,
    PDU_CMD_START_COP,
    PDU_COPST_FINISHED,
    PDU_ERR_BAUDRATE_CONFLICT,
    PDU_ERR_CAN_BUS_OFF,
    PDU_ERR_COMM_PC_TO_VCI_OVERRUN,
    PDU_ERR_EVT_PROT_ERR,
    PDU_FLT_OP_START_PASS,
    PDU_IT_ERROR,
    PDU_IT_RESULT,
    PDU_IT_STATUS,
    PDU_STATUS_INVALID_ARG,
    PDU_STATUS_NOERROR,
    PDU_STATUS_NOT_CONN,
    VCI_BUS_MODE_PHYSICAL_CAN,
    VCI_BUS_MODE_SIM_LOOPBACK,
    format_status_code,
)


class CanDllHardeningTestSuite:
    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 115200):
        self.port = port
        self.baud = baud
        self.results: List[Tuple[str, str, str, bool, str]] = []
        self.metrics: dict = {}

    def record(self, tc_id: str, traces: str, polarity: str, passed: bool, details: str):
        tag = "PASS" if passed else "FAIL"
        self.results.append((tc_id, traces, polarity, passed, details))
        print(f"[{tag}] {tc_id} ({traces} | {polarity}): {details}")

    def reset_and_sync(self, client: LeanDpduSerialClient):
        """Hardware-reset ESP32 and wait for dual-mode BT+BLE boot logs to complete."""
        client.reset_vci_board()
        time.sleep(1.5)
        client.ser.reset_input_buffer()
        client.parser.reset()
        client._rx_queue.clear()

    def drain_async_frames(self, client: LeanDpduSerialClient, wait_s: float = 0.05) -> list:
        frames = []
        deadline = time.time() + wait_s
        while time.time() < deadline:
            try:
                frames.append(client.recv_frame(timeout=0.02))
            except TimeoutError:
                break
        return frames

    def wait_for_bus_off_error(self, client: LeanDpduSerialClient, timeout: float = 0.5):
        deadline = time.time() + timeout
        while time.time() < deadline:
            f = client.recv_frame(timeout=max(0.05, deadline - time.time()))
            if f.msg_type == PDU_IT_ERROR:
                err = client.parse_error_event(f)
                if err.error_code == PDU_ERR_EVT_PROT_ERR and err.vendor_subcode == PDU_ERR_CAN_BUS_OFF:
                    return f, err
        raise TimeoutError("Did not receive PDU_IT_ERROR (PROT_ERR / CAN_BUS_OFF)")

    def run(self) -> bool:
        print("=" * 80)
        print("ESP32-OBD-VCI — CAN Data-Link Layer Hardening Live-Hardware Test Suite")
        print("=" * 80)

        client = LeanDpduSerialClient(self.port, self.baud)
        try:
            self._test_fr001_safe_boot_and_standby(client)
            self._test_fr002_bitrate_and_conflict(client)
            self._test_fr003_comparam_filler_handling(client)
            self._test_fr004_variable_dlc_and_padding(client)
            self._test_fr005_obd_and_rtr_ide_filtering(client)
            self._test_fr006_16_slot_pass_filters(client)
            self._test_fr007_fr008_bus_off_and_recovery(client)
            self._test_fr009_physical_can_guard(client)
            self._test_nfr004_latency_and_nfr006_stress(client)
        finally:
            try:
                client.pdu_disconnect(cll_id=0)
            except Exception:
                pass
            client.close()

        passed = sum(1 for r in self.results if r[3])
        failed = sum(1 for r in self.results if not r[3])
        print("=" * 80)
        print(f"SUMMARY: {passed} passed, {failed} failed, {len(self.results)} total")
        print("=" * 80)
        return failed == 0

    # ------------------------------------------------------------------
    # FR-001 / NFR-002: Safe Boot & Offline Standby
    # ------------------------------------------------------------------
    def _test_fr001_safe_boot_and_standby(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)

        # TC-001 (Good): Safe boot -> OFFLINE_STANDBY
        st = client.pdu_get_can_state()
        ok = (st["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY and st["active_pass_filters"] == 0)
        self.record(
            "TC-001", "FR-001/AC-001.1", "Good", ok,
            f"POR state={st['bus_state']} (expected 0=OFFLINE_STANDBY), pass_filters={st['active_pass_filters']}"
        )

        # TC-002 (Bad): TX / Bus-Off injection rejected while OFFLINE_STANDBY
        ack_cop, _ = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        ack_bo = client.pdu_sim_inject_bus_off()
        st_after = client.pdu_get_can_state()
        ok = (
            ack_cop.status == PDU_STATUS_NOT_CONN
            and ack_bo.status == PDU_STATUS_INVALID_ARG
            and st_after["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
        )
        self.record(
            "TC-002", "FR-001/AC-001.1", "Bad", ok,
            f"Offline START_COP={format_status_code(ack_cop.status)}, "
            f"offline SIM_BUS_OFF={format_status_code(ack_bo.status)}, state={st_after['bus_state']}"
        )

        # TC-003 (Good): First CLL connect transitions to ONLINE_NORMAL
        ack_c1 = client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1)
        st_on = client.pdu_get_can_state()
        ok = (
            ack_c1.status == PDU_STATUS_NOERROR
            and st_on["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL
            and st_on["baud_khz"] == 500
        )
        self.record(
            "TC-003", "FR-001/AC-001.3", "Good", ok,
            f"Connect CLL 1 ack={format_status_code(ack_c1.status)}, state={st_on['bus_state']}, baud={st_on['baud_khz']}k"
        )

        # TC-004 (Good): Last CLL disconnect & PDUDestruct -> OFFLINE_STANDBY <= 100 ms (NFR-002)
        ack_c2 = client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=2)
        assert ack_c2.status == PDU_STATUS_NOERROR
        client.pdu_disconnect(cll_id=2)
        st_mid = client.pdu_get_can_state()

        t0 = time.perf_counter()
        client.pdu_disconnect(cll_id=1)
        st_off1 = client.pdu_get_can_state()
        disc_ms = (time.perf_counter() - t0) * 1000.0

        # Also verify PDUDestruct (cll_id=0)
        client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1)
        client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=2)
        t1 = time.perf_counter()
        client.pdu_disconnect(cll_id=0)
        st_off2 = client.pdu_get_can_state()
        destruct_ms = (time.perf_counter() - t1) * 1000.0

        self.metrics["nfr002_last_cll_disconnect_ms"] = round(disc_ms, 2)
        self.metrics["nfr002_pdudestruct_ms"] = round(destruct_ms, 2)
        ok = (
            st_mid["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL
            and st_off1["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
            and st_off2["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
            and disc_ms <= 100.0
            and destruct_ms <= 100.0
        )
        self.record(
            "TC-004", "FR-001/AC-001.2/NFR-002", "Good", ok,
            f"Mid state={st_mid['bus_state']}, last-CLL off={st_off1['bus_state']} ({disc_ms:.1f} ms), "
            f"PDUDestruct off={st_off2['bus_state']} ({destruct_ms:.1f} ms)"
        )

    # ------------------------------------------------------------------
    # FR-002: ISO Bit-Timing (500k / 250k) & Conflict Lock
    # ------------------------------------------------------------------
    def _test_fr002_bitrate_and_conflict(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)

        # TC-005 (Good): Default 500 kbps Physical CAN start & stop
        baud_def = client.pdu_get_com_param(CP_BAUDRATE, cll_id=1)
        ack_500 = client.pdu_connect(bus_mode=VCI_BUS_MODE_PHYSICAL_CAN, cll_id=1)
        st_500 = client.pdu_get_can_state()
        client.pdu_disconnect(cll_id=1)
        ok = (
            baud_def == 500000
            and ack_500.status == PDU_STATUS_NOERROR
            and st_500["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL
            and st_500["bus_mode"] == VCI_BUS_MODE_PHYSICAL_CAN
            and st_500["baud_khz"] == 500
        )
        self.record(
            "TC-005", "FR-002/AC-002.1", "Good", ok,
            f"Default CP_BAUDRATE={baud_def}, Physical CAN 500k state={st_500['bus_state']}, baud={st_500['baud_khz']}k"
        )

        # TC-006 (Good): 250 kbps Physical CAN start & stop
        ack_set250 = client.pdu_set_com_param(CP_BAUDRATE, 250000, cll_id=1)
        ack_250 = client.pdu_connect(bus_mode=VCI_BUS_MODE_PHYSICAL_CAN, cll_id=1)
        st_250 = client.pdu_get_can_state()
        client.pdu_disconnect(cll_id=1)
        ok = (
            ack_set250.status == PDU_STATUS_NOERROR
            and ack_250.status == PDU_STATUS_NOERROR
            and st_250["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL
            and st_250["baud_khz"] == 250
        )
        self.record(
            "TC-006", "FR-002/AC-002.2", "Good", ok,
            f"Physical CAN 250k state={st_250['bus_state']}, baud={st_250['baud_khz']}k"
        )

        # TC-007 (Bad): Conflicting bitrate on CLL 2 rejected with PDU_ERR_BAUDRATE_CONFLICT (0x05)
        client.pdu_set_com_param(CP_BAUDRATE, 500000, cll_id=1)
        ack_bad_baud = client.pdu_set_com_param(CP_BAUDRATE, 333333, cll_id=2)
        client.pdu_set_com_param(CP_BAUDRATE, 250000, cll_id=2)
        ack_c1 = client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1)
        ack_conflict = client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=2)
        _, evt_rpm = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        res_rpm = client.parse_result_event(evt_rpm)
        client.pdu_disconnect(cll_id=0)
        ok = (
            ack_c1.status == PDU_STATUS_NOERROR
            and ack_bad_baud.status == PDU_STATUS_INVALID_ARG
            and ack_conflict.status == PDU_ERR_BAUDRATE_CONFLICT
            and res_rpm.pdu[:2] == b"\x41\x0C"
        )
        self.record(
            "TC-007", "FR-002/AC-002.3", "Bad", ok,
            f"Invalid baud 333333={format_status_code(ack_bad_baud.status)}, "
            f"CLL 2 250k conflict={format_status_code(ack_conflict.status)}, CLL 1 01 0C={res_rpm.pdu.hex(' ').upper()}"
        )

    # ------------------------------------------------------------------
    # FR-003: Per-CLL CP_CanFillerByteHandling & CP_CanFillerByte
    # ------------------------------------------------------------------
    def _test_fr003_comparam_filler_handling(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)

        # TC-008 (Good): Defaults on all 8 CLLs
        all_defaults_ok = True
        for cll in range(1, 9):
            h = client.pdu_get_com_param(CP_CAN_FILLER_BYTE_HANDLING, cll_id=cll)
            b = client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=cll)
            if h != 1 or b != 0xCC:
                all_defaults_ok = False
        self.record(
            "TC-008", "FR-003/AC-003.1", "Good", all_defaults_ok,
            "Verified CP_CAN_FILLER_BYTE_HANDLING=1 and CP_CAN_FILLER_BYTE=0xCC across CLL 1..8"
        )

        # TC-009 (Good): Independent per-CLL configuration
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 0, cll_id=1)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 1, cll_id=2)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0x55, cll_id=2)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xAA, cll_id=3)
        c1_h = client.pdu_get_com_param(CP_CAN_FILLER_BYTE_HANDLING, cll_id=1)
        c1_b = client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=1)
        c2_h = client.pdu_get_com_param(CP_CAN_FILLER_BYTE_HANDLING, cll_id=2)
        c2_b = client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=2)
        c3_b = client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=3)
        ok = (c1_h == 0 and c1_b == 0xCC and c2_h == 1 and c2_b == 0x55 and c3_b == 0xAA)
        self.record(
            "TC-009", "FR-003/AC-003.2", "Good", ok,
            f"CLL1=({c1_h},0x{c1_b:02X}), CLL2=({c2_h},0x{c2_b:02X}), CLL3_filler=0x{c3_b:02X}"
        )

        # TC-010 (Bad): Out-of-range values rejected & prior values preserved
        ack_h2 = client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 2, cll_id=1)
        ack_hmax = client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 0xFFFFFFFF, cll_id=1)
        ack_b256 = client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0x100, cll_id=2)
        c1_h_after = client.pdu_get_com_param(CP_CAN_FILLER_BYTE_HANDLING, cll_id=1)
        c2_b_after = client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=2)
        ok = (
            ack_h2.status == PDU_STATUS_INVALID_ARG
            and ack_hmax.status == PDU_STATUS_INVALID_ARG
            and ack_b256.status == PDU_STATUS_INVALID_ARG
            and c1_h_after == 0
            and c2_b_after == 0x55
        )
        self.record(
            "TC-010", "FR-003/AC-003.3", "Bad", ok,
            f"handling=2->{format_status_code(ack_h2.status)}, handling=0xFFFFFFFF->{format_status_code(ack_hmax.status)}, "
            f"filler=0x100->{format_status_code(ack_b256.status)}, preserved=({c1_h_after}, 0x{c2_b_after:02X})"
        )

    # ------------------------------------------------------------------
    # FR-004 / FR-009: Padded DLC=8 vs Unpadded Variable DLC ISO-TP
    # ------------------------------------------------------------------
    def _test_fr004_variable_dlc_and_padding(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1).status == PDU_STATUS_NOERROR

        # TC-011 (Good): Default handling=1, filler=0xCC and custom filler=0xAA -> DLC=8
        _, evt_def = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        client.parse_result_event(evt_def)
        ack_rx1, rx1 = client.pdu_sim_get_last_rx()

        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 1, cll_id=1)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xAA, cll_id=1)
        _, evt_aa = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        client.parse_result_event(evt_aa)
        ack_rx2, rx2 = client.pdu_sim_get_last_rx()
        ok = (
            ack_rx1.status == PDU_STATUS_NOERROR
            and rx1["last_dlc"] == 8
            and rx1["last_filler_byte"] == 0xCC
            and ack_rx2.status == PDU_STATUS_NOERROR
            and rx2["last_dlc"] == 8
            and rx2["last_filler_byte"] == 0xAA
        )
        self.record(
            "TC-011", "FR-004/AC-004.1/FR-009/AC-009.3", "Good", ok,
            f"Default: DLC={rx1['last_dlc']} filler=0x{rx1['last_filler_byte']:02X}; "
            f"Custom 0xAA: DLC={rx2['last_dlc']} filler=0x{rx2['last_filler_byte']:02X}"
        )

        # TC-012 (Good): Unpadded SF (handling=0) -> DLC=3 for 2B SF, DLC=2 for 1B SF
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 0, cll_id=1)
        _, evt_sf2 = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        client.parse_result_event(evt_sf2)
        _, rx_sf2 = client.pdu_sim_get_last_rx()

        _, evt_sf1 = client.pdu_start_com_primitive(b"\x04", cll_id=1)
        res_sf1 = client.parse_result_event(evt_sf1)
        _, rx_sf1 = client.pdu_sim_get_last_rx()
        ok = (
            rx_sf2["last_dlc"] == 3
            and rx_sf1["last_dlc"] == 2
            and res_sf1.pdu == b"\x44"
        )
        self.record(
            "TC-012", "FR-004/AC-004.2/FR-009/AC-009.3", "Good", ok,
            f"Unpadded 2B SF (01 0C)->DLC={rx_sf2['last_dlc']}, 1B SF (04)->DLC={rx_sf1['last_dlc']}"
        )

        # TC-013 (Good): Unpadded Flow Control (FC) -> DLC=3 during Multi-Frame RX (09 02 VIN)
        _, evt_vin = client.pdu_start_com_primitive(b"\x09\x02", cll_id=1)
        res_vin = client.parse_result_event(evt_vin)
        _, rx_fc_unpad = client.pdu_sim_get_last_rx()

        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 1, cll_id=1)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xCC, cll_id=1)
        _, evt_vin2 = client.pdu_start_com_primitive(b"\x09\x02", cll_id=1)
        client.parse_result_event(evt_vin2)
        _, rx_fc_pad = client.pdu_sim_get_last_rx()
        ok = (
            res_vin.pdu[3:].decode("ascii") == "1FAFP40411F192837"
            and rx_fc_unpad["last_dlc"] == 3
            and rx_fc_pad["last_dlc"] == 8
            and rx_fc_pad["last_filler_byte"] == 0xCC
        )
        self.record(
            "TC-013", "FR-004/AC-004.3", "Good", ok,
            f"Unpadded FC DLC={rx_fc_unpad['last_dlc']}, Padded FC DLC={rx_fc_pad['last_dlc']} "
            f"filler=0x{rx_fc_pad['last_filler_byte']:02X}"
        )

        # TC-014 (Good): Unpadded 10-byte Multi-Frame TX -> FF DLC=8, Final CF DLC=5
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 0, cll_id=1)
        # 10-byte payload: 3B header (2E F1 90) + 7B data -> FF carries 6B, final CF carries 4B (DLC=5)
        pdu_10b = b"\x2E\xF1\x901234567"
        client.pdu_start_com_primitive(pdu_10b, cll_id=1)
        _, rx_cf_unpad = client.pdu_sim_get_last_rx()
        ok = (rx_cf_unpad["last_dlc"] == 5)
        self.record(
            "TC-014", "FR-004/AC-004.4", "Good", ok,
            f"10B Multi-Frame TX final CF DLC={rx_cf_unpad['last_dlc']} (expected 5)"
        )

        # TC-015 (Good): Unpadded variable-DLC RX accepted under both handling=0 and handling=1
        client.pdu_set_com_param(CP_ADDRESSING_TYPE, DPDU_ADDR_PHYSICAL, cll_id=2)
        client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, 0x610, cll_id=2)
        client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, 0x618, cll_id=2)
        client.pdu_set_com_param(CP_P2_MAX_MS, 500, cll_id=2)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=2).status == PDU_STATUS_NOERROR

        rx_ok = True
        rx_details = []
        for mode in (0, 1):
            client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, mode, cll_id=2)
            cop_id = client.alloc_cop_id()
            ack_s = client.send_and_recv_ack(
                PDU_CMD_START_COP,
                client.build_start_cop_payload(b"\x01\x0D", can_id=0x610),
                cll_id=2,
                cop_id=cop_id,
            )
            assert ack_s.status == PDU_STATUS_NOERROR
            time.sleep(0.02)
            # Inject unpadded 4-byte SF response [0x03, 0x41, 0x0D, 0x55] on 0x618
            ack_inj, _ = client.pdu_sim_inject_rx_frame(
                0x618, is_extd=False, is_rtr=False, eval_now=False, data=bytes([0x03, 0x41, 0x0D, 0x55])
            )
            assert ack_inj.status == PDU_STATUS_NOERROR
            got_pdu = None
            deadline = time.time() + 1.0
            while time.time() < deadline:
                f = client.recv_frame(timeout=0.5)
                if f.cll_id == 2 and f.cop_id == cop_id:
                    if f.msg_type == PDU_IT_RESULT:
                        got_pdu = client.parse_result_event(f).pdu
                    elif f.msg_type == PDU_IT_STATUS:
                        if client.parse_status_event(f).status_code == PDU_COPST_FINISHED:
                            break
            rx_details.append(f"mode={mode}:{got_pdu.hex(' ').upper() if got_pdu else 'NONE'}")
            if got_pdu != b"\x41\x0D\x55":
                rx_ok = False

        client.pdu_disconnect(cll_id=0)
        self.record(
            "TC-015", "FR-004/AC-004.5", "Good", rx_ok,
            f"Unpadded 4B SF RX reassembly -> {', '.join(rx_details)}"
        )

    # ------------------------------------------------------------------
    # FR-005 / FR-009: Data-Frame-Only & OBD-II 11-Bit / 29-Bit Filtering
    # ------------------------------------------------------------------
    def _test_fr005_obd_and_rtr_ide_filtering(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1).status == PDU_STATUS_NOERROR

        # TC-016 (Bad): RTR=1 always dropped
        st0 = client.pdu_get_can_state()
        ack_rtr, acc_rtr = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, is_rtr=True, eval_now=True)
        st1 = client.pdu_get_can_state()
        ok = (
            ack_rtr.status == PDU_STATUS_NOERROR
            and acc_rtr is False
            and st1["rx_dropped_rtr"] == st0["rx_dropped_rtr"] + 1
        )
        self.record(
            "TC-016", "FR-005/AC-005.1/FR-009/AC-009.4", "Bad", ok,
            f"RTR=1 on 0x7E8 accepted={acc_rtr}, rx_dropped_rtr: {st0['rx_dropped_rtr']}->{st1['rx_dropped_rtr']}"
        )

        # TC-017 (Bad): Strict IDE separation (29-bit 0x7E8 rejected on 11-bit CLL)
        st_b0 = client.pdu_get_can_state()
        ack_ide, acc_ide = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=True, is_rtr=False, eval_now=True)
        st_b1 = client.pdu_get_can_state()
        ok = (
            ack_ide.status == PDU_STATUS_NOERROR
            and acc_ide is False
            and st_b1["rx_dropped_filter"] == st_b0["rx_dropped_filter"] + 1
        )
        self.record(
            "TC-017", "FR-005/AC-005.2/FR-009/AC-009.4", "Bad", ok,
            f"IDE=1 on 0x7E8 accepted={acc_ide}, rx_dropped_filter: {st_b0['rx_dropped_filter']}->{st_b1['rx_dropped_filter']}"
        )

        # TC-018 (Good & Bad): 11-bit OBD-II range 0x7E8..0x7EF accepted; 0x7E7 / 0x7F0 dropped
        _, a_7e8 = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, is_rtr=False, eval_now=True)
        _, a_7ef = client.pdu_sim_inject_rx_frame(0x7EF, is_extd=False, is_rtr=False, eval_now=True)
        _, a_7e7 = client.pdu_sim_inject_rx_frame(0x7E7, is_extd=False, is_rtr=False, eval_now=True)
        _, a_7f0 = client.pdu_sim_inject_rx_frame(0x7F0, is_extd=False, is_rtr=False, eval_now=True)
        ok = (a_7e8 is True and a_7ef is True and a_7e7 is False and a_7f0 is False)
        self.record(
            "TC-018", "FR-005/AC-005.3/FR-009/AC-009.4", "Good/Bad", ok,
            f"11-bit OBD-II: 0x7E8={a_7e8}, 0x7EF={a_7ef}, 0x7E7={a_7e7}, 0x7F0={a_7f0}"
        )

        # TC-019 (Good & Bad): 29-bit OBD-II range 0x18DAF100..FF accepted; 0x18DAF210 & 11-bit 0x7E8 dropped
        client.pdu_disconnect(cll_id=1)
        client.pdu_set_com_param(CP_ADDRESSING_TYPE, DPDU_ADDR_FUNCTIONAL, cll_id=1)
        client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, 0x18DB33F1, cll_id=1)
        client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, 0x18DAF110, cll_id=1)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1).status == PDU_STATUS_NOERROR

        _, a_29a = client.pdu_sim_inject_rx_frame(0x18DAF110, is_extd=True, is_rtr=False, eval_now=True)
        _, a_29b = client.pdu_sim_inject_rx_frame(0x18DAF1FF, is_extd=True, is_rtr=False, eval_now=True)
        _, a_29bad = client.pdu_sim_inject_rx_frame(0x18DAF210, is_extd=True, is_rtr=False, eval_now=True)
        _, a_11bad = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, is_rtr=False, eval_now=True)
        client.pdu_disconnect(cll_id=0)
        ok = (a_29a is True and a_29b is True and a_29bad is False and a_11bad is False)
        self.record(
            "TC-019", "FR-005/AC-005.4/FR-009/AC-009.4", "Good/Bad", ok,
            f"29-bit OBD-II: 0x18DAF110={a_29a}, 0x18DAF1FF={a_29b}, 0x18DAF210={a_29bad}, 11-bit 0x7E8={a_11bad}"
        )

    # ------------------------------------------------------------------
    # FR-006: 16-Slot Dynamic PDU_FLT_PASS & OBD-II Coexistence
    # ------------------------------------------------------------------
    def _test_fr006_16_slot_pass_filters(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)

        # TC-020 (Good): OBD-II 11-bit (CLL 1) + Custom UDS 0x612 (CLL 2) coexist without blocking
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1).status == PDU_STATUS_NOERROR
        client.pdu_set_com_param(CP_ADDRESSING_TYPE, DPDU_ADDR_PHYSICAL, cll_id=2)
        client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, 0x610, cll_id=2)
        client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, 0x612, cll_id=2)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=2).status == PDU_STATUS_NOERROR

        _, a_7e8 = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, eval_now=True)
        _, a_612 = client.pdu_sim_inject_rx_frame(0x612, is_extd=False, eval_now=True)
        _, a_613 = client.pdu_sim_inject_rx_frame(0x613, is_extd=False, eval_now=True)
        _, evt_rpm = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        res_rpm = client.parse_result_event(evt_rpm)
        ok = (a_7e8 is True and a_612 is True and a_613 is False and res_rpm.pdu[:2] == b"\x41\x0C")
        self.record(
            "TC-020", "FR-006/AC-006.1", "Good", ok,
            f"Coexistence: 0x7E8={a_7e8}, 0x612={a_612}, 0x613={a_613}, CLL1 01 0C={res_rpm.pdu.hex(' ').upper()}"
        )

        # TC-021 (Good): Add 16 dynamic PDU_FLT_PASS slots (8x 11-bit + 8x 29-bit)
        handles = []
        add_ok = True
        for i in range(8):
            ack, h = client.pdu_filter_start_pass(0x500 + i, 0x7FF, is_extd=False, cll_id=1)
            if ack.status != PDU_STATUS_NOERROR or h is None:
                add_ok = False
            else:
                handles.append(h)
        for i in range(8):
            ack, h = client.pdu_filter_start_pass(0x18DA2000 + i, 0x1FFFFFFF, is_extd=True, cll_id=1)
            if ack.status != PDU_STATUS_NOERROR or h is None:
                add_ok = False
            else:
                handles.append(h)

        entries = client.pdu_filter_query(cll_id=0)
        st = client.pdu_get_can_state()
        _, a_std_hit = client.pdu_sim_inject_rx_frame(0x507, is_extd=False, eval_now=True)
        _, a_std_ide_miss = client.pdu_sim_inject_rx_frame(0x507, is_extd=True, eval_now=True)
        _, a_ext_hit = client.pdu_sim_inject_rx_frame(0x18DA2007, is_extd=True, eval_now=True)
        _, a_ext_miss = client.pdu_sim_inject_rx_frame(0x18DA2008, is_extd=True, eval_now=True)
        _, a_obd_still = client.pdu_sim_inject_rx_frame(0x7E9, is_extd=False, eval_now=True)
        ok = (
            add_ok
            and len(handles) == 16
            and len(set(handles)) == 16
            and len(entries) == 16
            and st["active_pass_filters"] == 16
            and a_std_hit is True
            and a_std_ide_miss is False
            and a_ext_hit is True
            and a_ext_miss is False
            and a_obd_still is True
        )
        self.record(
            "TC-021", "FR-006/AC-006.2", "Good", ok,
            f"16 slots added (unique={len(set(handles))}), query={len(entries)}, "
            f"0x507(11b)={a_std_hit}, 0x507(29b)={a_std_ide_miss}, 0x18DA2007={a_ext_hit}, "
            f"0x18DA2008={a_ext_miss}, OBD 0x7E9={a_obd_still}"
        )

        # TC-022 (Bad): 17th slot rejected with OVERRUN (0x03) + invalid filter arguments rejected
        ack_17, h_17 = client.pdu_filter_start_pass(0x550, 0x7FF, is_extd=False, cll_id=1)
        ack_bad_11, _ = client.pdu_filter_start_pass(0x800, 0x7FF, is_extd=False, cll_id=1)
        ack_bad_29, _ = client.pdu_filter_start_pass(0x20000000, 0x1FFFFFFF, is_extd=True, cll_id=1)
        ack_bad_ide = client.send_and_recv_ack(
            PDU_CMD_FILTER_CTRL,
            payload=struct.pack("<BBII", PDU_FLT_OP_START_PASS, 2, 0x500, 0x7FF),
            cll_id=1,
        )
        ack_bad_stop = client.pdu_filter_stop(99, cll_id=1)
        entries_after = client.pdu_filter_query(cll_id=0)
        ok = (
            ack_17.status == PDU_ERR_COMM_PC_TO_VCI_OVERRUN
            and h_17 is None
            and ack_bad_11.status == PDU_STATUS_INVALID_ARG
            and ack_bad_29.status == PDU_STATUS_INVALID_ARG
            and ack_bad_ide.status == PDU_STATUS_INVALID_ARG
            and ack_bad_stop.status == PDU_STATUS_INVALID_ARG
            and len(entries_after) == 16
        )
        self.record(
            "TC-022", "FR-006/AC-006.3", "Bad", ok,
            f"17th={format_status_code(ack_17.status)}, bad11={format_status_code(ack_bad_11.status)}, "
            f"bad29={format_status_code(ack_bad_29.status)}, badIDE={format_status_code(ack_bad_ide.status)}, "
            f"badStop={format_status_code(ack_bad_stop.status)}, intact={len(entries_after)}"
        )

        # TC-023 (Good): Stop individual slot, clear CLL 1 slots, and CLL 2 disconnect cleanup
        ack_rm = client.pdu_filter_stop(handles[0], cll_id=1)  # removes 0x500
        _, a_500_after = client.pdu_sim_inject_rx_frame(0x500, is_extd=False, eval_now=True)
        _, a_501_still = client.pdu_sim_inject_rx_frame(0x501, is_extd=False, eval_now=True)

        ack_clr = client.pdu_filter_clear(cll_id=1)
        entries_clr = client.pdu_filter_query(cll_id=0)

        # Add a slot owned by CLL 2 (0x620), verify accepted, then disconnect CLL 2 -> must reject 0x620 & 0x612
        ack_c2f, h_c2 = client.pdu_filter_start_pass(0x620, 0x7FF, is_extd=False, cll_id=2)
        _, a_620_before = client.pdu_sim_inject_rx_frame(0x620, is_extd=False, eval_now=True)
        client.pdu_disconnect(cll_id=2)
        _, a_620_after = client.pdu_sim_inject_rx_frame(0x620, is_extd=False, eval_now=True)
        _, a_612_after = client.pdu_sim_inject_rx_frame(0x612, is_extd=False, eval_now=True)
        entries_end = client.pdu_filter_query(cll_id=0)
        client.pdu_disconnect(cll_id=0)
        ok = (
            ack_rm.status == PDU_STATUS_NOERROR
            and a_500_after is False
            and a_501_still is True
            and ack_clr.status == PDU_STATUS_NOERROR
            and len(entries_clr) == 0
            and ack_c2f.status == PDU_STATUS_NOERROR
            and h_c2 is not None
            and a_620_before is True
            and a_620_after is False
            and a_612_after is False
            and len(entries_end) == 0
        )
        self.record(
            "TC-023", "FR-006/AC-006.4", "Good", ok,
            f"STOP(0x500)->{a_500_after} (0x501={a_501_still}), CLEAR->count={len(entries_clr)}, "
            f"CLL2 disc: 0x620 {a_620_before}->{a_620_after}, 0x612->{a_612_after}, final_slots={len(entries_end)}"
        )

    # ------------------------------------------------------------------
    # FR-007 / FR-008 / NFR-001: Bus-Off Reporting & >= 1,000 ms Auto-Recovery
    # ------------------------------------------------------------------
    def _test_fr007_fr008_bus_off_and_recovery(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1).status == PDU_STATUS_NOERROR

        # Warm up 01 0C so rx_count baseline is known
        _, evt_w = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        client.parse_result_event(evt_w)
        st_pre = client.pdu_get_can_state()
        _, rx_pre = client.pdu_sim_get_last_rx()

        # TC-024 (Good): Bus-Off injection -> immediate 0x83 PDU_IT_ERROR (0x0002 / 0x0003) & BUS_OFF_BACKOFF
        t_bo = time.perf_counter()
        ack_bo = client.pdu_sim_inject_bus_off()
        _, err_bo = self.wait_for_bus_off_error(client, timeout=0.5)
        st_bo = client.pdu_get_can_state()
        ok = (
            ack_bo.status == PDU_STATUS_NOERROR
            and err_bo.error_code == PDU_ERR_EVT_PROT_ERR
            and err_bo.vendor_subcode == PDU_ERR_CAN_BUS_OFF
            and err_bo.timestamp_us > 0
            and st_bo["bus_state"] == CAN_BUS_STATE_BUS_OFF_BACKOFF
            and st_bo["bus_off_count"] == st_pre["bus_off_count"] + 1
        )
        self.record(
            "TC-024", "FR-007/AC-007.1/FR-009/AC-009.1", "Good", ok,
            f"Bus-Off err=0x{err_bo.error_code:04X}/0x{err_bo.vendor_subcode:04X} ts={err_bo.timestamp_us}us, "
            f"state={st_bo['bus_state']}, bus_off_count={st_bo['bus_off_count']}"
        )

        # TC-025 (Bad): TX blocked during < 1,000 ms back-off window -> COP fails with PROT_ERR/BUS_OFF
        time.sleep(0.25)
        ack_tx_blk, evt_tx_blk = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1, timeout=0.5)
        err_tx_blk = client.parse_error_event(evt_tx_blk) if evt_tx_blk and evt_tx_blk.msg_type == PDU_IT_ERROR else None
        _, rx_during = client.pdu_sim_get_last_rx()
        st_mid_bo = client.pdu_get_can_state()
        elapsed_mid_ms = (time.perf_counter() - t_bo) * 1000.0
        ok = (
            ack_tx_blk.status == PDU_STATUS_NOERROR
            and err_tx_blk is not None
            and err_tx_blk.error_code == PDU_ERR_EVT_PROT_ERR
            and err_tx_blk.vendor_subcode == PDU_ERR_CAN_BUS_OFF
            and rx_during["rx_count"] == rx_pre["rx_count"]
            and st_mid_bo["bus_state"] == CAN_BUS_STATE_BUS_OFF_BACKOFF
            and elapsed_mid_ms < 1000.0
        )
        self.record(
            "TC-025", "FR-007/AC-007.2/FR-008/AC-008.1", "Bad", ok,
            f"At {elapsed_mid_ms:.0f} ms: COP err=0x{err_tx_blk.error_code:04X}/0x{err_tx_blk.vendor_subcode:04X}, "
            f"ECU rx_count unchanged ({rx_pre['rx_count']}->{rx_during['rx_count']}), state={st_mid_bo['bus_state']}"
        )

        # TC-026 (Good): Auto-recovery in 1,000..1,100 ms (NFR-001) + 01 0C succeeds without reconnect
        rec_ms = None
        deadline = t_bo + 2.0
        while time.perf_counter() < deadline:
            st_poll = client.pdu_get_can_state()
            if st_poll["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL:
                rec_ms = (time.perf_counter() - t_bo) * 1000.0
                break
            time.sleep(0.01)

        _, evt_after = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
        res_after = client.parse_result_event(evt_after)
        rpm_after = ((res_after.pdu[2] << 8) | res_after.pdu[3]) / 4.0

        # Verify repeated Bus-Off also recovers cleanly
        t_bo2 = time.perf_counter()
        assert client.pdu_sim_inject_bus_off().status == PDU_STATUS_NOERROR
        _, err_bo2 = self.wait_for_bus_off_error(client, timeout=0.5)
        rec2_ms = None
        while time.perf_counter() < t_bo2 + 2.0:
            st_poll2 = client.pdu_get_can_state()
            if st_poll2["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL:
                rec2_ms = (time.perf_counter() - t_bo2) * 1000.0
                break
            time.sleep(0.01)

        self.metrics["nfr001_bus_off_recovery_ms"] = round(rec_ms, 2) if rec_ms else None
        self.metrics["nfr001_bus_off_recovery2_ms"] = round(rec2_ms, 2) if rec2_ms else None
        ok = (
            rec_ms is not None
            and 1000.0 <= rec_ms <= 1100.0
            and st_poll["recovery_count"] == st_pre["recovery_count"] + 1
            and rpm_after == 1726.0
            and err_bo2.vendor_subcode == PDU_ERR_CAN_BUS_OFF
            and rec2_ms is not None
            and 1000.0 <= rec2_ms <= 1100.0
            and st_poll2["recovery_count"] == st_pre["recovery_count"] + 2
        )
        self.record(
            "TC-026", "FR-008/AC-008.2/NFR-001", "Good", ok,
            f"Recovery #1={rec_ms:.1f} ms (1000..1100 ms), 01 0C={rpm_after:.1f} RPM (no reconnect), "
            f"Recovery #2={rec2_ms:.1f} ms, recovery_count={st_poll2['recovery_count']}"
        )

        # TC-027 (Good): Disconnect all CLLs during back-off cancels recovery cleanly into OFFLINE_STANDBY
        rec_before_cancel = st_poll2["recovery_count"]
        assert client.pdu_sim_inject_bus_off().status == PDU_STATUS_NOERROR
        self.wait_for_bus_off_error(client, timeout=0.5)
        t_disc = time.perf_counter()
        client.pdu_disconnect(cll_id=1)
        st_cancel = client.pdu_get_can_state()
        cancel_ms = (time.perf_counter() - t_disc) * 1000.0
        time.sleep(1.15)
        st_later = client.pdu_get_can_state()
        ok = (
            st_cancel["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
            and cancel_ms <= 100.0
            and st_later["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
            and st_later["recovery_count"] == rec_before_cancel
        )
        self.record(
            "TC-027", "FR-008/AC-008.3/NFR-002", "Good", ok,
            f"Disconnect during back-off -> OFFLINE_STANDBY in {cancel_ms:.1f} ms; "
            f"after 1.15 s state={st_later['bus_state']}, recovery_count unchanged ({st_later['recovery_count']})"
        )

    # ------------------------------------------------------------------
    # FR-009: Physical-CAN Guard for Loopback-Only IOCTLs
    # ------------------------------------------------------------------
    def _test_fr009_physical_can_guard(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_PHYSICAL_CAN, baud_khz=500, cll_id=1).status == PDU_STATUS_NOERROR

        st_before = client.pdu_get_can_state()
        ack_f002 = client.pdu_sim_inject_bus_off()
        ack_f003, rx_f003 = client.pdu_sim_get_last_rx()
        ack_f004, acc_f004 = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, eval_now=True)
        st_after = client.pdu_get_can_state()
        client.pdu_disconnect(cll_id=1)

        ok = (
            ack_f002.status == PDU_STATUS_INVALID_ARG
            and ack_f003.status == PDU_STATUS_INVALID_ARG
            and rx_f003 is None
            and ack_f004.status == PDU_STATUS_INVALID_ARG
            and acc_f004 is None
            and st_before["bus_mode"] == VCI_BUS_MODE_PHYSICAL_CAN
            and st_after["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL
            and st_after["bus_off_count"] == st_before["bus_off_count"]
        )
        self.record(
            "TC-028", "FR-009/AC-009.2", "Bad", ok,
            f"Physical CAN guard: 0xF002={format_status_code(ack_f002.status)}, "
            f"0xF003={format_status_code(ack_f003.status)}, 0xF004={format_status_code(ack_f004.status)}, "
            f"state={st_after['bus_state']}"
        )

    # ------------------------------------------------------------------
    # NFR-004 (< 20 ms ACK/NACK) & NFR-006 (Burst Filter Stress)
    # ------------------------------------------------------------------
    def _test_nfr004_latency_and_nfr006_stress(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        assert client.pdu_connect(bus_mode=VCI_BUS_MODE_SIM_LOOPBACK, cll_id=1).status == PDU_STATUS_NOERROR

        # TC-029 (Good): Synchronous 0x80 ACK/NACK latency < 20 ms over UART
        latencies_ms = []
        for i in range(15):
            t0 = time.perf_counter()
            ack = client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xCC, cll_id=1)
            latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            assert ack.status == PDU_STATUS_NOERROR

            t1 = time.perf_counter()
            val = client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=1)
            latencies_ms.append((time.perf_counter() - t1) * 1000.0)
            assert val == 0xCC

            t2 = time.perf_counter()
            ack_f, h = client.pdu_filter_start_pass(0x520, 0x7FF, is_extd=False, cll_id=1)
            latencies_ms.append((time.perf_counter() - t2) * 1000.0)
            assert ack_f.status == PDU_STATUS_NOERROR and h is not None

            t3 = time.perf_counter()
            ack_s = client.pdu_filter_stop(h, cll_id=1)
            latencies_ms.append((time.perf_counter() - t3) * 1000.0)
            assert ack_s.status == PDU_STATUS_NOERROR

        avg_ms = sum(latencies_ms) / len(latencies_ms)
        max_ms = max(latencies_ms)
        self.metrics["nfr004_uart_avg_ms"] = round(avg_ms, 2)
        self.metrics["nfr004_uart_max_ms"] = round(max_ms, 2)
        ok = (max_ms < 20.0)
        self.record(
            "TC-029", "NFR-004", "Good", ok,
            f"60 sync ACK cmds over UART: avg={avg_ms:.2f} ms, max={max_ms:.2f} ms (limit < 20 ms)"
        )

        # TC-030 (Good): Burst filter stress with all 16 slots populated + 20 back-to-back OBD-II queries
        for i in range(16):
            ack, _ = client.pdu_filter_start_pass(0x400 + i, 0x7FF, is_extd=False, cll_id=1)
            assert ack.status == PDU_STATUS_NOERROR

        st0 = client.pdu_get_can_state()
        exp_acc = 0
        exp_rtr = 0
        exp_drop = 0
        for i in range(25):
            _, a1 = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, is_rtr=True, eval_now=True)
            assert a1 is False
            exp_rtr += 1
            _, a2 = client.pdu_sim_inject_rx_frame(0x300 + i, is_extd=False, is_rtr=False, eval_now=True)
            assert a2 is False
            exp_drop += 1
            _, a3 = client.pdu_sim_inject_rx_frame(0x400 + (i % 16), is_extd=False, is_rtr=False, eval_now=True)
            assert a3 is True
            exp_acc += 1
            _, a4 = client.pdu_sim_inject_rx_frame(0x7E8 + (i % 8), is_extd=False, is_rtr=False, eval_now=True)
            assert a4 is True
            exp_acc += 1

        st1 = client.pdu_get_can_state()
        obd_ok = 0
        for _ in range(20):
            _, evt = client.pdu_start_com_primitive(b"\x01\x0C", cll_id=1)
            res = client.parse_result_event(evt)
            if res.pdu[:2] == b"\x41\x0C":
                obd_ok += 1

        client.pdu_disconnect(cll_id=0)
        ok = (
            st1["rx_dropped_rtr"] - st0["rx_dropped_rtr"] == exp_rtr
            and st1["rx_dropped_filter"] - st0["rx_dropped_filter"] == exp_drop
            and st1["rx_accepted"] - st0["rx_accepted"] == exp_acc
            and obd_ok == 20
        )
        self.record(
            "TC-030", "NFR-006", "Good", ok,
            f"100-frame burst under 16 slots: acc={st1['rx_accepted']-st0['rx_accepted']}/{exp_acc}, "
            f"rtr_drop={st1['rx_dropped_rtr']-st0['rx_dropped_rtr']}/{exp_rtr}, "
            f"flt_drop={st1['rx_dropped_filter']-st0['rx_dropped_filter']}/{exp_drop}, OBD 01 0C={obd_ok}/20"
        )


if __name__ == "__main__":
    suite = CanDllHardeningTestSuite()
    success = suite.run()
    sys.exit(0 if success else 1)
