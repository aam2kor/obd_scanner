#!/usr/bin/env python3
"""
tests/test_can_dll_hardening.py — Live-Hardware Black-Box Verification Suite
for CAN Data-Link Layer Hardening migrated to Host–VCI ICD v1.1.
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
    CP_ADDRESSING_MODE,
    CP_BAUDRATE,
    CP_CAN_FILLER_BYTE,
    CP_CAN_FILLER_BYTE_HANDLING,
    CP_CAN_PHYS_REQ_ID,
    CP_CAN_RESP_USDT_ID,
    CP_P2_MAX,
    DPDU_ADDR_MODE_11B_NORMAL,
    DPDU_ADDR_MODE_29B_NORMAL_FIXED,
    DPDU_CAN_IDE_FLAG,
    LeanDpduSerialClient,
    PDU_CMD_SET_FILTER,
    PDU_CMD_START_COM_PRIMITIVE,
    PDU_COPST_EXECUTING,
    PDU_COPST_FINISHED,
    PDU_ERR_CLL_CONNECTED,
    PDU_ERR_EVT_PROT_ERR,
    PDU_ERR_INVALID_PARAMETERS,
    PDU_IT_ERROR,
    PDU_IT_RESULT,
    PDU_IT_STATUS,
    PDU_PROT_OBD_CAN,
    PDU_STATUS_NOERROR,
    PDU_SUB_CAN_BUS_OFF,
    VCI_BUS_MODE_PHYSICAL_CAN,
    VCI_BUS_MODE_SIM_LOOPBACK,
    encode_can_id,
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
        client.reset_vci_board()
        time.sleep(1.5)
        client.ser.reset_input_buffer()
        client.parser.reset()
        client._rx_queue.clear()

    def open_loopback_cll(self, client: LeanDpduSerialClient, cll_id: int = 1, set_mode: bool = True):
        if set_mode:
            assert client.set_bus_mode(VCI_BUS_MODE_SIM_LOOPBACK).status == PDU_STATUS_NOERROR
        assert client.cll_create(cll_id, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        assert client.cll_connect(cll_id).status == PDU_STATUS_NOERROR

    def wait_for_bus_off_error(self, client: LeanDpduSerialClient, timeout: float = 0.5):
        deadline = time.time() + timeout
        while time.time() < deadline:
            f = client.recv_frame(timeout=max(0.05, deadline - time.time()))
            if f.msg_type == PDU_IT_ERROR:
                err = client.parse_error_event(f)
                if err.error_code == PDU_ERR_EVT_PROT_ERR and err.vendor_subcode == PDU_SUB_CAN_BUS_OFF:
                    return f, err
        raise TimeoutError("Did not receive PDU_IT_ERROR (PROT_ERR / CAN_BUS_OFF)")

    def run(self) -> bool:
        print("=" * 80)
        print("ESP32-OBD-VCI — CAN Data-Link Layer Hardening (ICD v1.1) Live-Hardware Suite")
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
            for cid in range(1, 9):
                try:
                    client.cll_destroy(cid)
                except Exception:
                    pass
            client.close()

        passed = sum(1 for r in self.results if r[3])
        failed = sum(1 for r in self.results if not r[3])
        print("=" * 80)
        print(f"SUMMARY: {passed} passed, {failed} failed, {len(self.results)} total")
        print("=" * 80)
        return failed == 0

    def _test_fr001_safe_boot_and_standby(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)

        st = client.pdu_get_can_state()
        ok = (
            st["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
            and st["bus_mode"] == VCI_BUS_MODE_PHYSICAL_CAN
            and st["active_pass_filters"] == 0
        )
        self.record(
            "TC-001", "FR-001/NFR-004", "Good", ok,
            f"POR state={st['bus_state']}, mode={st['bus_mode']} (1=PHYSICAL_CAN), pass_filters={st['active_pass_filters']}"
        )

        ack_cop, _ = client.start_com_primitive(1, b"\x01\x0C")
        ack_bo = client.pdu_sim_inject_bus_off()
        st_after = client.pdu_get_can_state()
        ok = (
            ack_cop.status == PDU_ERR_INVALID_PARAMETERS
            and ack_bo.status == PDU_ERR_INVALID_PARAMETERS
            and st_after["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
        )
        self.record(
            "TC-002", "FR-001/AC-001.1", "Bad", ok,
            f"Offline START_COP={format_status_code(ack_cop.status)}, "
            f"offline SIM_BUS_OFF={format_status_code(ack_bo.status)}, state={st_after['bus_state']}"
        )

        self.open_loopback_cll(client, 1, set_mode=True)
        st_on = client.pdu_get_can_state()
        ok = (st_on["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL and st_on["baud_khz"] == 500)
        self.record("TC-003", "FR-001/AC-001.3", "Good", ok, f"state={st_on['bus_state']}, baud={st_on['baud_khz']}k")

        assert client.cll_create(2, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        assert client.cll_connect(2).status == PDU_STATUS_NOERROR
        client.cll_destroy(2)
        st_mid = client.pdu_get_can_state()

        t0 = time.perf_counter()
        client.cll_destroy(1)
        st_off1 = client.pdu_get_can_state()
        disc_ms = (time.perf_counter() - t0) * 1000.0
        ok = (
            st_mid["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL
            and st_off1["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
            and disc_ms <= 100.0
        )
        self.record("TC-004", "FR-001/AC-001.2", "Good", ok, f"mid={st_mid['bus_state']}, off={st_off1['bus_state']} ({disc_ms:.1f} ms)")

    def _test_fr002_bitrate_and_conflict(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        assert client.cll_create(1, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        baud_def = client.pdu_get_com_param(CP_BAUDRATE, cll_id=1)
        ack_500 = client.cll_connect(1)
        st_500 = client.pdu_get_can_state()
        client.cll_disconnect(1)
        ok = (
            baud_def == 500000
            and ack_500.status == PDU_STATUS_NOERROR
            and st_500["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL
            and st_500["bus_mode"] == VCI_BUS_MODE_PHYSICAL_CAN
            and st_500["baud_khz"] == 500
        )
        self.record("TC-005", "FR-002/AC-002.1", "Good", ok, f"default={baud_def}, state={st_500['bus_state']}, baud={st_500['baud_khz']}k")

        ack_set250 = client.pdu_set_com_param(CP_BAUDRATE, 250000, cll_id=1)
        ack_250 = client.cll_connect(1)
        st_250 = client.pdu_get_can_state()
        client.cll_disconnect(1)
        ok = (ack_set250.status == PDU_STATUS_NOERROR and ack_250.status == PDU_STATUS_NOERROR and st_250["baud_khz"] == 250)
        self.record("TC-006", "FR-002/AC-002.2", "Good", ok, f"Physical CAN 250k state={st_250['bus_state']}, baud={st_250['baud_khz']}k")

        client.pdu_set_com_param(CP_BAUDRATE, 500000, cll_id=1)
        assert client.set_bus_mode(VCI_BUS_MODE_SIM_LOOPBACK).status == PDU_STATUS_NOERROR
        assert client.cll_create(2, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        ack_bad_baud = client.pdu_set_com_param(CP_BAUDRATE, 333333, cll_id=2)
        client.pdu_set_com_param(CP_BAUDRATE, 250000, cll_id=2)
        assert client.cll_connect(1).status == PDU_STATUS_NOERROR
        ack_conflict = client.cll_connect(2)
        _, evt_rpm = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
        res_rpm = client.parse_result_event(evt_rpm)
        client.cll_destroy(2)
        client.cll_destroy(1)
        ok = (
            ack_bad_baud.status == PDU_ERR_INVALID_PARAMETERS
            and ack_conflict.status == PDU_ERR_CLL_CONNECTED
            and res_rpm.pdu[:2] == b"\x41\x0C"
        )
        self.record(
            "TC-007", "FR-002/AC-002.3", "Bad", ok,
            f"bad_baud={format_status_code(ack_bad_baud.status)}, conflict={format_status_code(ack_conflict.status)}"
        )

    def _test_fr003_comparam_filler_handling(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        all_defaults_ok = True
        for cll in range(1, 9):
            assert client.cll_create(cll, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
            h = client.pdu_get_com_param(CP_CAN_FILLER_BYTE_HANDLING, cll_id=cll)
            b = client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=cll)
            if h != 1 or b != 0xCC:
                all_defaults_ok = False
        self.record("TC-008", "FR-003/AC-003.1", "Good", all_defaults_ok, "Defaults handling=1, filler=0xCC on CLL 1..8")

        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 0, cll_id=1)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 1, cll_id=2)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0x55, cll_id=2)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xAA, cll_id=3)
        ok = (
            client.pdu_get_com_param(CP_CAN_FILLER_BYTE_HANDLING, cll_id=1) == 0
            and client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=2) == 0x55
            and client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=3) == 0xAA
        )
        self.record("TC-009", "FR-003/AC-003.2", "Good", ok, "Independent per-CLL filler config verified")

        ack_h2 = client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 2, cll_id=1)
        ack_b256 = client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0x100, cll_id=2)
        ok = (
            ack_h2.status == PDU_ERR_INVALID_PARAMETERS
            and ack_b256.status == PDU_ERR_INVALID_PARAMETERS
            and client.pdu_get_com_param(CP_CAN_FILLER_BYTE_HANDLING, cll_id=1) == 0
            and client.pdu_get_com_param(CP_CAN_FILLER_BYTE, cll_id=2) == 0x55
        )
        self.record("TC-010", "FR-003/AC-003.3", "Bad", ok, "Out-of-range filler params rejected with 0x02")
        for cll in range(1, 9):
            client.cll_destroy(cll)

    def _test_fr004_variable_dlc_and_padding(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        self.open_loopback_cll(client, 1, set_mode=True)

        _, evt_def = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
        client.parse_result_event(evt_def)
        _, rx1 = client.pdu_sim_get_last_rx()

        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xAA, cll_id=1)
        _, evt_aa = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
        client.parse_result_event(evt_aa)
        _, rx2 = client.pdu_sim_get_last_rx()
        ok = (rx1["last_dlc"] == 8 and rx1["last_filler_byte"] == 0xCC and rx2["last_dlc"] == 8 and rx2["last_filler_byte"] == 0xAA)
        self.record("TC-011", "FR-004/AC-004.1", "Good", ok, f"DLC=8 default=0x{rx1['last_filler_byte']:02X}, custom=0x{rx2['last_filler_byte']:02X}")

        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 0, cll_id=1)
        _, evt_sf2 = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
        client.parse_result_event(evt_sf2)
        _, rx_sf2 = client.pdu_sim_get_last_rx()
        _, evt_sf1 = client.start_com_primitive(1, b"\x04", can_id=encode_can_id(0x7DF, False))
        res_sf1 = client.parse_result_event(evt_sf1)
        _, rx_sf1 = client.pdu_sim_get_last_rx()
        ok = (rx_sf2["last_dlc"] == 3 and rx_sf1["last_dlc"] == 2 and res_sf1.pdu == b"\x44")
        self.record("TC-012", "FR-004/AC-004.2", "Good", ok, f"Unpadded SF DLCs: 2B->{rx_sf2['last_dlc']}, 1B->{rx_sf1['last_dlc']}")

        _, evt_vin = client.start_com_primitive(1, b"\x09\x02", can_id=encode_can_id(0x7DF, False))
        res_vin = client.parse_result_event(evt_vin)
        _, rx_fc_unpad = client.pdu_sim_get_last_rx()
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 1, cll_id=1)
        client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xCC, cll_id=1)
        _, evt_vin2 = client.start_com_primitive(1, b"\x09\x02", can_id=encode_can_id(0x7DF, False))
        client.parse_result_event(evt_vin2)
        _, rx_fc_pad = client.pdu_sim_get_last_rx()
        ok = (res_vin.pdu[3:].decode("ascii") == "1FAFP40411F192837" and rx_fc_unpad["last_dlc"] == 3 and rx_fc_pad["last_dlc"] == 8)
        self.record("TC-013", "FR-004/AC-004.3", "Good", ok, f"FC DLC unpad={rx_fc_unpad['last_dlc']}, pad={rx_fc_pad['last_dlc']}")

        client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 0, cll_id=1)
        client.start_com_primitive(1, b"\x2E\xF1\x901234567", can_id=encode_can_id(0x7E0, False))
        _, rx_cf_unpad = client.pdu_sim_get_last_rx()
        self.record("TC-014", "FR-004/AC-004.4", "Good", rx_cf_unpad["last_dlc"] == 5, f"Final CF DLC={rx_cf_unpad['last_dlc']}")

        assert client.cll_create(2, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, encode_can_id(0x610, False), cll_id=2)
        client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, encode_can_id(0x618, False), cll_id=2)
        client.pdu_set_com_param(CP_P2_MAX, 500, cll_id=2)
        assert client.cll_connect(2).status == PDU_STATUS_NOERROR

        rx_ok = True
        for mode in (0, 1):
            client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, mode, cll_id=2)
            cop_id = client.alloc_cop_id()
            ack_s = client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(b"\x01\x0D", can_id=encode_can_id(0x610, False)),
                cll_id=2,
                cop_id=cop_id,
            )
            assert ack_s.status == PDU_STATUS_NOERROR
            # Wait for COP_EXECUTING (honors ICD v1.1 CP_P3_PHYS=50ms) before injecting ECU RX frame
            exec_deadline = time.time() + 0.5
            while time.time() < exec_deadline:
                ef = client.recv_frame(timeout=0.5)
                if ef.cll_id == 2 and ef.cop_id == cop_id and ef.msg_type == PDU_IT_STATUS:
                    if client.parse_status_event(ef).status_code == PDU_COPST_EXECUTING:
                        break
            time.sleep(0.01)
            ack_inj, _ = client.pdu_sim_inject_rx_frame(0x618, is_extd=False, is_rtr=False, eval_now=False, data=bytes([0x03, 0x41, 0x0D, 0x55]))
            assert ack_inj.status == PDU_STATUS_NOERROR
            got_pdu = None
            deadline = time.time() + 1.0
            while time.time() < deadline:
                f = client.recv_frame(timeout=0.5)
                if f.cll_id == 2 and f.cop_id == cop_id:
                    if f.msg_type == PDU_IT_RESULT:
                        got_pdu = client.parse_result_event(f).pdu
                    elif f.msg_type == PDU_IT_STATUS and client.parse_status_event(f).status_code == PDU_COPST_FINISHED:
                        break
            if got_pdu != b"\x41\x0D\x55":
                rx_ok = False
        client.cll_destroy(2)
        client.cll_destroy(1)
        self.record("TC-015", "FR-004/AC-004.5", "Good", rx_ok, "Unpadded 4B SF RX reassembly verified")

    def _test_fr005_obd_and_rtr_ide_filtering(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        self.open_loopback_cll(client, 1, set_mode=True)

        st0 = client.pdu_get_can_state()
        ack_rtr, acc_rtr = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, is_rtr=True, eval_now=True)
        st1 = client.pdu_get_can_state()
        ok = (ack_rtr.status == PDU_STATUS_NOERROR and acc_rtr is False and st1["rx_dropped_rtr"] == st0["rx_dropped_rtr"] + 1)
        self.record("TC-016", "FR-005/AC-005.1", "Bad", ok, f"RTR=1 dropped={not acc_rtr}")

        _, acc_ide = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=True, is_rtr=False, eval_now=True)
        self.record("TC-017", "FR-005/AC-005.2", "Bad", acc_ide is False, f"29-bit 0x7E8 on 11-bit CLL accepted={acc_ide}")

        _, a_7e8 = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, eval_now=True)
        _, a_7ef = client.pdu_sim_inject_rx_frame(0x7EF, is_extd=False, eval_now=True)
        _, a_7e7 = client.pdu_sim_inject_rx_frame(0x7E7, is_extd=False, eval_now=True)
        _, a_7f0 = client.pdu_sim_inject_rx_frame(0x7F0, is_extd=False, eval_now=True)
        self.record("TC-018", "FR-005/AC-005.3", "Good/Bad", (a_7e8 and a_7ef and not a_7e7 and not a_7f0), f"0x7E8..0x7EF={a_7e8}/{a_7ef}")

        client.cll_disconnect(1)
        client.pdu_set_com_param(CP_ADDRESSING_MODE, DPDU_ADDR_MODE_29B_NORMAL_FIXED, cll_id=1)
        client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, encode_can_id(0x18DB33F1, True), cll_id=1)
        client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, encode_can_id(0x18DAF110, True), cll_id=1)
        assert client.cll_connect(1).status == PDU_STATUS_NOERROR
        _, a_29a = client.pdu_sim_inject_rx_frame(0x18DAF110, is_extd=True, eval_now=True)
        _, a_29b = client.pdu_sim_inject_rx_frame(0x18DAF1FF, is_extd=True, eval_now=True)
        _, a_29bad = client.pdu_sim_inject_rx_frame(0x18DAF210, is_extd=True, eval_now=True)
        _, a_11bad = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, eval_now=True)
        client.cll_destroy(1)
        self.record("TC-019", "FR-005/AC-005.4", "Good/Bad", (a_29a and a_29b and not a_29bad and not a_11bad), "29-bit OBD-II range verified")

    def _test_fr006_16_slot_pass_filters(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        self.open_loopback_cll(client, 1, set_mode=True)
        assert client.cll_create(2, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, encode_can_id(0x610, False), cll_id=2)
        client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, encode_can_id(0x612, False), cll_id=2)
        assert client.cll_connect(2).status == PDU_STATUS_NOERROR

        _, a_7e8 = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, eval_now=True)
        _, a_612 = client.pdu_sim_inject_rx_frame(0x612, is_extd=False, eval_now=True)
        _, a_613 = client.pdu_sim_inject_rx_frame(0x613, is_extd=False, eval_now=True)
        self.record("TC-020", "FR-006/AC-006.1", "Good", (a_7e8 and a_612 and not a_613), "OBD + Custom UDS coexistence verified")

        add_ok = True
        for i in range(8):
            ack = client.set_filter(1, i, True, DPDU_CAN_IDE_FLAG | 0x7FF, encode_can_id(0x500 + i, False))
            if ack.status != PDU_STATUS_NOERROR:
                add_ok = False
        for i in range(8):
            ack = client.set_filter(1, 8 + i, True, DPDU_CAN_IDE_FLAG | 0x1FFFFFFF, encode_can_id(0x18DA2000 + i, True))
            if ack.status != PDU_STATUS_NOERROR:
                add_ok = False
        st = client.pdu_get_can_state()
        _, a_std_hit = client.pdu_sim_inject_rx_frame(0x507, is_extd=False, eval_now=True)
        _, a_std_ide_miss = client.pdu_sim_inject_rx_frame(0x507, is_extd=True, eval_now=True)
        _, a_ext_hit = client.pdu_sim_inject_rx_frame(0x18DA2007, is_extd=True, eval_now=True)
        ok = (add_ok and st["active_pass_filters"] == 16 and a_std_hit and not a_std_ide_miss and a_ext_hit)
        self.record("TC-021", "FR-007/AC-007.1", "Good", ok, f"16 direct slots active={st['active_pass_filters']}")

        ack_oob = client.set_filter(1, 16, True, DPDU_CAN_IDE_FLAG | 0x7FF, encode_can_id(0x550, False))
        ack_cross = client.set_filter(2, 0, True, DPDU_CAN_IDE_FLAG | 0x7FF, encode_can_id(0x551, False))
        ack_bad_bits = client.send_and_recv_ack(
            PDU_CMD_SET_FILTER,
            payload=struct.pack("<BBII", 0, 1, DPDU_CAN_IDE_FLAG | 0x7FF, 0x00000800),
            cll_id=1,
        )
        ok = (
            ack_oob.status == PDU_ERR_INVALID_PARAMETERS
            and ack_cross.status == PDU_ERR_INVALID_PARAMETERS
            and ack_bad_bits.status == PDU_ERR_INVALID_PARAMETERS
        )
        self.record("TC-022", "FR-007/AC-007.2", "Bad", ok, "Slot 16, cross-CLL overwrite, and bad CAN ID bits rejected")

        assert client.set_filter(1, 0, False).status == PDU_STATUS_NOERROR
        _, a_500_after = client.pdu_sim_inject_rx_frame(0x500, is_extd=False, eval_now=True)
        client.cll_destroy(1)
        client.cll_destroy(2)
        st_end = client.pdu_get_can_state()
        ok = (not a_500_after and st_end["active_pass_filters"] == 0)
        self.record("TC-023", "FR-007/AC-007.4", "Good", ok, f"Disable & CLL_DESTROY cleared all slots (active={st_end['active_pass_filters']})")

    def _test_fr007_fr008_bus_off_and_recovery(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        self.open_loopback_cll(client, 1, set_mode=True)
        _, evt_w = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
        client.parse_result_event(evt_w)
        st_pre = client.pdu_get_can_state()

        t_bo = time.perf_counter()
        assert client.pdu_sim_inject_bus_off().status == PDU_STATUS_NOERROR
        _, err_bo = self.wait_for_bus_off_error(client, timeout=0.5)
        st_bo = client.pdu_get_can_state()
        ok = (err_bo.error_code == PDU_ERR_EVT_PROT_ERR and err_bo.vendor_subcode == PDU_SUB_CAN_BUS_OFF and st_bo["bus_state"] == CAN_BUS_STATE_BUS_OFF_BACKOFF)
        self.record("TC-024", "FR-009/AC-009.3", "Good", ok, f"Bus-Off 0x{err_bo.error_code:04X}/0x{err_bo.vendor_subcode:04X}")

        time.sleep(0.25)
        _, evt_tx_blk = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False), timeout=0.5)
        err_tx_blk = client.parse_error_event(evt_tx_blk) if evt_tx_blk and evt_tx_blk.msg_type == PDU_IT_ERROR else None
        ok = (err_tx_blk is not None and err_tx_blk.error_code == PDU_ERR_EVT_PROT_ERR and err_tx_blk.vendor_subcode == PDU_SUB_CAN_BUS_OFF)
        self.record("TC-025", "FR-009", "Bad", ok, "TX blocked during Bus-Off back-off")

        rec_ms = None
        while time.perf_counter() < t_bo + 2.0:
            st_poll = client.pdu_get_can_state()
            if st_poll["bus_state"] == CAN_BUS_STATE_ONLINE_NORMAL:
                rec_ms = (time.perf_counter() - t_bo) * 1000.0
                break
            time.sleep(0.01)
        _, evt_after = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
        res_after = client.parse_result_event(evt_after)
        ok = (rec_ms is not None and 1000.0 <= rec_ms <= 1150.0 and res_after.pdu[:2] == b"\x41\x0C")
        self.record("TC-026", "FR-008/NFR-001", "Good", ok, f"Recovered in {rec_ms:.1f} ms")
        client.cll_destroy(1)

    def _test_fr009_physical_can_guard(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        assert client.cll_create(1, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        assert client.cll_connect(1).status == PDU_STATUS_NOERROR
        ack_f002 = client.pdu_sim_inject_bus_off()
        ack_f003, _ = client.pdu_sim_get_last_rx()
        ack_f004, _ = client.pdu_sim_inject_rx_frame(0x7E8, is_extd=False, eval_now=True)
        client.cll_destroy(1)
        ok = (
            ack_f002.status == PDU_ERR_INVALID_PARAMETERS
            and ack_f003.status == PDU_ERR_INVALID_PARAMETERS
            and ack_f004.status == PDU_ERR_INVALID_PARAMETERS
        )
        self.record("TC-028", "FR-003", "Bad", ok, "Physical CAN rejects loopback-only 0xF002..0xF004")

    def _test_nfr004_latency_and_nfr006_stress(self, client: LeanDpduSerialClient):
        self.reset_and_sync(client)
        self.open_loopback_cll(client, 1, set_mode=True)
        latencies_ms = []
        for _ in range(15):
            t0 = time.perf_counter()
            assert client.pdu_set_com_param(CP_CAN_FILLER_BYTE, 0xCC, cll_id=1).status == PDU_STATUS_NOERROR
            latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            t1 = time.perf_counter()
            assert client.set_filter(1, 0, True, DPDU_CAN_IDE_FLAG | 0x7FF, encode_can_id(0x520, False)).status == PDU_STATUS_NOERROR
            latencies_ms.append((time.perf_counter() - t1) * 1000.0)
            t2 = time.perf_counter()
            assert client.set_filter(1, 0, False).status == PDU_STATUS_NOERROR
            latencies_ms.append((time.perf_counter() - t2) * 1000.0)
        max_ms = max(latencies_ms)
        self.record("TC-029", "NFR-001", "Good", max_ms < 20.0, f"max ACK latency={max_ms:.2f} ms (<20 ms)")
        client.cll_destroy(1)


if __name__ == "__main__":
    suite = CanDllHardeningTestSuite()
    sys.exit(0 if suite.run() else 1)
