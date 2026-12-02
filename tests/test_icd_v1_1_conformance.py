#!/usr/bin/env python3
"""
tests/test_icd_v1_1_conformance.py — Comprehensive Live-Hardware Black-Box Conformance Suite
for Host–VCI ICD v1.1 (FR-001 through FR-011, NFR-001, NFR-004, and CR-001 32-bit FF_DL).

Executes strictly through the public USB-UART0 ICD v1.1 wire protocol against physical ESP32-OBD-VCI.
"""

import struct
import sys
import time
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "pc_app"))

from dpdu_client import (
    CAN_BUS_STATE_OFFLINE_STANDBY,
    CP_ADDRESSING_MODE,
    CP_AR,
    CP_AS,
    CP_BAUDRATE,
    CP_BLE_ATT_MTU,
    CP_BLOCK_SIZE,
    CP_BLOCK_SIZE_OVERRIDE,
    CP_BS,
    CP_BTC_ACTIVE_TRANSPORT,
    CP_CAN_FILLER_BYTE,
    CP_CAN_FILLER_BYTE_HANDLING,
    CP_CAN_FUNC_REQ_EXT_ADDR,
    CP_CAN_FUNC_REQ_ID,
    CP_CAN_PHYS_REQ_EXT_ADDR,
    CP_CAN_PHYS_REQ_ID,
    CP_CAN_RESP_USDT_EXT_ADDR,
    CP_CAN_RESP_USDT_ID,
    CP_CR,
    CP_KLINE_ECU_ADDRESS,
    CP_P2_MAX,
    CP_P2_STAR,
    CP_P3_FUNC,
    CP_P3_PHYS,
    CP_RC78_COMPLETION_TIMEOUT,
    CP_RC78_HANDLING,
    CP_ST_MIN,
    CP_ST_MIN_OVERRIDE,
    CP_TESTER_PRESENT_ADDR_MODE,
    CP_TESTER_PRESENT_CYCLE_TIME,
    CP_TESTER_PRESENT_HANDLING,
    CP_TESTER_PRESENT_MESSAGE,
    CP_TESTER_PRESENT_REQ_RSP,
    CP_WFT_MAX,
    DPDU_ADDR_MODE_29B_NORMAL_FIXED,
    DPDU_CAN_IDE_FLAG,
    DpduFrame,
    LeanDpduSerialClient,
    PDU_CLLST_COMM_STARTED,
    PDU_CLLST_OFFLINE,
    PDU_CLLST_ONLINE,
    PDU_CMD_AUTH_CHECK,
    PDU_CMD_AUTH_START,
    PDU_CMD_CLL_CONNECT,
    PDU_CMD_CLL_CREATE,
    PDU_CMD_CLL_DESTROY,
    PDU_CMD_FOTA_BEGIN,
    PDU_CMD_GET_COM_PARAM,
    PDU_CMD_GET_STATUS,
    PDU_CMD_MOD_GET_VERSION,
    PDU_CMD_MOD_IOCTL,
    PDU_CMD_SET_FILTER,
    PDU_CMD_START_COM_PRIMITIVE,
    PDU_COPST_CANCELLED,
    PDU_COPST_EXECUTING,
    PDU_COPST_FINISHED,
    PDU_COPST_IDLE,
    PDU_ERR_AUTH_REQUIRED,
    PDU_ERR_CLL_CONNECTED,
    PDU_ERR_COMM_PC_TO_VCI_OVERRUN,
    PDU_ERR_EVT_PROT_ERR,
    PDU_ERR_EVT_RX_ERROR,
    PDU_ERR_EVT_RX_TIMEOUT,
    PDU_ERR_FCT_NOT_SUPPORTED,
    PDU_ERR_INVALID_PARAMETERS,
    PDU_IOCTL_FAST_INIT,
    PDU_IOCTL_FIVE_BAUD_INIT,
    PDU_IOCTL_SET_BUS_MODE,
    PDU_IT_ERROR,
    PDU_IT_RESULT,
    PDU_IT_STATUS,
    PDU_PRIM_SEND,
    PDU_PRIM_SENDRECV,
    PDU_PROT_ISO9141_KLINE,
    PDU_PROT_KWP_CAN,
    PDU_PROT_KWP_KLINE,
    PDU_PROT_OBD_CAN,
    PDU_PROT_UDS_CAN,
    PDU_STATUS_NOERROR,
    PDU_SUB_CAN_N_BS,
    PDU_SUB_CAN_N_CR,
    PDU_SUB_CAN_RX_OVFLW_DL,
    PDU_SUB_CAN_WRONG_SN,
    PDU_SUB_NONE,
    VCI_BUS_MODE_PHYSICAL_CAN,
    VCI_BUS_MODE_SIM_LOOPBACK,
    ack_payload,
    encode_can_id,
)


class IcdV11ConformanceSuite:
    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 115200):
        self.port = port
        self.baud = baud
        self.results: List[Tuple[str, bool, str]] = []
        self.ack_latencies_ms: List[float] = []

    def record(self, name: str, ok: bool, detail: str):
        self.results.append((name, ok, detail))
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")

    def drain_rx(self, client: LeanDpduSerialClient, window: float = 0.06):
        while True:
            try:
                client.recv_frame(timeout=window)
            except TimeoutError:
                break

    def wait_cop_executing(self, client: LeanDpduSerialClient, cll_id: int, cop_id: int, timeout: float = 0.5):
        deadline = time.time() + timeout
        while time.time() < deadline:
            f = client.recv_frame(timeout=max(0.05, deadline - time.time()))
            if f.cll_id == cll_id and f.cop_id == cop_id and f.msg_type == PDU_IT_STATUS:
                if client.parse_status_event(f).status_code == PDU_COPST_EXECUTING:
                    return
        raise TimeoutError(f"Timed out waiting for COP_EXECUTING (cll={cll_id}, cop={cop_id})")

    def run(self) -> bool:
        client = LeanDpduSerialClient(self.port, self.baud)
        try:
            client.reset_vci_board()
            time.sleep(1.5)
            client.ser.reset_input_buffer()
            client.parser.reset()
            client._rx_queue.clear()

            # ------------------------------------------------------------------
            # 1. FR-002 / NFR-004: SafeBoot + MOD_GET_VERSION (Good & Bad)
            # ------------------------------------------------------------------
            t0 = time.perf_counter()
            can_st = client.pdu_get_can_state()
            self.ack_latencies_ms.append((time.perf_counter() - t0) * 1000.0)

            t0 = time.perf_counter()
            ack_ver = client.send_and_recv_ack(PDU_CMD_MOD_GET_VERSION, cll_id=0, cop_id=0)
            self.ack_latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            ver = client.mod_get_version()
            expected_sn = ver["controller_uid"].hex().upper()
            self.record(
                "TC-ICD-001 FR-002/NFR-004 Good SafeBoot + MOD_GET_VERSION (40B)",
                can_st["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY
                and can_st["bus_mode"] == VCI_BUS_MODE_PHYSICAL_CAN
                and len(ack_ver.payload) == 40
                and ver["vendor"] == "OpenVCI"
                and ver["serial"] == expected_sn
                and len(ver["serial"]) == 12
                and ver["fw_version"] == (2, 1, 0)
                and ver["hw_version"] == (1, 0, 0)
                and ver["uid_len"] == 6,
                f"len={len(ack_ver.payload)}B, vendor={ver['vendor']}, sn={ver['serial']}, fw={ver['fw_version']}, mode={can_st['bus_mode']}",
            )

            a_ver_bad_cll = client.send_and_recv_ack(PDU_CMD_MOD_GET_VERSION, cll_id=1, cop_id=0)
            a_ver_bad_len = client.send_and_recv_ack(PDU_CMD_MOD_GET_VERSION, payload=b"\x00", cll_id=0, cop_id=0)
            self.record(
                "TC-ICD-002 FR-002/AC-002.2 Bad MOD_GET_VERSION non-zero CLL/payload",
                a_ver_bad_cll.status == PDU_ERR_INVALID_PARAMETERS
                and a_ver_bad_cll.payload == bytes([PDU_CMD_MOD_GET_VERSION])
                and a_ver_bad_len.status == PDU_ERR_INVALID_PARAMETERS
                and a_ver_bad_len.payload == bytes([PDU_CMD_MOD_GET_VERSION]),
                f"bad_cll=0x{a_ver_bad_cll.status:02X}, bad_len=0x{a_ver_bad_len.status:02X}",
            )

            # ------------------------------------------------------------------
            # 2. FR-001/AC-001.2 Bad: Corrupted CRC-16 -> 0x83 RX_ERROR (0x9002/0x0000)
            # ------------------------------------------------------------------
            client.send_raw_cmd(PDU_CMD_MOD_GET_VERSION, payload=b"", cll_id=0, cop_id=0, corrupt_crc=True)
            crc_evt = client.recv_frame(timeout=1.0)
            crc_err = client.parse_error_event(crc_evt) if crc_evt.msg_type == PDU_IT_ERROR else None
            # Verify parser recovers cleanly on subsequent valid command
            ver_after_crc = client.mod_get_version()
            self.record(
                "TC-ICD-003 FR-001/AC-001.2 Bad Corrupted CRC -> 0x83 0x9002/0x0000 + Recovery",
                crc_evt.msg_type == PDU_IT_ERROR
                and crc_err is not None
                and crc_err.error_code == PDU_ERR_EVT_RX_ERROR
                and crc_err.vendor_subcode == PDU_SUB_NONE
                and ver_after_crc["vendor"] == "OpenVCI",
                f"err=0x{crc_err.error_code:04X}/0x{crc_err.vendor_subcode:04X}" if crc_err else "no error evt",
            )

            # ------------------------------------------------------------------
            # 3. FR-003 / FR-010(AC-010.6) / FR-011: IOCTLs, Physical Guard, UART FOTA Reject, Deferred Stubs
            # ------------------------------------------------------------------
            vbatt = client.pdu_read_vbatt_mv()
            cable = client.pdu_get_cable_id()
            a_fi = client.mod_ioctl(PDU_IOCTL_FAST_INIT)
            a_5b = client.mod_ioctl(PDU_IOCTL_FIVE_BAUD_INIT)
            a_as = client.send_and_recv_ack(PDU_CMD_AUTH_START, b"\x00" * 16, cll_id=0)
            a_ac = client.send_and_recv_ack(PDU_CMD_AUTH_CHECK, b"\x00" * 32, cll_id=0)
            a_mode_bad1 = client.mod_ioctl(PDU_IOCTL_SET_BUS_MODE, struct.pack("<B", 2), cll_id=0)
            a_mode_bad2 = client.mod_ioctl(PDU_IOCTL_SET_BUS_MODE, b"", cll_id=0)
            a_sim_phys, _ = client.pdu_sim_get_last_rx()
            a_inj_phys, _ = client.pdu_sim_inject_rx_frame(0x7E8, eval_now=True)
            a_bo_phys = client.pdu_sim_inject_bus_off()
            a_fota_uart = client.send_and_recv_ack(
                PDU_CMD_FOTA_BEGIN, struct.pack("<IH", 65536, 1), cll_id=0, cop_id=0
            )
            self.record(
                "TC-ICD-004 FR-003/FR-010/FR-011 IOCTLs, Physical Guards, UART FOTA Reject, Auth Stubs",
                vbatt == 12600
                and cable == 0x07AA
                and a_fi.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_5b.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_as.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_ac.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_mode_bad1.status == PDU_ERR_INVALID_PARAMETERS
                and a_mode_bad2.status == PDU_ERR_INVALID_PARAMETERS
                and a_sim_phys.status == PDU_ERR_INVALID_PARAMETERS
                and a_inj_phys.status == PDU_ERR_INVALID_PARAMETERS
                and a_bo_phys.status == PDU_ERR_INVALID_PARAMETERS
                and a_fota_uart.status == PDU_ERR_AUTH_REQUIRED,
                f"vbatt={vbatt}, cable=0x{cable:04X}, stubs=0x01, mode_bad=0x02, phys_sim=0x02, fota_uart=0x{a_fota_uart.status:02X}",
            )

            # ------------------------------------------------------------------
            # 4. FR-004 / FR-005 / FR-011: CLL Lifecycle (Good & Bad) + GET_STATUS
            # ------------------------------------------------------------------
            st_mod_off = client.get_status(cll_id=0, cop_id=0)
            a_st_bad_cll = client.send_and_recv_ack(PDU_CMD_GET_STATUS, cll_id=9, cop_id=0)
            a_st_bad_len = client.send_and_recv_ack(PDU_CMD_GET_STATUS, payload=b"\x01", cll_id=0, cop_id=0)

            a_k1 = client.cll_create(1, PDU_PROT_KWP_KLINE)
            a_k2 = client.cll_create(1, PDU_PROT_ISO9141_KLINE)
            a_cn_uncreated = client.send_and_recv_ack(PDU_CMD_CLL_CONNECT, cll_id=1, cop_id=0)
            a_ds_uncreated = client.send_and_recv_ack(PDU_CMD_CLL_DESTROY, cll_id=1, cop_id=0)

            a_mode = client.set_bus_mode(VCI_BUS_MODE_SIM_LOOPBACK)
            a_cr1 = client.cll_create(1, PDU_PROT_OBD_CAN)
            a_cr_dup = client.cll_create(1, PDU_PROT_OBD_CAN)
            a_cr2 = client.cll_create(2, PDU_PROT_UDS_CAN)
            a_cr3 = client.cll_create(3, PDU_PROT_KWP_CAN)
            a_cn_bad_len = client.send_and_recv_ack(PDU_CMD_CLL_CONNECT, payload=b"\x00", cll_id=1, cop_id=0)

            st_off1 = client.get_status(cll_id=1, cop_id=0)
            t0 = time.perf_counter()
            a_cn1 = client.cll_connect(1)
            self.ack_latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            st_on1 = client.get_status(cll_id=1, cop_id=0)
            st_mod_on = client.get_status(cll_id=0, cop_id=0)

            # Baudrate mismatch on CLL 2 -> 0x03
            assert client.pdu_set_com_param(CP_BAUDRATE, 250000, cll_id=2).status == PDU_STATUS_NOERROR
            a_cn2_mismatch = client.send_and_recv_ack(PDU_CMD_CLL_CONNECT, cll_id=2, cop_id=0)
            a_mode_blk = client.set_bus_mode(VCI_BUS_MODE_PHYSICAL_CAN)
            a_baud_online = client.pdu_set_com_param(CP_BAUDRATE, 250000, cll_id=1)

            # CLL_DISCONNECT (0x12) & CLL_DESTROY (0x13)
            a_disc1 = client.cll_disconnect(1)
            st_after_disc = client.get_status(cll_id=1, cop_id=0)
            can_after_disc = client.pdu_get_can_state()
            assert client.cll_destroy(2).status == PDU_STATUS_NOERROR
            assert client.cll_destroy(3).status == PDU_STATUS_NOERROR
            # Reconnect CLL 1 for subsequent tests
            assert client.cll_connect(1).status == PDU_STATUS_NOERROR

            self.record(
                "TC-ICD-005 FR-004/FR-005 Good+Bad CLL Lifecycle, GET_STATUS & Baudrate Lock",
                st_mod_off["status_code"] == PDU_CLLST_OFFLINE
                and a_st_bad_cll.status == PDU_ERR_INVALID_PARAMETERS
                and a_st_bad_len.status == PDU_ERR_INVALID_PARAMETERS
                and a_k1.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_k2.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_cn_uncreated.status == PDU_ERR_INVALID_PARAMETERS
                and a_ds_uncreated.status == PDU_ERR_INVALID_PARAMETERS
                and a_mode.status == PDU_STATUS_NOERROR
                and a_cr1.status == PDU_STATUS_NOERROR
                and a_cr_dup.status == PDU_ERR_CLL_CONNECTED
                and a_cr2.status == PDU_STATUS_NOERROR
                and a_cr3.status == PDU_STATUS_NOERROR
                and a_cn_bad_len.status == PDU_ERR_INVALID_PARAMETERS
                and st_off1["status_code"] == PDU_CLLST_OFFLINE
                and a_cn1.status == PDU_STATUS_NOERROR
                and st_on1["status_code"] == PDU_CLLST_ONLINE
                and st_mod_on["status_code"] == PDU_CLLST_ONLINE
                and st_on1["timestamp_us"] >= st_off1["timestamp_us"]
                and a_cn2_mismatch.status == PDU_ERR_CLL_CONNECTED
                and a_mode_blk.status == PDU_ERR_CLL_CONNECTED
                and a_baud_online.status == PDU_ERR_CLL_CONNECTED
                and a_disc1.status == PDU_STATUS_NOERROR
                and st_after_disc["status_code"] == PDU_CLLST_OFFLINE
                and can_after_disc["bus_state"] == CAN_BUS_STATE_OFFLINE_STANDBY,
                f"mod_off=0x{st_mod_off['status_code']:04X}, mod_on=0x{st_mod_on['status_code']:04X}, dup=0x03, mismatch=0x03, disc_st=0x{st_after_disc['status_code']:04X}",
            )

            # ------------------------------------------------------------------
            # 5. FR-006 / FR-011: ICD ComParams (Defaults, Deferred Store, Range Reject, Telemetry RO, K-Line 0x01)
            # ------------------------------------------------------------------
            cp_defaults = {
                CP_BAUDRATE: 500000,
                CP_ADDRESSING_MODE: 0,
                CP_CAN_PHYS_REQ_ID: 0x7E0,
                CP_CAN_FUNC_REQ_ID: 0x7DF,
                CP_CAN_RESP_USDT_ID: 0x7E8,
                CP_CAN_FILLER_BYTE_HANDLING: 1,
                CP_CAN_FILLER_BYTE: 0xCC,
                CP_AS: 25,
                CP_BS: 75,
                CP_CR: 150,
                CP_BLOCK_SIZE: 0,
                CP_ST_MIN: 0,
                CP_WFT_MAX: 16,
                CP_BLOCK_SIZE_OVERRIDE: 0xFFFF,
                CP_ST_MIN_OVERRIDE: 0xFFFF,
                CP_AR: 25,
                CP_P2_MAX: 50,
                CP_P2_STAR: 5000,
                CP_P3_PHYS: 50,
                CP_RC78_HANDLING: 2,
                CP_RC78_COMPLETION_TIMEOUT: 25000,
                CP_P3_FUNC: 50,
                CP_TESTER_PRESENT_HANDLING: 0,
                CP_TESTER_PRESENT_ADDR_MODE: 0,
                CP_TESTER_PRESENT_CYCLE_TIME: 2000,
                CP_TESTER_PRESENT_REQ_RSP: 0,
                CP_TESTER_PRESENT_MESSAGE: 0x00803E02,
            }
            cp_ok = all(client.pdu_get_com_param(k, cll_id=1) == v for k, v in cp_defaults.items())
            a_kl_set = client.pdu_set_com_param(CP_KLINE_ECU_ADDRESS, 0x33, cll_id=1)
            a_kl_get = client.send_and_recv_ack(
                PDU_CMD_GET_COM_PARAM, struct.pack("<H", CP_KLINE_ECU_ADDRESS), cll_id=1, cop_id=0
            )
            _ble_mtu = client.pdu_get_com_param(CP_BLE_ATT_MTU, cll_id=0)
            _btc_tr = client.pdu_get_com_param(CP_BTC_ACTIVE_TRANSPORT, cll_id=1)
            a_ro_telem = client.pdu_set_com_param(CP_BLE_ATT_MTU, 256, cll_id=1)

            # Deferred validate-and-store
            assert client.pdu_set_com_param(CP_TESTER_PRESENT_CYCLE_TIME, 1500, cll_id=1).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_WFT_MAX, 8, cll_id=1).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_RC78_COMPLETION_TIMEOUT, 10000, cll_id=1).status == PDU_STATUS_NOERROR
            def_echo_ok = (
                client.pdu_get_com_param(CP_TESTER_PRESENT_CYCLE_TIME, cll_id=1) == 1500
                and client.pdu_get_com_param(CP_WFT_MAX, cll_id=1) == 8
                and client.pdu_get_com_param(CP_RC78_COMPLETION_TIMEOUT, cll_id=1) == 10000
            )

            # Bad out-of-range ComParams (AC-006.2) + Bit-31 invalid 11-bit CAN ID (AC-001.3)
            bad_cps = [
                client.pdu_set_com_param(CP_CAN_FILLER_BYTE_HANDLING, 2, cll_id=1),
                client.pdu_set_com_param(CP_ST_MIN, 0x80, cll_id=1),
                client.pdu_set_com_param(CP_P2_MAX, 5, cll_id=1),
                client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, 0x00001234, cll_id=1),
                client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, 0x60000000, cll_id=1),
            ]
            bad_cp_ok = all(a.status == PDU_ERR_INVALID_PARAMETERS for a in bad_cps)
            # Confirm prior values preserved
            preserved_ok = (
                client.pdu_get_com_param(CP_P2_MAX, cll_id=1) == 50
                and client.pdu_get_com_param(CP_CAN_PHYS_REQ_ID, cll_id=1) == 0x7E0
            )
            self.record(
                "TC-ICD-006 FR-006/FR-011 Good+Bad ICD ComParams, Telemetry RO & K-Line 0x01",
                cp_ok
                and a_kl_set.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_kl_get.status == PDU_ERR_FCT_NOT_SUPPORTED
                and a_ro_telem.status == PDU_ERR_INVALID_PARAMETERS
                and def_echo_ok
                and bad_cp_ok
                and preserved_ok,
                f"defaults={cp_ok}, deferred={def_echo_ok}, bad_cp={bad_cp_ok}, preserved={preserved_ok}, ro_telem=0x{a_ro_telem.status:02X}",
            )

            # ------------------------------------------------------------------
            # 6. FR-007: Direct Slot SET_FILTER (0x21) Good & Bad + Cross-CLL Ownership
            # ------------------------------------------------------------------
            assert client.set_filter(1, 0, True, DPDU_CAN_IDE_FLAG | 0x7FF, encode_can_id(0x700, False)).status == PDU_STATUS_NOERROR
            _, hit_11_700 = client.pdu_sim_inject_rx_frame(0x700, is_extd=False, eval_now=True)
            _, miss_29_700 = client.pdu_sim_inject_rx_frame(0x700, is_extd=True, eval_now=True)

            assert client.set_filter(1, 1, True, DPDU_CAN_IDE_FLAG | 0x1FFFFFFF, encode_can_id(0x123, True)).status == PDU_STATUS_NOERROR
            _, hit_29_123 = client.pdu_sim_inject_rx_frame(0x123, is_extd=True, eval_now=True)
            _, miss_11_123 = client.pdu_sim_inject_rx_frame(0x123, is_extd=False, eval_now=True)

            assert client.set_filter(1, 2, True, 0x000007FF, encode_can_id(0x321, False)).status == PDU_STATUS_NOERROR
            _, dc_11 = client.pdu_sim_inject_rx_frame(0x321, is_extd=False, eval_now=True)
            _, dc_29 = client.pdu_sim_inject_rx_frame(0x321, is_extd=True, eval_now=True)

            # Cross-CLL ownership (AC-007.4): CLL 2 cannot overwrite or disable CLL 1's slot 0
            assert client.cll_create(2, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
            a_flt_steal = client.set_filter(2, 0, False, 0, 0)
            a_flt_bad_slot = client.set_filter(1, 16, True, DPDU_CAN_IDE_FLAG | 0x7FF, 0x700)
            a_flt_bad_type = client.send_and_recv_ack(
                PDU_CMD_SET_FILTER, struct.pack("<BBII", 3, 2, 0x800007FF, 0x700), cll_id=1, cop_id=0
            )
            a_flt_bad_len = client.send_and_recv_ack(PDU_CMD_SET_FILTER, b"\x00\x01", cll_id=1, cop_id=0)
            a_flt_bad_id = client.set_filter(1, 3, True, DPDU_CAN_IDE_FLAG | 0x7FF, 0x00001234)
            # Disable slot 0 cleanly (AC-007.2)
            a_flt_dis = client.set_filter(1, 0, False, 0, 0)
            _, after_dis_700 = client.pdu_sim_inject_rx_frame(0x700, is_extd=False, eval_now=True)
            assert client.cll_destroy(2).status == PDU_STATUS_NOERROR
            self.record(
                "TC-ICD-007 FR-007 Good+Bad Direct Slot SET_FILTER, Bit-31 IDE & Cross-CLL Ownership",
                hit_11_700 and not miss_29_700
                and hit_29_123 and not miss_11_123
                and dc_11 and dc_29
                and a_flt_steal.status == PDU_ERR_INVALID_PARAMETERS
                and a_flt_bad_slot.status == PDU_ERR_INVALID_PARAMETERS
                and a_flt_bad_type.status == PDU_ERR_INVALID_PARAMETERS
                and a_flt_bad_len.status == PDU_ERR_INVALID_PARAMETERS
                and a_flt_bad_id.status == PDU_ERR_INVALID_PARAMETERS
                and a_flt_dis.status == PDU_STATUS_NOERROR
                and not after_dis_700,
                f"std700=({hit_11_700},{miss_29_700}), ext123=({hit_29_123},{miss_11_123}), steal=0x02, dis_ok={not after_dis_700}",
            )

            # ------------------------------------------------------------------
            # 7. FR-001/AC-001.3-4: 11-bit & 29-bit Bit-31 IDE in 0x81 PDU_IT_RESULT
            # ------------------------------------------------------------------
            _, evt_11 = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
            res_11 = client.parse_result_event(evt_11)

            assert client.cll_create(2, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_ADDRESSING_MODE, DPDU_ADDR_MODE_29B_NORMAL_FIXED, cll_id=2).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, encode_can_id(0x18DA10F1, True), cll_id=2).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, encode_can_id(0x18DAF110, True), cll_id=2).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_P2_MAX, 500, cll_id=2).status == PDU_STATUS_NOERROR
            assert client.cll_connect(2).status == PDU_STATUS_NOERROR

            cop_29 = client.alloc_cop_id()
            ack_29 = client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(b"\x01\x0D", can_id=encode_can_id(0x18DA10F1, True)),
                cll_id=2,
                cop_id=cop_29,
            )
            assert ack_29.status == PDU_STATUS_NOERROR
            self.wait_cop_executing(client, 2, cop_29)
            time.sleep(0.01)
            ack_inj29, _ = client.pdu_sim_inject_rx_frame(
                0x18DAF110, is_extd=True, is_rtr=False, eval_now=False, data=bytes([0x03, 0x41, 0x0D, 0x32])
            )
            assert ack_inj29.status == PDU_STATUS_NOERROR
            res_29 = None
            deadline = time.time() + 1.0
            while time.time() < deadline:
                f = client.recv_frame(timeout=0.5)
                if f.cll_id == 2 and f.cop_id == cop_29:
                    if f.msg_type == PDU_IT_RESULT:
                        res_29 = client.parse_result_event(f)
                    elif f.msg_type == PDU_IT_STATUS and client.parse_status_event(f).status_code == PDU_COPST_FINISHED:
                        break
            assert client.cll_destroy(2).status == PDU_STATUS_NOERROR
            self.record(
                "TC-ICD-008 FR-001/AC-001.3-4 Good 11-bit (0x000007E8) & 29-bit (0x98DAF110) 0x81 Bit-31 IDE",
                res_11.rx_can_id == 0x7E8
                and not res_11.rx_is_extd
                and res_11.rx_wire_can_id == 0x000007E8
                and res_29 is not None
                and res_29.rx_can_id == 0x18DAF110
                and res_29.rx_is_extd
                and res_29.rx_wire_can_id == (DPDU_CAN_IDE_FLAG | 0x18DAF110)
                and len(res_29.pdu) >= 2
                and res_29.pdu[:2] == b"\x41\x0D",
                f"11b=0x{res_11.rx_wire_can_id:08X}, 29b=0x{res_29.rx_wire_can_id:08X}, pdu={res_29.pdu.hex()}" if res_29 else "29b missing",
            )

            # ------------------------------------------------------------------
            # 8. FR-008: Prim_Type=Send (1), NumSend=0 Infinite, CANCEL 0xFF, 4-Slot Overrun, Bad Params
            # ------------------------------------------------------------------
            t0 = time.perf_counter()
            ack_send, evt_send = client.start_com_primitive(
                1, b"\x3E\x80", prim_type=PDU_PRIM_SEND, num_send=1, num_recv=1, can_id=encode_can_id(0x7DF, False)
            )
            self.ack_latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            send_ok = (ack_send.status == PDU_STATUS_NOERROR and evt_send is None)

            # Bad START_COM_PRIMITIVE inputs (AC-008.6)
            a_bad_pt = client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(b"\x01\x0C", prim_type=3, can_id=0x7DF),
                cll_id=1, cop_id=5,
            )
            # Send raw COP_ID=0 frame directly (bypassing send_and_recv_ack's auto-alloc for cop_id==0)
            raw_cop0 = DpduFrame(
                msg_type=PDU_CMD_START_COM_PRIMITIVE,
                cll_id=1,
                cop_id=0,
                status=0,
                payload=client.build_start_cop_payload(b"\x01\x0C", can_id=0x7DF),
            )
            client.ser.write(raw_cop0.encode())
            client.ser.flush()
            a_bad_cop0 = client.recv_frame(timeout=1.0)
            a_bad_short = client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE, b"\x02\x01\x01\x00\x00\x00\x00\x00\x00", cll_id=1, cop_id=5
            )
            a_bad_off = client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(b"\x01\x0C", can_id=0x7DF),
                cll_id=3, cop_id=5,
            )

            # Infinite cyclic (NumSend=0) + GET_STATUS COMM_STARTED/EXECUTING + CANCEL 0xFF
            ack_inf = client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(
                    b"\x01\x0C", prim_type=PDU_PRIM_SENDRECV, num_send=0, num_recv=1, cycle_ms=30,
                    can_id=encode_can_id(0x7DF, False),
                ),
                cll_id=1, cop_id=10,
            )
            st_comm = client.get_status(cll_id=1, cop_id=0)
            st_cop = client.get_status(cll_id=1, cop_id=10)
            inf_rx = 0
            while inf_rx < 3:
                f = client.recv_frame(timeout=1.5)
                if f.msg_type == PDU_IT_RESULT and f.cop_id == 10:
                    inf_rx += 1
            ack_can = client.cancel_com_primitive(1, cop_id=0xFF)
            got_cancel = False
            deadline = time.time() + 1.0
            while time.time() < deadline:
                f = client.recv_frame(timeout=0.5)
                if f.msg_type == PDU_IT_STATUS and f.cop_id == 10:
                    if client.parse_status_event(f).status_code == PDU_COPST_CANCELLED:
                        got_cancel = True
                        break
            st_idle = client.get_status(cll_id=1, cop_id=10)
            self.record(
                "TC-ICD-009 FR-008 Good+Bad Send-Only, NumSend=0 Infinite, CANCEL 0xFF & Bad Params",
                send_ok
                and a_bad_pt.status == PDU_ERR_INVALID_PARAMETERS
                and a_bad_cop0.status == PDU_ERR_INVALID_PARAMETERS
                and a_bad_short.status == PDU_ERR_INVALID_PARAMETERS
                and a_bad_off.status == PDU_ERR_INVALID_PARAMETERS
                and ack_inf.status == PDU_STATUS_NOERROR
                and st_comm["status_code"] == PDU_CLLST_COMM_STARTED
                and st_cop["status_code"] == PDU_COPST_EXECUTING
                and inf_rx == 3
                and ack_can.status == PDU_STATUS_NOERROR
                and got_cancel
                and st_idle["status_code"] == PDU_COPST_IDLE,
                f"send_ok={send_ok}, bad_params=0x02, comm=0x{st_comm['status_code']:04X}, rx={inf_rx}, cancelled={got_cancel}",
            )

            # 4-slot Overrun (0x04) + multi-COP CANCEL 0xFF
            for idx, pid in enumerate([b"\x01\xF4", b"\x01\x0C", b"\x01\x0D", b"\x01\x05"], start=1):
                assert client.send_and_recv_ack(
                    PDU_CMD_START_COM_PRIMITIVE,
                    client.build_start_cop_payload(pid, can_id=encode_can_id(0x7E0, False)),
                    cll_id=1, cop_id=20 + idx,
                ).status == PDU_STATUS_NOERROR
            ack_ovr = client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(b"\x01\x11", can_id=encode_can_id(0x7E0, False)),
                cll_id=1, cop_id=25,
            )
            assert client.cancel_com_primitive(1, cop_id=0xFF).status == PDU_STATUS_NOERROR
            cancelled_cops = set()
            deadline = time.time() + 1.0
            while time.time() < deadline and len(cancelled_cops) < 4:
                try:
                    f = client.recv_frame(timeout=0.15)
                    if f.msg_type == PDU_IT_STATUS and f.cll_id == 1:
                        if client.parse_status_event(f).status_code == PDU_COPST_CANCELLED:
                            cancelled_cops.add(f.cop_id)
                except TimeoutError:
                    break
            self.drain_rx(client)
            self.record(
                "TC-ICD-010 FR-008/AC-008.4-5 Bad 4-Slot Overrun (0x04) + Multi-COP CANCEL 0xFF",
                ack_ovr.status == PDU_ERR_COMM_PC_TO_VCI_OVERRUN and len(cancelled_cops) >= 3,
                f"overrun=0x{ack_ovr.status:02X}, cancelled_cops={sorted(cancelled_cops)}",
            )

            # ------------------------------------------------------------------
            # 9. FR-009: 0x83 ICD Error Subcodes (P2 Timeout, Wrong SN, N_Bs, N_Cr, CR-001 32-bit FF_DL 0x0005)
            # ------------------------------------------------------------------
            _, evt_to = client.start_com_primitive(1, b"\x01\xFF", can_id=encode_can_id(0x7DF, False))
            err_to = client.parse_error_event(evt_to)
            _, evt_sn = client.start_com_primitive(1, b"\x09\xF2", can_id=encode_can_id(0x7DF, False))
            err_sn = client.parse_error_event(evt_sn)

            # Use CLL 2 on quiet CAN IDs 0x620 -> 0x628 to deterministically trigger N_Bs, N_Cr, and CR-001 0x0005
            assert client.cll_create(2, PDU_PROT_UDS_CAN).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_CAN_PHYS_REQ_ID, encode_can_id(0x620, False), cll_id=2).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_CAN_RESP_USDT_ID, encode_can_id(0x628, False), cll_id=2).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_BS, 75, cll_id=2).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_CR, 100, cll_id=2).status == PDU_STATUS_NOERROR
            assert client.pdu_set_com_param(CP_P2_MAX, 400, cll_id=2).status == PDU_STATUS_NOERROR
            assert client.cll_connect(2).status == PDU_STATUS_NOERROR

            # AC-009.2a: N_Bs timeout (send 10-byte MF TX to 0x620 with no FC response)
            _, evt_nbs = client.start_com_primitive(2, b"\x2E\xF1\x901234567", can_id=encode_can_id(0x620, False))
            err_nbs = client.parse_error_event(evt_nbs) if evt_nbs and evt_nbs.msg_type == PDU_IT_ERROR else None

            # AC-009.2b: N_Cr timeout (inject valid 12-byte FF on 0x628, then send no CF)
            cop_ncr = client.alloc_cop_id()
            assert client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(b"\x22\xF1\x90", can_id=encode_can_id(0x620, False)),
                cll_id=2, cop_id=cop_ncr,
            ).status == PDU_STATUS_NOERROR
            self.wait_cop_executing(client, 2, cop_ncr)
            time.sleep(0.01)
            ack_ff, _ = client.pdu_sim_inject_rx_frame(
                0x628, is_extd=False, is_rtr=False, eval_now=False,
                data=bytes([0x10, 0x0C, 0x62, 0xF1, 0x90, 0x41, 0x42, 0x43]),
            )
            assert ack_ff.status == PDU_STATUS_NOERROR
            err_ncr = None
            deadline = time.time() + 1.5
            while time.time() < deadline:
                f = client.recv_frame(timeout=0.5)
                if f.cll_id == 2 and f.cop_id == cop_ncr:
                    if f.msg_type == PDU_IT_ERROR:
                        err_ncr = client.parse_error_event(f)
                    elif f.msg_type == PDU_IT_STATUS and client.parse_status_event(f).status_code == PDU_COPST_FINISHED:
                        break

            # AC-009.4 / CR-001: ISO 15765-2:2016 32-bit FF_DL escape (4096 B > 4095 B) -> 0x9003 / 0x0005 CAN_RX_OVFLW_DL
            cop_ovf = client.alloc_cop_id()
            assert client.send_and_recv_ack(
                PDU_CMD_START_COM_PRIMITIVE,
                client.build_start_cop_payload(b"\x22\xF1\x90", can_id=encode_can_id(0x620, False)),
                cll_id=2, cop_id=cop_ovf,
            ).status == PDU_STATUS_NOERROR
            self.wait_cop_executing(client, 2, cop_ovf)
            time.sleep(0.01)
            # FF_DL=0 escape: [0x10, 0x00, 0x00, 0x00, 0x10, 0x00 (4096 BE), 0x62, 0xF1]
            ack_ovf, _ = client.pdu_sim_inject_rx_frame(
                0x628, is_extd=False, is_rtr=False, eval_now=False,
                data=bytes([0x10, 0x00, 0x00, 0x00, 0x10, 0x00, 0x62, 0xF1]),
            )
            assert ack_ovf.status == PDU_STATUS_NOERROR
            err_ovf = None
            deadline = time.time() + 1.5
            while time.time() < deadline:
                f = client.recv_frame(timeout=0.5)
                if f.cll_id == 2 and f.cop_id == cop_ovf:
                    if f.msg_type == PDU_IT_ERROR:
                        err_ovf = client.parse_error_event(f)
                    elif f.msg_type == PDU_IT_STATUS and client.parse_status_event(f).status_code == PDU_COPST_FINISHED:
                        break

            assert client.cll_destroy(2).status == PDU_STATUS_NOERROR
            self.record(
                "TC-ICD-011 FR-009/CR-001 0x83 Error Subcodes (P2, WrongSN, N_Bs, N_Cr, 32-bit FF_DL 0x0005)",
                err_to.error_code == PDU_ERR_EVT_RX_TIMEOUT and err_to.vendor_subcode == PDU_SUB_NONE
                and err_sn.error_code == PDU_ERR_EVT_PROT_ERR and err_sn.vendor_subcode == PDU_SUB_CAN_WRONG_SN
                and err_nbs is not None and err_nbs.error_code == PDU_ERR_EVT_RX_TIMEOUT and err_nbs.vendor_subcode == PDU_SUB_CAN_N_BS
                and err_ncr is not None and err_ncr.error_code == PDU_ERR_EVT_RX_TIMEOUT and err_ncr.vendor_subcode == PDU_SUB_CAN_N_CR
                and err_ovf is not None and err_ovf.error_code == PDU_ERR_EVT_PROT_ERR and err_ovf.vendor_subcode == PDU_SUB_CAN_RX_OVFLW_DL,
                f"p2=0x{err_to.vendor_subcode:04X}, sn=0x{err_sn.vendor_subcode:04X}, "
                f"nbs={f'0x{err_nbs.vendor_subcode:04X}' if err_nbs else None}, "
                f"ncr={f'0x{err_ncr.vendor_subcode:04X}' if err_ncr else None}, "
                f"ovflw_dl={f'0x{err_ovf.vendor_subcode:04X}' if err_ovf else None}",
            )

            # ------------------------------------------------------------------
            # 10. NFR-001: Synchronous 0x80 ACK Latency <= 20 ms (20 samples)
            # ------------------------------------------------------------------
            samples = []
            for _ in range(20):
                t0 = time.perf_counter()
                client.get_status(cll_id=1, cop_id=0)
                samples.append((time.perf_counter() - t0) * 1000.0)
            max_lat = max(samples)
            avg_lat = sum(samples) / len(samples)
            self.record(
                "TC-ICD-012 NFR-001 Synchronous 0x80 ACK Latency <= 20 ms (UART0)",
                max_lat <= 20.0,
                f"avg={avg_lat:.2f} ms, max={max_lat:.2f} ms (limit <= 20.0 ms)",
            )

            client.cll_destroy(1)
        finally:
            client.close()

        passed = sum(1 for r in self.results if r[1])
        failed = sum(1 for r in self.results if not r[1])
        print(f"SUMMARY: {passed}/{len(self.results)} passed, {failed} failed")
        return failed == 0


if __name__ == "__main__":
    sys.exit(0 if IcdV11ConformanceSuite().run() else 1)
