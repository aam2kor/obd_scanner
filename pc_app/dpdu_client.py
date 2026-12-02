#!/usr/bin/env python3
"""
pc_app/dpdu_client.py — PC Host ICD v1.1 Binary Wire Protocol Client & Verification Suite.

Wire Frame Format (HOST_VCI_ICD_v1.1.md):
  [ SOF (2B: 0xAA55) | Msg_Type (1B) | CLL_ID (1B) | COP_ID (1B) | Status (1B) | Payload_Len (2B) | Payload (0..4104B) | CRC16-CCITT (2B) ]
  CRC16-CCITT (poly=0x1021, init=0xFFFF) computed over Msg_Type through the end of Payload.
"""

from dataclasses import dataclass
import struct
import time
from typing import Optional, Tuple
import serial

# Wire Framing Constants (ICD v1.1 Section 1)
DPDU_SOF_WORD        = 0xAA55
DPDU_SOF_BYTE_0      = 0x55
DPDU_SOF_BYTE_1      = 0xAA
DPDU_HEADER_SIZE     = 8
DPDU_CRC_SIZE        = 2
DPDU_MAX_PAYLOAD     = 4104

# Universal Bit-31 CAN IDE Constants (ICD v1.1 Section 1)
DPDU_CAN_IDE_FLAG    = 0x80000000
DPDU_CAN_STD_ID_MASK = 0x000007FF
DPDU_CAN_EXT_ID_MASK = 0x1FFFFFFF

# Host -> VCI Command Msg_Types (ICD v1.1 Section 2)
PDU_CMD_MOD_GET_VERSION      = 0x01
PDU_CMD_MOD_IOCTL            = 0x02
PDU_CMD_AUTH_START           = 0x03
PDU_CMD_AUTH_CHECK           = 0x04
PDU_CMD_GET_STATUS           = 0x05
PDU_CMD_CLL_CREATE           = 0x10
PDU_CMD_CLL_CONNECT          = 0x11
PDU_CMD_CLL_DISCONNECT       = 0x12
PDU_CMD_CLL_DESTROY          = 0x13
PDU_CMD_SET_COM_PARAM        = 0x20
PDU_CMD_SET_FILTER           = 0x21
PDU_CMD_GET_COM_PARAM        = 0x22
PDU_CMD_START_COM_PRIMITIVE  = 0x30
PDU_CMD_CANCEL_COM_PRIMITIVE = 0x31
PDU_CMD_FOTA_BEGIN           = 0x70
PDU_CMD_FOTA_DATA            = 0x71
PDU_CMD_FOTA_VERIFY          = 0x72
PDU_CMD_FOTA_ABORT           = 0x73

# VCI -> Host Packet Msg_Types (0x80..0xFF)
PDU_EVT_CMD_ACK = 0x80  # [Echo_Msg_Type(1B) | Opt_Return_Data(0..64B)]
PDU_IT_RESULT   = 0x81  # [RX_Timestamp_us(4B) | RX_CAN_ID|IDE(4B) | Extra_Addr(1B) | N-PDU]
PDU_IT_STATUS   = 0x82  # [Event_Timestamp_us(4B) | D-PDU_Status_Code(2B)]
PDU_IT_ERROR    = 0x83  # [Error_Timestamp_us(4B) | D-PDU_Error_Code(2B) | Vendor_SubCode(2B)]

# Synchronous 0x80 Header Status Codes (ICD v1.1 Section 4)
PDU_STATUS_NOERROR             = 0x00
PDU_ERR_FCT_NOT_SUPPORTED      = 0x01
PDU_ERR_INVALID_PARAMETERS     = 0x02
PDU_ERR_CLL_CONNECTED          = 0x03
PDU_ERR_COMM_PC_TO_VCI_OVERRUN = 0x04
PDU_ERR_AUTH_REQUIRED          = 0x05  # Also FOTA SIG_FAIL
PDU_ERR_FOTA_OFFSET            = 0x06
PDU_ERR_FOTA_FLASH             = 0x07
PDU_ERR_AUTH_LOCKED_OUT        = 0x08

PDU_STATUS_NAMES = {
    PDU_STATUS_NOERROR: "NOERROR",
    PDU_ERR_FCT_NOT_SUPPORTED: "FCT_NOT_SUPPORTED",
    PDU_ERR_INVALID_PARAMETERS: "INVALID_PARAMETERS",
    PDU_ERR_CLL_CONNECTED: "CLL_CONNECTED",
    PDU_ERR_COMM_PC_TO_VCI_OVERRUN: "COMM_PC_TO_VCI_OVERRUN",
    PDU_ERR_AUTH_REQUIRED: "AUTH_REQUIRED_OR_SIG_FAIL",
    PDU_ERR_FOTA_OFFSET: "FOTA_OFFSET",
    PDU_ERR_FOTA_FLASH: "FOTA_FLASH",
    PDU_ERR_AUTH_LOCKED_OUT: "AUTH_LOCKED_OUT",
}


def format_status_code(status: int) -> str:
    """Return a human-readable string for a synchronous 0x80 ACK/NACK status byte."""
    name = PDU_STATUS_NAMES.get(status, "UNKNOWN")
    return f"{name} (0x{status:02X})"


# CLL Protocol IDs (CLL_CREATE 0x10)
PDU_PROT_OBD_CAN       = 0x01
PDU_PROT_UDS_CAN       = 0x02
PDU_PROT_KWP_KLINE     = 0x03
PDU_PROT_ISO9141_KLINE = 0x04
PDU_PROT_KWP_CAN       = 0x05

# ComPrimitive Types (START_COM_PRIMITIVE 0x30, Byte 0)
PDU_PRIM_SEND     = 0x01
PDU_PRIM_SENDRECV = 0x02

# Filter Types (SET_FILTER 0x21, Byte 1)
PDU_FILTER_TYPE_DISABLE = 0x00
PDU_FILTER_TYPE_PASS    = 0x01

# Module IOCTL IDs (MOD_IOCTL 0x02)
PDU_IOCTL_READ_VBATT          = 0x0001
PDU_IOCTL_GET_CABLE_ID        = 0x0002
PDU_IOCTL_FAST_INIT           = 0x0003
PDU_IOCTL_FIVE_BAUD_INIT      = 0x0004
PDU_IOCTL_GET_CAN_STATE       = 0xF001
PDU_IOCTL_SIM_INJECT_BUS_OFF  = 0xF002
PDU_IOCTL_SIM_GET_LAST_RX     = 0xF003
PDU_IOCTL_SIM_INJECT_RX_FRAME = 0xF004
PDU_IOCTL_SET_BUS_MODE        = 0xF005

# CAN Bus States (PDU_IOCTL_GET_CAN_STATE = 0xF001)
CAN_BUS_STATE_OFFLINE_STANDBY = 0
CAN_BUS_STATE_ONLINE_NORMAL   = 1
CAN_BUS_STATE_BUS_OFF_BACKOFF = 2
CAN_BUS_STATE_RECOVERING      = 3

# Bus Modes (MOD_IOCTL 0xF005 SET_BUS_MODE)
VCI_BUS_MODE_SIM_LOOPBACK = 0x00
VCI_BUS_MODE_PHYSICAL_CAN = 0x01

# 0x82 PDU_IT_STATUS & 0x05 GET_STATUS 16-bit Codes (ICD v1.1 Section 4)
PDU_CLLST_OFFLINE      = 0x8000
PDU_CLLST_ONLINE       = 0x8001
PDU_CLLST_COMM_STARTED = 0x8002
PDU_COPST_IDLE         = 0x8010
PDU_COPST_EXECUTING    = 0x8011
PDU_COPST_FINISHED     = 0x8012
PDU_COPST_CANCELLED    = 0x8013

# 0x83 PDU_IT_ERROR 16-bit Error Codes (ICD v1.1 Section 4)
PDU_ERR_EVT_RX_TIMEOUT = 0x9001
PDU_ERR_EVT_RX_ERROR   = 0x9002
PDU_ERR_EVT_PROT_ERR   = 0x9003

# 0x83 PDU_IT_ERROR 16-bit Vendor_SubCode (ICD v1.1 Section 4)
PDU_SUB_NONE                    = 0x0000
PDU_SUB_CAN_BUS_OFF             = 0x0001
PDU_SUB_CAN_N_AS                = 0x0002
PDU_SUB_CAN_N_BS                = 0x0003
PDU_SUB_CAN_N_CR                = 0x0004
PDU_SUB_CAN_RX_OVFLW_DL         = 0x0005
PDU_SUB_CAN_RX_OVFLW_CH         = 0x0006
PDU_SUB_CAN_WRONG_SN            = 0x0007
PDU_SUB_KLINE_CS_MISMATCH       = 0x0008
PDU_SUB_KLINE_ECHO_COLLISION    = 0x0009
PDU_SUB_KLINE_INIT_FAIL         = 0x000A
PDU_SUB_WIRELESS_TX_OVERRUN     = 0x000B
PDU_SUB_RC78_COMPLETION_TIMEOUT = 0x000C

# ICD v1.1 ComParam IDs (SET_COM_PARAM 0x20 / GET_COM_PARAM 0x22)
CP_BAUDRATE                  = 0x0001
CP_ADDRESSING_MODE           = 0x0002
CP_CAN_PHYS_REQ_ID           = 0x0003
CP_CAN_FUNC_REQ_ID           = 0x0004
CP_CAN_RESP_USDT_ID          = 0x0005
CP_CAN_FILLER_BYTE_HANDLING  = 0x0006
CP_CAN_FILLER_BYTE           = 0x0007
CP_CAN_PHYS_REQ_EXT_ADDR     = 0x0008
CP_CAN_RESP_USDT_EXT_ADDR    = 0x0009
CP_CAN_FUNC_REQ_EXT_ADDR     = 0x000A
CP_AS                        = 0x0010
CP_BS                        = 0x0011
CP_CR                        = 0x0012
CP_BLOCK_SIZE                = 0x0013
CP_ST_MIN                    = 0x0014
CP_WFT_MAX                   = 0x0015
CP_BLOCK_SIZE_OVERRIDE       = 0x0016
CP_ST_MIN_OVERRIDE           = 0x0017
CP_AR                        = 0x0018
CP_P2_MAX                    = 0x0020
CP_P2_STAR                   = 0x0021
CP_P3_PHYS                   = 0x0022
CP_RC78_HANDLING             = 0x0023
CP_RC78_COMPLETION_TIMEOUT   = 0x0024
CP_P3_FUNC                   = 0x0025
CP_TESTER_PRESENT_HANDLING   = 0x0030
CP_TESTER_PRESENT_ADDR_MODE  = 0x0031
CP_TESTER_PRESENT_CYCLE_TIME = 0x0032
CP_TESTER_PRESENT_REQ_RSP    = 0x0033
CP_TESTER_PRESENT_MESSAGE    = 0x0034
CP_KLINE_ECU_ADDRESS         = 0x0040
CP_KLINE_HEADER_FORMAT       = 0x0041

# Vendor BLE Transport Telemetry (Read-Only)
CP_BLE_CONN_INTERVAL   = 0xF001
CP_BLE_CONN_LATENCY    = 0xF002
CP_BLE_CONN_TIMEOUT_MS = 0xF003
CP_BLE_ATT_MTU         = 0xF004
CP_BLE_DLE_TX_OCTETS   = 0xF005
CP_BLE_PHY_TYPE        = 0xF006
CP_BLE_IDLE_COUNT      = 0xF007
CP_BLE_WAKE_COUNT      = 0xF008
CP_BLE_MAX_BONDS       = 0xF009
CP_BLE_BOND_COUNT      = 0xF00A

# Vendor Bluetooth Classic Telemetry (Read-Only)
CP_BTC_RFCOMM_MTU        = 0xF011
CP_BTC_LSTO_MS           = 0xF012
CP_BTC_IN_SNIFF          = 0xF013
CP_BTC_SNIFF_ENTRY_COUNT = 0xF014
CP_BTC_SNIFF_WAKE_COUNT  = 0xF015
CP_BTC_BOND_COUNT        = 0xF016
CP_BTC_MAX_BONDS         = 0xF017
CP_BTC_TX_DATA_DROPS     = 0xF018
CP_BTC_TX_OVERRUN_FLAG   = 0xF019
CP_BTC_ACTIVE_TRANSPORT  = 0xF01A

# Addressing Modes (CP_ADDRESSING_MODE 0x0002)
DPDU_ADDR_MODE_11B_NORMAL       = 0x00
DPDU_ADDR_MODE_29B_NORMAL_FIXED = 0x01
DPDU_ADDR_MODE_11B_EXTENDED     = 0x02
DPDU_ADDR_MODE_11B_MIXED        = 0x03
DPDU_ADDR_MODE_29B_MIXED        = 0x04

# FOTA Constants (ICD v1.1 0x70..0x73)
VCI_OTA_MAX_CHUNK_SIZE = 1024
VCI_OTA_ECDSA_SIG_LEN  = 64
VCI_OTA_SHA256_LEN     = 32


def encode_can_id(can_id: int, is_extd: bool = False) -> int:
    """Encode a raw 11-bit or 29-bit CAN ID with ICD v1.1 Bit-31 IDE flag."""
    if is_extd:
        if can_id < 0 or can_id > DPDU_CAN_EXT_ID_MASK:
            raise ValueError(f"29-bit CAN ID out of range: 0x{can_id:X}")
        return DPDU_CAN_IDE_FLAG | can_id
    if can_id < 0 or can_id > DPDU_CAN_STD_ID_MASK:
        raise ValueError(f"11-bit CAN ID out of range: 0x{can_id:X}")
    return can_id


def decode_can_id(wire_id: int) -> Tuple[int, bool]:
    """Decode an ICD v1.1 Bit-31 wire CAN ID into (raw_id, is_extd)."""
    is_extd = bool(wire_id & DPDU_CAN_IDE_FLAG)
    raw_id = wire_id & ~DPDU_CAN_IDE_FLAG
    limit = DPDU_CAN_EXT_ID_MASK if is_extd else DPDU_CAN_STD_ID_MASK
    if raw_id > limit:
        raise ValueError(f"Invalid wire CAN ID bits: 0x{wire_id:08X}")
    return raw_id, is_extd


def crc16_ccitt(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class DpduFrame:
    msg_type: int
    cll_id: int
    cop_id: int
    status: int
    payload: bytes

    @property
    def opcode(self) -> int:
        return self.msg_type

    def encode(self, corrupt_crc: bool = False) -> bytes:
        hdr = struct.pack(
            "<HBBBBH",
            DPDU_SOF_WORD,
            self.msg_type,
            self.cll_id,
            self.cop_id,
            self.status,
            len(self.payload),
        )
        crc_input = hdr[2:] + self.payload
        crc = crc16_ccitt(crc_input)
        if corrupt_crc:
            crc ^= 0x0001
        return hdr + self.payload + struct.pack("<H", crc)


def ack_payload(frame: DpduFrame) -> bytes:
    """Return the optional return data bytes following Echo_Msg_Type in a 0x80 ACK."""
    if frame.msg_type != PDU_EVT_CMD_ACK or len(frame.payload) < 1:
        raise ValueError("Frame is not a valid ICD v1.1 0x80 ACK with Echo_Msg_Type")
    return frame.payload[1:]


def parse_mod_get_version_payload(data: bytes) -> dict:
    """Decode the 39-byte data body (after Echo 0x01) of MOD_GET_VERSION (0x01) ACK."""
    if len(data) < 33:
        raise ValueError(f"MOD_GET_VERSION ACK too short: {len(data)} bytes")
    vendor = data[0:8].split(b"\x00", 1)[0].decode("ascii", errors="replace")
    serial_num = data[8:20].split(b"\x00", 1)[0].decode("ascii", errors="replace")
    hw_ver = tuple(data[20:23])
    fw_ver = tuple(data[23:26])
    bd_addr = data[26:32].hex(":").upper()
    uid_len = data[32]
    if len(data) != 33 + uid_len:
        raise ValueError(f"MOD_GET_VERSION UID length mismatch: expected {33 + uid_len}, got {len(data)}")
    uid_bytes = data[33 : 33 + uid_len]
    return {
        "vendor": vendor,
        "serial": serial_num,
        "hw_version": hw_ver,
        "fw_version": fw_ver,
        "bd_addr": bd_addr,
        "uid_len": uid_len,
        "controller_uid": uid_bytes,
    }


@dataclass
class DpduResultEvent:
    rx_timestamp_us: int
    rx_can_id: int
    rx_is_extd: bool
    rx_wire_can_id: int
    extra_addr_info: int
    pdu: bytes
    elapsed_ms: int = 0

    @property
    def rx_time_ms(self) -> int:
        return self.elapsed_ms


@dataclass
class DpduStatusEvent:
    timestamp_us: int
    status_code: int


@dataclass
class DpduErrorEvent:
    timestamp_us: int
    error_code: int
    vendor_subcode: int


class DpduStreamParser:
    """Byte-stream parser for 0xAA55 binary ICD v1.1 packets."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._state = "SOF0"
        self._hdr = bytearray()
        self._payload = bytearray()
        self._crc = bytearray()
        self._expected_len = 0

    def feed_byte(self, b: int) -> Optional[DpduFrame]:
        if self._state == "SOF0":
            if b == DPDU_SOF_BYTE_0:
                self._hdr = bytearray([b])
                self._state = "SOF1"
            return None

        if self._state == "SOF1":
            if b == DPDU_SOF_BYTE_1:
                self._hdr.append(b)
                self._state = "HDR"
            elif b == DPDU_SOF_BYTE_0:
                self._hdr = bytearray([b])
            else:
                self.reset()
            return None

        if self._state == "HDR":
            self._hdr.append(b)
            if len(self._hdr) == DPDU_HEADER_SIZE:
                _, _, _, _, _, length = struct.unpack("<HBBBBH", self._hdr)
                if length > DPDU_MAX_PAYLOAD:
                    self.reset()
                    return None
                self._expected_len = length
                self._payload = bytearray()
                self._crc = bytearray()
                self._state = "PAYLOAD" if length > 0 else "CRC"
            return None

        if self._state == "PAYLOAD":
            self._payload.append(b)
            if len(self._payload) >= self._expected_len:
                self._state = "CRC"
            return None

        if self._state == "CRC":
            self._crc.append(b)
            if len(self._crc) >= DPDU_CRC_SIZE:
                rx_crc = struct.unpack("<H", self._crc)[0]
                calc_crc = crc16_ccitt(bytes(self._hdr[2:]) + bytes(self._payload))
                _, msg_type, cll_id, cop_id, status, _ = struct.unpack("<HBBBBH", self._hdr)
                payload_bytes = bytes(self._payload)
                self.reset()
                if rx_crc != calc_crc:
                    raise ValueError(f"Host RX CRC mismatch: rx=0x{rx_crc:04x} != calc=0x{calc_crc:04x}")
                return DpduFrame(
                    msg_type=msg_type,
                    cll_id=cll_id,
                    cop_id=cop_id,
                    status=status,
                    payload=payload_bytes,
                )
            return None

        self.reset()
        return None


class LeanDpduSerialClient:
    """PC Host ICD v1.1 Client over USB-UART0."""

    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 115200):
        self.ser = serial.Serial(port, baud, timeout=0.005)
        self.ser.reset_input_buffer()
        self.parser = DpduStreamParser()
        self._rx_queue: list[DpduFrame] = []
        self._next_cop_id = 1

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def reset_vci_board(self):
        """Hardware reset the ESP32 via RTS and wait for VCI + BT initialization."""
        self.ser.dtr = False
        self.ser.rts = True
        time.sleep(0.1)
        self.ser.rts = False
        time.sleep(1.0)
        self.ser.reset_input_buffer()
        self.parser.reset()
        self._rx_queue.clear()

    def alloc_cop_id(self) -> int:
        cid = self._next_cop_id
        self._next_cop_id = (self._next_cop_id % 254) + 1
        return cid

    def recv_frame(self, timeout: float = 1.0) -> DpduFrame:
        if self._rx_queue:
            return self._rx_queue.pop(0)
        deadline = time.time() + timeout
        while time.time() < deadline:
            n_avail = self.ser.in_waiting
            chunk = self.ser.read(n_avail if n_avail > 0 else 1)
            for b in chunk:
                frame = self.parser.feed_byte(b)
                if frame is not None:
                    self._rx_queue.append(frame)
            if self._rx_queue:
                return self._rx_queue.pop(0)
        raise TimeoutError("Timed out waiting for D-PDU frame from VCI")

    def send_raw_cmd(
        self,
        msg_type: int,
        payload: bytes = b"",
        cll_id: int = 1,
        cop_id: int = 0,
        corrupt_crc: bool = False,
    ) -> int:
        if msg_type == PDU_CMD_START_COM_PRIMITIVE and cop_id == 0:
            cop_id = self.alloc_cop_id()
        req = DpduFrame(msg_type=msg_type, cll_id=cll_id, cop_id=cop_id, status=0, payload=payload)
        self.ser.write(req.encode(corrupt_crc=corrupt_crc))
        self.ser.flush()
        return cop_id

    def send_and_recv_ack(
        self,
        msg_type: int,
        payload: bytes = b"",
        cll_id: int = 0,
        cop_id: int = 0,
        timeout: float = 1.0,
    ) -> DpduFrame:
        if msg_type == PDU_CMD_START_COM_PRIMITIVE and cop_id == 0:
            cop_id = self.alloc_cop_id()
        self.send_raw_cmd(msg_type, payload=payload, cll_id=cll_id, cop_id=cop_id)
        deferred: list[DpduFrame] = []
        deadline = time.time() + timeout
        while time.time() < deadline:
            f = self.recv_frame(timeout=max(0.05, deadline - time.time()))
            if f.msg_type == PDU_EVT_CMD_ACK and f.cll_id == cll_id and f.cop_id == cop_id:
                self._rx_queue = deferred + self._rx_queue
                if len(f.payload) < 1 or f.payload[0] != msg_type:
                    echo = f.payload[0] if f.payload else None
                    raise ValueError(
                        f"ICD v1.1 ACK Echo_Msg_Type mismatch: expected 0x{msg_type:02X}, got {echo}"
                    )
                return f
            deferred.append(f)
        raise TimeoutError(f"Timed out waiting for 0x80 ACK for msg_type=0x{msg_type:02X}")

    def mod_get_version(self) -> dict:
        ack = self.send_and_recv_ack(PDU_CMD_MOD_GET_VERSION, cll_id=0, cop_id=0)
        assert ack.status == PDU_STATUS_NOERROR, format_status_code(ack.status)
        return parse_mod_get_version_payload(ack_payload(ack))

    def mod_ioctl(self, ioctl_id: int, opt: bytes = b"", cll_id: int = 0) -> DpduFrame:
        return self.send_and_recv_ack(
            PDU_CMD_MOD_IOCTL,
            payload=struct.pack("<H", ioctl_id) + opt,
            cll_id=cll_id,
            cop_id=0,
        )

    def set_bus_mode(self, mode: int) -> DpduFrame:
        return self.mod_ioctl(PDU_IOCTL_SET_BUS_MODE, struct.pack("<B", mode), cll_id=0)

    def pdu_read_vbatt_mv(self) -> int:
        ack = self.mod_ioctl(PDU_IOCTL_READ_VBATT)
        data = ack_payload(ack)
        assert ack.status == PDU_STATUS_NOERROR and len(data) == 4
        return struct.unpack("<I", data)[0]

    def pdu_get_cable_id(self) -> int:
        ack = self.mod_ioctl(PDU_IOCTL_GET_CABLE_ID)
        data = ack_payload(ack)
        assert ack.status == PDU_STATUS_NOERROR and len(data) == 4
        return struct.unpack("<I", data)[0]

    def pdu_get_can_state(self) -> dict:
        ack = self.mod_ioctl(PDU_IOCTL_GET_CAN_STATE)
        data = ack_payload(ack)
        assert ack.status == PDU_STATUS_NOERROR and len(data) == 24
        (
            bus_state,
            bus_mode,
            baud_khz,
            active_pass_filters,
            bus_off_count,
            recovery_count,
            rx_accepted,
            rx_dropped_rtr,
            rx_dropped_filter,
        ) = struct.unpack("<BBHB3xIIIHH", data)
        return {
            "bus_state": bus_state,
            "bus_mode": bus_mode,
            "baud_khz": baud_khz,
            "active_pass_filters": active_pass_filters,
            "bus_off_count": bus_off_count,
            "recovery_count": recovery_count,
            "rx_accepted": rx_accepted,
            "rx_dropped_rtr": rx_dropped_rtr,
            "rx_dropped_filter": rx_dropped_filter,
        }

    def pdu_sim_inject_bus_off(self) -> DpduFrame:
        return self.mod_ioctl(PDU_IOCTL_SIM_INJECT_BUS_OFF)

    def pdu_sim_get_last_rx(self) -> Tuple[DpduFrame, Optional[dict]]:
        ack = self.mod_ioctl(PDU_IOCTL_SIM_GET_LAST_RX)
        data = ack_payload(ack)
        if ack.status != PDU_STATUS_NOERROR or len(data) != 12:
            return ack, None
        rx_count, last_id, last_dlc, last_is_extd, last_filler_byte = struct.unpack("<IIBBBx", data)
        return ack, {
            "rx_count": rx_count,
            "last_id": last_id,
            "last_dlc": last_dlc,
            "last_is_extd": bool(last_is_extd),
            "last_filler_byte": last_filler_byte,
        }

    def pdu_sim_inject_rx_frame(
        self,
        can_id: int,
        is_extd: bool = False,
        is_rtr: bool = False,
        eval_now: bool = True,
        data: bytes = b"",
    ) -> Tuple[DpduFrame, Optional[bool]]:
        opt = struct.pack(
            "<IBBBB",
            can_id,
            1 if is_extd else 0,
            1 if is_rtr else 0,
            1 if eval_now else 0,
            len(data),
        ) + data
        ack = self.mod_ioctl(PDU_IOCTL_SIM_INJECT_RX_FRAME, opt, cll_id=0)
        if ack.status != PDU_STATUS_NOERROR:
            return ack, None
        rsp_data = ack_payload(ack)
        if eval_now and len(rsp_data) == 1:
            return ack, bool(rsp_data[0])
        return ack, None

    def get_status(self, cll_id: int = 0, cop_id: int = 0) -> dict:
        ack = self.send_and_recv_ack(PDU_CMD_GET_STATUS, cll_id=cll_id, cop_id=cop_id)
        data = ack_payload(ack)
        assert ack.status == PDU_STATUS_NOERROR and len(data) == 6
        status_code, ts_us = struct.unpack("<HI", data)
        return {"status_code": status_code, "timestamp_us": ts_us}

    def cll_create(self, cll_id: int = 1, protocol_id: int = PDU_PROT_OBD_CAN) -> DpduFrame:
        return self.send_and_recv_ack(
            PDU_CMD_CLL_CREATE,
            payload=struct.pack("<B", protocol_id),
            cll_id=cll_id,
            cop_id=0,
        )

    def cll_connect(self, cll_id: int = 1) -> DpduFrame:
        ack = self.send_and_recv_ack(PDU_CMD_CLL_CONNECT, cll_id=cll_id, cop_id=0)
        if ack.status == PDU_STATUS_NOERROR:
            deadline = time.time() + 0.5
            while time.time() < deadline:
                st_evt = self.recv_frame(timeout=max(0.05, deadline - time.time()))
                if st_evt.msg_type == PDU_IT_STATUS and st_evt.cll_id == cll_id:
                    break
        return ack

    def cll_disconnect(self, cll_id: int = 1) -> DpduFrame:
        ack = self.send_and_recv_ack(PDU_CMD_CLL_DISCONNECT, cll_id=cll_id, cop_id=0)
        if ack.status == PDU_STATUS_NOERROR:
            try:
                while True:
                    f = self.recv_frame(timeout=0.05)
                    if f.msg_type != PDU_IT_STATUS:
                        self._rx_queue.insert(0, f)
                        break
            except TimeoutError:
                pass
        return ack

    def cll_destroy(self, cll_id: int = 1) -> DpduFrame:
        ack = self.send_and_recv_ack(PDU_CMD_CLL_DESTROY, cll_id=cll_id, cop_id=0)
        if ack.status == PDU_STATUS_NOERROR:
            try:
                while True:
                    f = self.recv_frame(timeout=0.05)
                    if f.msg_type != PDU_IT_STATUS:
                        self._rx_queue.insert(0, f)
                        break
            except TimeoutError:
                pass
        return ack

    def set_filter(
        self,
        cll_id: int,
        slot: int,
        enable: bool,
        mask_wire: int = 0,
        pattern_wire: int = 0,
    ) -> DpduFrame:
        filter_type = PDU_FILTER_TYPE_PASS if enable else PDU_FILTER_TYPE_DISABLE
        payload = struct.pack("<BBII", slot, filter_type, mask_wire, pattern_wire)
        return self.send_and_recv_ack(PDU_CMD_SET_FILTER, payload=payload, cll_id=cll_id, cop_id=0)

    def pdu_set_com_param(self, param_id: int, param_val: int, cll_id: int = 1) -> DpduFrame:
        payload = struct.pack("<HI", param_id, param_val)
        return self.send_and_recv_ack(PDU_CMD_SET_COM_PARAM, payload=payload, cll_id=cll_id, cop_id=0)

    def pdu_get_com_param(self, param_id: int, cll_id: int = 1) -> int:
        rsp = self.send_and_recv_ack(
            PDU_CMD_GET_COM_PARAM,
            payload=struct.pack("<H", param_id),
            cll_id=cll_id,
            cop_id=0,
        )
        data = ack_payload(rsp)
        assert rsp.status == PDU_STATUS_NOERROR and len(data) == 6
        rx_pid, val = struct.unpack("<HI", data)
        assert rx_pid == param_id
        return val

    @staticmethod
    def build_start_cop_payload(
        pdu_data: bytes,
        prim_type: int = PDU_PRIM_SENDRECV,
        num_send: int = 1,
        num_recv: int = 1,
        cycle_ms: int = 0,
        can_id: int = 0,
    ) -> bytes:
        return struct.pack("<BBBHI", prim_type, num_send, num_recv, cycle_ms, can_id) + pdu_data

    def start_com_primitive(
        self,
        cll_id: int,
        pdu: bytes,
        prim_type: int = PDU_PRIM_SENDRECV,
        num_send: int = 1,
        num_recv: int = 1,
        cycle_ms: int = 0,
        can_id: int = 0,
        cop_id: int = 0,
        timeout: float = 2.0,
    ) -> Tuple[DpduFrame, Optional[DpduFrame]]:
        if cop_id == 0:
            cop_id = self.alloc_cop_id()
        payload = self.build_start_cop_payload(
            pdu,
            prim_type=prim_type,
            num_send=num_send,
            num_recv=num_recv,
            cycle_ms=cycle_ms,
            can_id=can_id,
        )
        t0 = time.time()
        ack = self.send_and_recv_ack(
            PDU_CMD_START_COM_PRIMITIVE,
            payload=payload,
            cll_id=cll_id,
            cop_id=cop_id,
            timeout=timeout,
        )
        if ack.status != PDU_STATUS_NOERROR:
            return ack, None

        outcome_evt: Optional[DpduFrame] = None
        deadline = time.time() + timeout
        while time.time() < deadline:
            f = self.recv_frame(timeout=max(0.05, deadline - time.time()))
            if f.cll_id != cll_id or f.cop_id != cop_id:
                continue
            if f.msg_type in (PDU_IT_RESULT, PDU_IT_ERROR):
                outcome_evt = f
                setattr(outcome_evt, "_elapsed_ms", max(1, int((time.time() - t0) * 1000)))
            elif f.msg_type == PDU_IT_STATUS:
                st = self.parse_status_event(f)
                if st.status_code in (PDU_COPST_FINISHED, PDU_COPST_CANCELLED):
                    break
        return ack, outcome_evt

    def cancel_com_primitive(self, cll_id: int, cop_id: int = 0xFF) -> DpduFrame:
        return self.send_and_recv_ack(PDU_CMD_CANCEL_COM_PRIMITIVE, cll_id=cll_id, cop_id=cop_id)

    @staticmethod
    def parse_result_event(evt: DpduFrame) -> DpduResultEvent:
        if evt.msg_type != PDU_IT_RESULT or len(evt.payload) < 10:
            raise AssertionError(
                f"Expected PDU_IT_RESULT (0x81), got msg_type=0x{evt.msg_type:02X} payload={evt.payload.hex(' ')}"
            )
        rx_ts_us, rx_wire_id, extra_addr = struct.unpack("<IIB", evt.payload[:9])
        raw_id, is_extd = decode_can_id(rx_wire_id)
        elapsed_ms = getattr(evt, "_elapsed_ms", 1)
        return DpduResultEvent(
            rx_timestamp_us=rx_ts_us,
            rx_can_id=raw_id,
            rx_is_extd=is_extd,
            rx_wire_can_id=rx_wire_id,
            extra_addr_info=extra_addr,
            pdu=evt.payload[9:],
            elapsed_ms=elapsed_ms,
        )

    @staticmethod
    def parse_status_event(evt: DpduFrame) -> DpduStatusEvent:
        assert evt.msg_type == PDU_IT_STATUS and len(evt.payload) == 6
        ts_us, code = struct.unpack("<IH", evt.payload)
        return DpduStatusEvent(timestamp_us=ts_us, status_code=code)

    @staticmethod
    def parse_error_event(evt: DpduFrame) -> DpduErrorEvent:
        assert evt.msg_type == PDU_IT_ERROR and len(evt.payload) == 8
        ts_us, err_code, subcode = struct.unpack("<IHH", evt.payload)
        return DpduErrorEvent(timestamp_us=ts_us, error_code=err_code, vendor_subcode=subcode)


def decode_obd_dtcs(pdu: bytes) -> list[str]:
    """Decode SAE J1979 Mode 03 response [0x43, count, hi1, lo1, ...] into standard DTC strings."""
    assert len(pdu) >= 2 and pdu[0] == 0x43
    count = pdu[1]
    prefix_map = {0: "P", 1: "C", 2: "B", 3: "U"}
    dtcs: list[str] = []
    for i in range(count):
        idx = 2 + (i * 2)
        if idx + 1 >= len(pdu):
            break
        b1, b2 = pdu[idx], pdu[idx + 1]
        if b1 == 0 and b2 == 0:
            continue
        sys_prefix = prefix_map[(b1 >> 6) & 0x03]
        d1 = (b1 >> 4) & 0x03
        d2 = b1 & 0x0F
        d3 = (b2 >> 4) & 0x0F
        d4 = b2 & 0x0F
        dtcs.append(f"{sys_prefix}{d1:X}{d2:X}{d3:X}{d4:X}")
    return dtcs


def run_icd_smoke_verification():
    print("=== ICD v1.1 Serial Smoke Verification ===")
    client = LeanDpduSerialClient("/dev/ttyUSB0", 115200)
    try:
        client.reset_vci_board()
        ver = client.mod_get_version()
        print(f"MOD_GET_VERSION: vendor={ver['vendor']} sn={ver['serial']} fw={ver['fw_version']}")
        assert ver["vendor"] == "OpenVCI"
        assert client.set_bus_mode(VCI_BUS_MODE_SIM_LOOPBACK).status == PDU_STATUS_NOERROR
        assert client.cll_create(1, PDU_PROT_OBD_CAN).status == PDU_STATUS_NOERROR
        assert client.cll_connect(1).status == PDU_STATUS_NOERROR
        _, evt = client.start_com_primitive(1, b"\x01\x0C", can_id=encode_can_id(0x7DF, False))
        res = client.parse_result_event(evt)
        rpm = ((res.pdu[2] << 8) | res.pdu[3]) / 4.0
        print(f"OBD RPM: 0x{res.rx_can_id:03X} -> {rpm:.1f} RPM")
        assert res.rx_can_id == 0x7E8 and rpm == 1726.0
        assert client.cll_destroy(1).status == PDU_STATUS_NOERROR
        print("=== ICD v1.1 SMOKE VERIFICATION PASSED! ===")
    finally:
        client.close()


if __name__ == "__main__":
    run_icd_smoke_verification()
