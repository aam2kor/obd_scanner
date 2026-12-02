#!/usr/bin/env python3
"""
pc_app/vci_ota.py — Shared Async Wireless Bluetooth OTA Firmware Updater Engine.

Implements the host side of the ESP32-OBD-VCI ICD v1.1 FOTA protocol (opcodes 0x70..0x73)
over encrypted Bluetooth Classic SPP (preferred) and Bluetooth LE GATT NUS (fallback).
"""

import asyncio
from dataclasses import dataclass
import hashlib
import os
import struct
import sys
import time
from typing import Callable, Optional, Tuple

from dpdu_client import (
    DpduFrame,
    PDU_CMD_FOTA_ABORT,
    PDU_CMD_FOTA_BEGIN,
    PDU_CMD_FOTA_DATA,
    PDU_CMD_FOTA_VERIFY,
    PDU_ERR_EVT_RX_ERROR,
    PDU_EVT_CMD_ACK,
    PDU_IT_ERROR,
    PDU_STATUS_NOERROR,
    VCI_OTA_ECDSA_SIG_LEN,
    ack_payload,
    format_status_code,
)
from obd_scanner_app import (
    LeanDpduBleClient,
    NUS_RX_CHAR_UUID,
    VCI_BLE_NAME,
    format_version_u32,
)

# Deterministic CLI Exit Codes (NFR-007)
EXIT_OK             = 0
EXIT_INVALID_FILE   = 1
EXIT_CONNECT_ERR    = 2
EXIT_TRANSFER_ERR   = 3
EXIT_VERIFY_TIMEOUT = 4

# OTA Transfer Timing & Pacing Constants
OTA_BEGIN_TIMEOUT_S       = 5.0
OTA_DATA_TIMEOUT_S        = 5.0
OTA_COMMIT_TIMEOUT_S      = 15.0
OTA_ABORT_TIMEOUT_S       = 2.0
OTA_DATA_MAX_RETRIES      = 2
OTA_PROGRESS_INTERVAL_S   = 0.25
OTA_REBOOT_INITIAL_WAIT_S = 2.5
OTA_RECONNECT_RETRY_S     = 1.0
BLE_DEFAULT_MAX_WRITE_LEN = 244
BLE_MIN_WRITE_LEN         = 20


@dataclass
class OtaResult:
    """Outcome summary returned by run_firmware_update()."""

    success: bool
    transport_used: str
    pre_fw_version: Optional[int]
    post_fw_version: Optional[int]
    bytes_sent: int
    elapsed_s: float
    error_message: Optional[str] = None
    exit_code: int = EXIT_OK


def validate_firmware_file(bin_path: str) -> Tuple[bytes, bytes]:
    """Read and validate a local ESP32 firmware .bin file.

    Returns (firmware_bytes, sha256_digest_32b).
    Raises FileNotFoundError, OSError, or ValueError on invalid input.
    """
    if not bin_path or not isinstance(bin_path, str):
        raise ValueError("Firmware path must be a non-empty string")
    if not os.path.exists(bin_path):
        raise FileNotFoundError(f"Firmware file not found: {bin_path}")
    if not os.path.isfile(bin_path):
        raise ValueError(f"Firmware path is not a regular file: {bin_path}")

    with open(bin_path, "rb") as f:
        fw_bytes = f.read()

    if len(fw_bytes) == 0:
        raise ValueError(f"Firmware file is empty (0 bytes): {bin_path}")

    digest = hashlib.sha256(fw_bytes).digest()
    return fw_bytes, digest


def format_progress_line(bytes_sent: int, total_bytes: int, elapsed_s: float) -> str:
    """Format a single-line live OTA progress string (%, KB, KB/s, ETA)."""
    pct = (100.0 * bytes_sent / total_bytes) if total_bytes > 0 else 100.0
    sent_kb = bytes_sent / 1024.0
    total_kb = total_bytes / 1024.0
    rate_kbps = (sent_kb / elapsed_s) if elapsed_s > 0.001 else 0.0
    remaining_bytes = max(0, total_bytes - bytes_sent)
    if rate_kbps > 0.01 and remaining_bytes > 0:
        eta_s = int(round((remaining_bytes / 1024.0) / rate_kbps))
    else:
        eta_s = 0
    return (
        f"[OTA] {pct:5.1f}% ({sent_kb:6.1f} / {total_kb:6.1f} KB) | "
        f"{rate_kbps:5.1f} KB/s | ETA {eta_s}s"
    )


def _clamp_ble_write_size(raw_size: int) -> int:
    """Clamp a BLE Write-Without-Response payload size to [20, 244] bytes."""
    return max(BLE_MIN_WRITE_LEN, min(raw_size, BLE_DEFAULT_MAX_WRITE_LEN))


def _get_nus_rx_max_write(ble_client) -> Optional[int]:
    """Read max_write_without_response_size from the NUS RX GATT characteristic if available."""
    services = getattr(ble_client, "services", None)
    if services is None or not hasattr(services, "get_characteristic"):
        return None
    char = services.get_characteristic(NUS_RX_CHAR_UUID)
    if char is None:
        return None
    max_wr = getattr(char, "max_write_without_response_size", None)
    return max_wr if isinstance(max_wr, int) and max_wr > 0 else None


async def _resolve_ble_write_chunk_size(ble_client) -> int:
    """Determine safe Write-Without-Response chunk size, acquiring BlueZ ATT MTU if needed."""
    backend = getattr(ble_client, "_backend", None)
    if (
        backend is not None
        and hasattr(backend, "_acquire_mtu")
        and getattr(backend, "_mtu_size", None) is None
    ):
        try:
            await backend._acquire_mtu()
        except Exception:
            pass

    char_max = _get_nus_rx_max_write(ble_client)
    if char_max is not None and char_max > BLE_MIN_WRITE_LEN:
        return _clamp_ble_write_size(char_max)

    # Avoid triggering Bleak's default-MTU UserWarning when BlueZ _mtu_size is still None
    if backend is not None and hasattr(backend, "_mtu_size") and backend._mtu_size is None:
        return _clamp_ble_write_size(char_max) if char_max is not None else BLE_MIN_WRITE_LEN

    mtu = getattr(ble_client, "mtu_size", None)
    if isinstance(mtu, int) and mtu > 3:
        return _clamp_ble_write_size(mtu - 3)
    return _clamp_ble_write_size(char_max) if char_max is not None else BLE_DEFAULT_MAX_WRITE_LEN


async def _write_wire_frame(client, encoded: bytes) -> None:
    """Transmit an encoded 0xAA55 frame over BT Classic RFCOMM or BLE NUS (MTU-chunked)."""
    if hasattr(client, "send_raw") and callable(client.send_raw):
        await client.send_raw(encoded)
        return

    ble = getattr(client, "client", None)
    if ble is None:
        raise RuntimeError("No active wireless transport on VCI client")

    step = await _resolve_ble_write_chunk_size(ble)
    for idx in range(0, len(encoded), step):
        await ble.write_gatt_char(NUS_RX_CHAR_UUID, encoded[idx : idx + step], response=False)


async def send_ota_command(
    client,
    msg_type: int,
    payload: bytes = b"",
    timeout: float = OTA_DATA_TIMEOUT_S,
    max_retries: int = 0,
) -> DpduFrame:
    """Send an ICD v1.1 FOTA command (CLL_ID=0x00, COP_ID=0x00) and wait for its 0x80 ACK.

    Validates Echo_Msg_Type == msg_type on every 0x80 ACK and retries up to `max_retries`
    times on transport timeout or VCI RX framing/CRC error (0x83, 0x9002).
    """
    last_err: Optional[Exception] = None

    for attempt in range(max_retries + 1):
        req = DpduFrame(msg_type=msg_type, cll_id=0, cop_id=0, status=0, payload=payload)
        encoded = req.encode()

        await _write_wire_frame(client, encoded)

        deadline = time.monotonic() + timeout
        crc_retry = False
        while time.monotonic() < deadline:
            remaining = max(0.05, deadline - time.monotonic())
            try:
                frame = await client.recv_frame(timeout=remaining)
            except asyncio.TimeoutError:
                last_err = TimeoutError(
                    f"Timed out waiting for 0x80 ACK to FOTA cmd 0x{msg_type:02X} "
                    f"(attempt {attempt + 1}/{max_retries + 1})"
                )
                break

            if frame.msg_type == PDU_EVT_CMD_ACK and frame.cll_id == 0 and frame.cop_id == 0:
                if len(frame.payload) < 1 or frame.payload[0] != msg_type:
                    echo = frame.payload[0] if frame.payload else None
                    raise ValueError(
                        f"ICD v1.1 FOTA ACK Echo_Msg_Type mismatch: expected 0x{msg_type:02X}, got {echo}"
                    )
                return frame

            if frame.msg_type == PDU_IT_ERROR and len(frame.payload) >= 8:
                _, err_code, _subcode = struct.unpack("<IHH", frame.payload[:8])
                if err_code == PDU_ERR_EVT_RX_ERROR:
                    last_err = RuntimeError(
                        f"VCI reported RX/CRC error for FOTA cmd 0x{msg_type:02X} "
                        f"(attempt {attempt + 1}/{max_retries + 1})"
                    )
                    crc_retry = True
                    break

        if not crc_retry and last_err is None:
            last_err = TimeoutError(f"Timed out waiting for 0x80 ACK to FOTA cmd 0x{msg_type:02X}")

    raise last_err or TimeoutError(f"FOTA cmd 0x{msg_type:02X} failed after retries")


async def _best_effort_abort(client) -> None:
    """Send PDU_CMD_FOTA_ABORT (0x73) ignoring transport errors."""
    try:
        await send_ota_command(client, PDU_CMD_FOTA_ABORT, b"", timeout=OTA_ABORT_TIMEOUT_S, max_retries=0)
    except Exception:
        pass


async def _reconnect_and_verify(
    transport: str,
    address: Optional[str],
    device_name: str,
    reboot_timeout_s: float,
    connect_fn: Optional[Callable] = None,
) -> Tuple[int, str]:
    """Wait for the VCI to reboot, reconnect over Bluetooth, and query PDUGetVersion."""
    if connect_fn is None:
        from bt_classic_client import connect_vci_auto
        connect_fn = connect_vci_auto

    await asyncio.sleep(OTA_REBOOT_INITIAL_WAIT_S)
    deadline = time.monotonic() + max(1.0, reboot_timeout_s)
    last_err: Optional[Exception] = None

    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()
        if remaining <= 0.2:
            break
        client = None
        try:
            client, used, _peer = await connect_fn(
                device_name=device_name,
                address=address,
                transport=transport,
                bt_classic_timeout=min(4.0, remaining),
                ble_timeout=min(6.0, remaining),
            )
            ver_info = await client.get_version_info()
            return ver_info["fw_version"], used
        except Exception as exc:
            last_err = exc
            await asyncio.sleep(min(OTA_RECONNECT_RETRY_S, max(0.1, deadline - time.monotonic())))
        finally:
            if client is not None:
                try:
                    await client.close()
                except Exception:
                    pass

    raise TimeoutError(
        f"Timed out after {reboot_timeout_s:.0f}s waiting for VCI to reconnect after reboot"
        + (f" ({last_err})" if last_err else "")
    )


class _OtaTransferError(Exception):
    """Internal exception unifying OTA protocol rejection and transfer failures."""

    def __init__(self, message: str, bytes_sent: int = 0, need_abort: bool = False):
        super().__init__(message)
        self.bytes_sent = bytes_sent
        self.need_abort = need_abort


def _error_result(
    message: str,
    exit_code: int,
    transport_used: str,
    start_time: float,
    pre_fw_version: Optional[int] = None,
    bytes_sent: int = 0,
) -> OtaResult:
    """Construct a failed OtaResult with consistent timing and fields."""
    return OtaResult(
        success=False,
        transport_used=transport_used,
        pre_fw_version=pre_fw_version,
        post_fw_version=None,
        bytes_sent=bytes_sent,
        elapsed_s=time.monotonic() - start_time,
        error_message=message,
        exit_code=exit_code,
    )


async def _query_pre_version(client) -> Optional[int]:
    """Query and display the current VCI firmware version before OTA begins (FR-013)."""
    try:
        ver_info = await client.get_version_info()
        fw_ver = ver_info["fw_version"]
        print(
            f"[OTA] Current VCI FW : {format_version_u32(fw_ver)} "
            f"(MAC {ver_info['serial_mac']})"
        )
        return fw_ver
    except Exception as exc:
        print(f"[OTA] Warning: Could not query pre-update FW version ({exc})")
        return None


async def _ota_begin(client, total_size: int, svn: int = 0) -> Tuple[int, int]:
    """Send ICD v1.1 FOTA_BEGIN (0x70): [Image_Size(4B) | SVN(2B)] -> [Max_Chunk(2B) | Slot_Size(4B)]."""
    begin_payload = struct.pack("<IH", total_size, svn)
    ack = await send_ota_command(
        client,
        PDU_CMD_FOTA_BEGIN,
        payload=begin_payload,
        timeout=OTA_BEGIN_TIMEOUT_S,
        max_retries=0,
    )
    if ack.status != PDU_STATUS_NOERROR:
        raise _OtaTransferError(
            f"VCI rejected FOTA_BEGIN: {format_status_code(ack.status)}"
        )
    data = ack_payload(ack)
    if len(data) < 6:
        raise _OtaTransferError(
            f"Malformed FOTA_BEGIN ACK payload ({len(data)} bytes)"
        )
    max_chunk_size, slot_size = struct.unpack("<HI", data[:6])
    if max_chunk_size == 0:
        raise _OtaTransferError("VCI negotiated invalid max_chunk_size=0")
    return max_chunk_size, slot_size


async def _ota_stream_chunks(
    client,
    fw_bytes: bytes,
    max_chunk_size: int,
    xfer_start: float,
    progress_cb: Optional[Callable[[int, int, float], None]],
) -> int:
    """Stream firmware bytes sequentially via ICD v1.1 FOTA_DATA (0x71) with progress reporting."""
    total_size = len(fw_bytes)
    bytes_sent = 0
    last_progress_ts = 0.0

    while bytes_sent < total_size:
        chunk = fw_bytes[bytes_sent : bytes_sent + max_chunk_size]
        data_payload = struct.pack("<I", bytes_sent) + chunk
        ack = await send_ota_command(
            client,
            PDU_CMD_FOTA_DATA,
            payload=data_payload,
            timeout=OTA_DATA_TIMEOUT_S,
            max_retries=OTA_DATA_MAX_RETRIES,
        )
        if ack.status != PDU_STATUS_NOERROR:
            raise _OtaTransferError(
                f"VCI rejected FOTA_DATA at offset {bytes_sent}: {format_status_code(ack.status)}",
                bytes_sent=bytes_sent,
                need_abort=True,
            )
        data = ack_payload(ack)
        if len(data) < 4:
            raise _OtaTransferError(
                f"Malformed FOTA_DATA ACK payload ({len(data)} bytes)",
                bytes_sent=bytes_sent,
                need_abort=True,
            )
        next_offset = struct.unpack("<I", data[:4])[0]
        expected_next = bytes_sent + len(chunk)
        if next_offset != expected_next:
            raise _OtaTransferError(
                f"VCI offset mismatch: expected {expected_next}, got {next_offset}",
                bytes_sent=bytes_sent,
                need_abort=True,
            )

        bytes_sent = next_offset
        now = time.monotonic()
        if (now - last_progress_ts) >= OTA_PROGRESS_INTERVAL_S or bytes_sent == total_size:
            last_progress_ts = now
            elapsed_xfer = now - xfer_start
            if progress_cb is not None:
                progress_cb(bytes_sent, total_size, elapsed_xfer)
            else:
                line = format_progress_line(bytes_sent, total_size, elapsed_xfer)
                end_char = "\n" if bytes_sent == total_size else "\r"
                sys.stdout.write(line + end_char)
                sys.stdout.flush()

    return bytes_sent


async def _ota_verify(client, sha256_digest: bytes, bytes_sent: int) -> None:
    """Send ICD v1.1 FOTA_VERIFY (0x72): [ECDSA_Sig(64B zero placeholder) | SHA256(32B)]."""
    print("[OTA] Verifying SHA-256 & ESP32 image on VCI...")
    verify_payload = (b"\x00" * VCI_OTA_ECDSA_SIG_LEN) + sha256_digest
    ack = await send_ota_command(
        client,
        PDU_CMD_FOTA_VERIFY,
        payload=verify_payload,
        timeout=OTA_COMMIT_TIMEOUT_S,
        max_retries=0,
    )
    if ack.status != PDU_STATUS_NOERROR:
        raise _OtaTransferError(
            f"VCI rejected FOTA_VERIFY: {format_status_code(ack.status)}",
            bytes_sent=bytes_sent,
            need_abort=False,
        )


async def run_firmware_update(
    bin_path: str,
    transport: str = "auto",
    address: Optional[str] = None,
    device_name: str = VCI_BLE_NAME,
    verify_reboot: bool = True,
    reboot_timeout_s: float = 30.0,
    existing_client: Optional[LeanDpduBleClient] = None,
    existing_transport: Optional[str] = None,
    progress_cb: Optional[Callable[[int, int, float], None]] = None,
    connect_fn: Optional[Callable] = None,
) -> OtaResult:
    """Execute the full end-to-end wireless Bluetooth OTA firmware update workflow."""
    start_time = time.monotonic()

    try:
        fw_bytes, sha256_digest = validate_firmware_file(bin_path)
    except (OSError, ValueError) as exc:
        return _error_result(str(exc), EXIT_INVALID_FILE, existing_transport or transport, start_time)

    total_size = len(fw_bytes)
    print(f"[OTA] Firmware image : {bin_path} ({total_size:,} bytes / {total_size / 1024.0:.1f} KB)")
    print(f"[OTA] SHA-256        : {sha256_digest.hex()}")

    client = existing_client
    transport_used = existing_transport or transport
    owns_client = existing_client is None

    if client is None:
        if connect_fn is None:
            from bt_classic_client import connect_vci_auto
            connect_fn = connect_vci_auto
        try:
            client, transport_used, peer_desc = await connect_fn(
                device_name=device_name,
                address=address,
                transport=transport,
            )
            print(f"[OTA] Connected      : {peer_desc}")
        except Exception as exc:
            return _error_result(
                f"Bluetooth connection failed: {exc}", EXIT_CONNECT_ERR, transport, start_time
            )

    pre_fw_ver: Optional[int] = None
    bytes_sent = 0
    ota_started = False

    try:
        pre_fw_ver = await _query_pre_version(client)
        max_chunk_size, slot_size = await _ota_begin(client, total_size, svn=0)
        ota_started = True
        print(
            f"[OTA] Session opened : max_chunk={max_chunk_size} B | "
            f"slot_size={slot_size / 1024.0:.1f} KB | transport={transport_used}"
        )

        xfer_start = time.monotonic()
        bytes_sent = await _ota_stream_chunks(client, fw_bytes, max_chunk_size, xfer_start, progress_cb)
        await _ota_verify(client, sha256_digest, bytes_sent)
        ota_started = False

        xfer_elapsed = time.monotonic() - xfer_start
        print(
            f"[OTA] Commit accepted! Transfer completed in {xfer_elapsed:.1f}s "
            f"({(total_size / 1024.0) / max(0.01, xfer_elapsed):.1f} KB/s). VCI rebooting..."
        )

    except _OtaTransferError as exc:
        if exc.need_abort and ota_started:
            await _best_effort_abort(client)
        return _error_result(
            str(exc), EXIT_TRANSFER_ERR, transport_used, start_time, pre_fw_ver, exc.bytes_sent
        )
    except (KeyboardInterrupt, asyncio.CancelledError):
        print("\n[OTA] Update interrupted by user — sending OTA_ABORT...")
        if ota_started:
            await _best_effort_abort(client)
        return _error_result(
            "Update aborted by user (KeyboardInterrupt)",
            EXIT_TRANSFER_ERR,
            transport_used,
            start_time,
            pre_fw_ver,
            bytes_sent,
        )
    except Exception as exc:
        if ota_started:
            await _best_effort_abort(client)
        return _error_result(
            f"OTA transfer failed: {exc}",
            EXIT_TRANSFER_ERR,
            transport_used,
            start_time,
            pre_fw_ver,
            bytes_sent,
        )
    finally:
        if owns_client or verify_reboot:
            try:
                await client.close()
            except Exception:
                pass

    post_fw_ver: Optional[int] = None
    if verify_reboot:
        print(f"[OTA] Waiting for VCI reboot & reconnecting (timeout {reboot_timeout_s:.0f}s)...")
        try:
            post_fw_ver, _reconn_transport = await _reconnect_and_verify(
                transport=transport,
                address=address,
                device_name=device_name,
                reboot_timeout_s=reboot_timeout_s,
                connect_fn=connect_fn,
            )
            pre_str = format_version_u32(pre_fw_ver) if pre_fw_ver is not None else "unknown"
            post_str = format_version_u32(post_fw_ver)
            suffix = " (re-flash)" if (pre_fw_ver is not None and pre_fw_ver == post_fw_ver) else ""
            print(f"[OTA] Verified VCI online! Firmware: {pre_str} -> {post_str}{suffix}")
        except Exception as exc:
            return _error_result(
                f"Post-reboot verification failed: {exc}",
                EXIT_VERIFY_TIMEOUT,
                transport_used,
                start_time,
                pre_fw_ver,
                bytes_sent,
            )

    return OtaResult(
        success=True,
        transport_used=transport_used,
        pre_fw_version=pre_fw_ver,
        post_fw_version=post_fw_ver,
        bytes_sent=bytes_sent,
        elapsed_s=time.monotonic() - start_time,
        error_message=None,
        exit_code=EXIT_OK,
    )
