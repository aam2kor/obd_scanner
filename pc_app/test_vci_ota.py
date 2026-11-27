#!/usr/bin/env python3
"""
pc_app/test_vci_ota.py — Developer Unit Tests for Wireless Bluetooth OTA Engine & CLI.
"""

import asyncio
import hashlib
import os
import struct
import tempfile
import unittest
from unittest.mock import patch

from dpdu_client import (
    DpduFrame,
    DpduStreamParser,
    PDU_CMD_OTA_ABORT,
    PDU_CMD_OTA_BEGIN,
    PDU_CMD_OTA_COMMIT,
    PDU_CMD_OTA_DATA,
    PDU_ERR_CRC_MISMATCH,
    PDU_ERR_EVT_RX_ERROR,
    PDU_ERR_OTA_ACTIVE_CLL,
    PDU_ERR_OTA_FLASH_ERR,
    PDU_ERR_OTA_VERIFY_FAILED,
    PDU_EVT_CMD_ACK,
    PDU_IT_ERROR,
    PDU_STATUS_NOERROR,
    format_status_code,
)
import vci_fw_update
from vci_ota import (
    EXIT_CONNECT_ERR,
    EXIT_INVALID_FILE,
    EXIT_OK,
    EXIT_TRANSFER_ERR,
    EXIT_VERIFY_TIMEOUT,
    format_progress_line,
    run_firmware_update,
    validate_firmware_file,
)


class MockBtClassicOtaVci:
    """In-memory mock VCI implementing the 0xAA55 wire protocol & OTA state machine."""

    def __init__(
        self,
        fw_version: int = 0x00020100,
        max_chunk: int = 2048,
        slot_size: int = 0x1F0000,
        begin_status: int = PDU_STATUS_NOERROR,
        data_err_at_offset: int = -1,
        data_err_status: int = PDU_ERR_OTA_FLASH_ERR,
        commit_status: int = PDU_STATUS_NOERROR,
        inject_crc_err_once_at_offset: int = -1,
    ):
        self.fw_version = fw_version
        self.max_chunk = max_chunk
        self.slot_size = slot_size
        self.begin_status = begin_status
        self.data_err_at_offset = data_err_at_offset
        self.data_err_status = data_err_status
        self.commit_status = commit_status
        self.inject_crc_err_once_at_offset = inject_crc_err_once_at_offset
        self._crc_injected = False

        self.parser = DpduStreamParser()
        self._rx_queue: asyncio.Queue[DpduFrame] = asyncio.Queue()
        self._next_cop_id = 1
        self.closed = False
        self.aborted = False
        self.received_image = bytearray()
        self.expected_sha = b""
        self.expected_size = 0

    def alloc_cop_id(self) -> int:
        cid = self._next_cop_id
        self._next_cop_id = (self._next_cop_id % 254) + 1
        return cid

    async def get_version_info(self) -> dict:
        return {
            "fw_version": self.fw_version,
            "fw_str": f"v{(self.fw_version >> 16) & 0xFF}.{(self.fw_version >> 8) & 0xFF}.{self.fw_version & 0xFF}",
            "hw_version": 0x00010000,
            "hw_str": "v1.0.0",
            "serial_mac": "AA:BB:CC:DD:EE:FF",
        }

    async def close(self):
        self.closed = True

    async def recv_frame(self, timeout: float = 2.0) -> DpduFrame:
        return await asyncio.wait_for(self._rx_queue.get(), timeout=timeout)

    async def send_raw(self, data: bytes):
        for b in data:
            frame = self.parser.feed_byte(b)
            if frame is not None:
                self._handle_frame(frame)

    def _enqueue_ack(self, cop_id: int, status: int, payload: bytes = b""):
        self._rx_queue.put_nowait(
            DpduFrame(
                msg_type=PDU_EVT_CMD_ACK,
                cll_id=0,
                cop_id=cop_id,
                status=status,
                payload=payload,
            )
        )

    def _handle_frame(self, frame: DpduFrame):
        if frame.msg_type == PDU_CMD_OTA_BEGIN:
            if self.begin_status != PDU_STATUS_NOERROR:
                self._enqueue_ack(frame.cop_id, self.begin_status)
                return
            self.expected_size = struct.unpack("<I", frame.payload[:4])[0]
            self.expected_sha = frame.payload[4:36]
            self.received_image = bytearray()
            rsp = struct.pack("<HI", self.max_chunk, self.slot_size)
            self._enqueue_ack(frame.cop_id, PDU_STATUS_NOERROR, rsp)

        elif frame.msg_type == PDU_CMD_OTA_DATA:
            offset = struct.unpack("<I", frame.payload[:4])[0]
            chunk = frame.payload[4:]
            if self.data_err_at_offset >= 0 and offset == self.data_err_at_offset:
                self._enqueue_ack(frame.cop_id, self.data_err_status)
                return
            if (
                self.inject_crc_err_once_at_offset >= 0
                and offset == self.inject_crc_err_once_at_offset
                and not self._crc_injected
            ):
                self._crc_injected = True
                err_pld = struct.pack("<IHH", 1000, PDU_ERR_EVT_RX_ERROR, PDU_ERR_CRC_MISMATCH)
                self._rx_queue.put_nowait(
                    DpduFrame(msg_type=PDU_IT_ERROR, cll_id=0, cop_id=frame.cop_id, status=0, payload=err_pld)
                )
                return

            assert offset == len(self.received_image)
            self.received_image.extend(chunk)
            self._enqueue_ack(frame.cop_id, PDU_STATUS_NOERROR, struct.pack("<I", len(self.received_image)))

        elif frame.msg_type == PDU_CMD_OTA_COMMIT:
            if self.commit_status != PDU_STATUS_NOERROR:
                self._enqueue_ack(frame.cop_id, self.commit_status)
                return
            actual_sha = hashlib.sha256(self.received_image).digest()
            if len(self.received_image) != self.expected_size or actual_sha != self.expected_sha:
                self._enqueue_ack(frame.cop_id, PDU_ERR_OTA_VERIFY_FAILED)
                return
            self._enqueue_ack(frame.cop_id, PDU_STATUS_NOERROR)

        elif frame.msg_type == PDU_CMD_OTA_ABORT:
            self.aborted = True
            self._enqueue_ack(frame.cop_id, PDU_STATUS_NOERROR)


class MockBleTransportClient:
    """Mock BLE client verifying MTU-sliced write_gatt_char(..., response=False)."""

    def __init__(self, backend: MockBtClassicOtaVci, mtu_size: int = 247):
        self._backend = backend
        self.mtu_size = mtu_size
        self.write_sizes: list[int] = []
        self.client = self

    def alloc_cop_id(self) -> int:
        return self._backend.alloc_cop_id()

    async def get_version_info(self) -> dict:
        return await self._backend.get_version_info()

    async def close(self):
        await self._backend.close()

    async def recv_frame(self, timeout: float = 2.0) -> DpduFrame:
        return await self._backend.recv_frame(timeout=timeout)

    async def write_gatt_char(self, _uuid: str, data: bytes, response: bool = False):
        assert response is False
        self.write_sizes.append(len(data))
        await self._backend.send_raw(data)


class TestVciOtaUnit(unittest.TestCase):
    def setUp(self):
        self._tmpdir = tempfile.TemporaryDirectory()
        self.bin_path = os.path.join(self._tmpdir.name, "firmware.bin")
        self.sample_image = bytes((i * 31) & 0xFF for i in range(5000))
        with open(self.bin_path, "wb") as f:
            f.write(self.sample_image)

    def tearDown(self):
        self._tmpdir.cleanup()

    def test_validate_firmware_file_valid(self):
        data, digest = validate_firmware_file(self.bin_path)
        self.assertEqual(data, self.sample_image)
        self.assertEqual(digest, hashlib.sha256(self.sample_image).digest())
        self.assertEqual(len(digest), 32)

    def test_validate_firmware_file_errors(self):
        with self.assertRaises(FileNotFoundError):
            validate_firmware_file(os.path.join(self._tmpdir.name, "missing.bin"))

        empty_path = os.path.join(self._tmpdir.name, "empty.bin")
        with open(empty_path, "wb"):
            pass
        with self.assertRaises(ValueError):
            validate_firmware_file(empty_path)

        with self.assertRaises(ValueError):
            validate_firmware_file(self._tmpdir.name)

    def test_format_progress_line_and_status_names(self):
        line = format_progress_line(512 * 1024, 1024 * 1024, 10.0)
        self.assertIn("50.0%", line)
        self.assertIn("512.0 / 1024.0 KB", line)
        self.assertIn("KB/s", line)
        self.assertIn("ETA", line)
        self.assertEqual(format_status_code(PDU_ERR_OTA_ACTIVE_CLL), "OTA_ACTIVE_CLL (0x11)")
        self.assertEqual(format_status_code(PDU_ERR_OTA_VERIFY_FAILED), "OTA_VERIFY_FAILED (0x15)")

    def test_happy_path_bt_classic_and_post_reboot_verify(self):
        vci_pre = MockBtClassicOtaVci(fw_version=0x00020100, max_chunk=2048)
        vci_post = MockBtClassicOtaVci(fw_version=0x00020200, max_chunk=2048)
        connect_calls = 0
        progress_events = []

        async def mock_connect(**_kwargs):
            nonlocal connect_calls
            connect_calls += 1
            if connect_calls == 1:
                return vci_pre, "bt-classic", "MockVCI (BT Classic)"
            return vci_post, "bt-classic", "MockVCI (BT Classic)"

        with patch("vci_ota.OTA_REBOOT_INITIAL_WAIT_S", 0.01):
            res = asyncio.run(
                run_firmware_update(
                    bin_path=self.bin_path,
                    transport="bt-classic",
                    verify_reboot=True,
                    reboot_timeout_s=5.0,
                    progress_cb=lambda sent, total, elapsed: progress_events.append((sent, total)),
                    connect_fn=mock_connect,
                )
            )

        self.assertTrue(res.success)
        self.assertEqual(res.exit_code, EXIT_OK)
        self.assertEqual(res.pre_fw_version, 0x00020100)
        self.assertEqual(res.post_fw_version, 0x00020200)
        self.assertEqual(res.bytes_sent, len(self.sample_image))
        self.assertEqual(bytes(vci_pre.received_image), self.sample_image)
        self.assertTrue(vci_pre.closed)
        self.assertTrue(vci_post.closed)
        self.assertTrue(len(progress_events) >= 1)
        self.assertEqual(progress_events[-1], (len(self.sample_image), len(self.sample_image)))

    def test_ble_mtu_chunking_and_crc_retry(self):
        backend = MockBtClassicOtaVci(
            fw_version=0x00020100,
            max_chunk=1024,
            inject_crc_err_once_at_offset=1024,
        )
        ble_mock = MockBleTransportClient(backend, mtu_size=247)

        async def mock_connect(**_kwargs):
            return ble_mock, "ble", "MockVCI (BLE)"

        res = asyncio.run(
            run_firmware_update(
                bin_path=self.bin_path,
                transport="ble",
                verify_reboot=False,
                connect_fn=mock_connect,
            )
        )

        self.assertTrue(res.success)
        self.assertEqual(res.bytes_sent, len(self.sample_image))
        self.assertEqual(bytes(backend.received_image), self.sample_image)
        self.assertTrue(all(sz <= 244 for sz in ble_mock.write_sizes))

    def test_reject_active_cll(self):
        vci = MockBtClassicOtaVci(begin_status=PDU_ERR_OTA_ACTIVE_CLL)

        async def mock_connect(**_kwargs):
            return vci, "bt-classic", "MockVCI"

        res = asyncio.run(
            run_firmware_update(
                bin_path=self.bin_path,
                verify_reboot=False,
                connect_fn=mock_connect,
            )
        )
        self.assertFalse(res.success)
        self.assertEqual(res.exit_code, EXIT_TRANSFER_ERR)
        self.assertIn("OTA_ACTIVE_CLL", res.error_message)

    def test_reject_commit_verify_failed(self):
        vci = MockBtClassicOtaVci(commit_status=PDU_ERR_OTA_VERIFY_FAILED)

        async def mock_connect(**_kwargs):
            return vci, "bt-classic", "MockVCI"

        res = asyncio.run(
            run_firmware_update(
                bin_path=self.bin_path,
                verify_reboot=False,
                connect_fn=mock_connect,
            )
        )
        self.assertFalse(res.success)
        self.assertEqual(res.exit_code, EXIT_TRANSFER_ERR)
        self.assertIn("OTA_VERIFY_FAILED", res.error_message)

    def test_exit_codes_for_invalid_file_connect_and_reboot_timeout(self):
        res_file = asyncio.run(run_firmware_update(bin_path="/nonexistent/fw.bin"))
        self.assertEqual(res_file.exit_code, EXIT_INVALID_FILE)

        async def failing_connect(**_kwargs):
            raise RuntimeError("No adapter")

        res_conn = asyncio.run(
            run_firmware_update(bin_path=self.bin_path, connect_fn=failing_connect)
        )
        self.assertEqual(res_conn.exit_code, EXIT_CONNECT_ERR)

        vci = MockBtClassicOtaVci()
        calls = 0

        async def fail_on_reconnect(**_kwargs):
            nonlocal calls
            calls += 1
            if calls == 1:
                return vci, "bt-classic", "MockVCI"
            raise RuntimeError("Still rebooting")

        with patch("vci_ota.OTA_REBOOT_INITIAL_WAIT_S", 0.01), patch("vci_ota.OTA_RECONNECT_RETRY_S", 0.05):
            res_timeout = asyncio.run(
                run_firmware_update(
                    bin_path=self.bin_path,
                    verify_reboot=True,
                    reboot_timeout_s=0.3,
                    connect_fn=fail_on_reconnect,
                )
            )
        self.assertFalse(res_timeout.success)
        self.assertEqual(res_timeout.exit_code, EXIT_VERIFY_TIMEOUT)

    def test_standalone_cli_invalid_file_exit_code(self):
        rc = vci_fw_update.main(["/nonexistent/firmware.bin", "--no-verify"])
        self.assertEqual(rc, EXIT_INVALID_FILE)

    def test_mid_transfer_data_error_sends_abort(self):
        vci = MockBtClassicOtaVci(
            max_chunk=1024,
            data_err_at_offset=1024,
            data_err_status=PDU_ERR_OTA_FLASH_ERR,
        )

        async def mock_connect(**_kwargs):
            return vci, "bt-classic", "MockVCI"

        res = asyncio.run(
            run_firmware_update(
                bin_path=self.bin_path,
                verify_reboot=False,
                connect_fn=mock_connect,
            )
        )
        self.assertFalse(res.success)
        self.assertEqual(res.exit_code, EXIT_TRANSFER_ERR)
        self.assertTrue(vci.aborted)
        self.assertEqual(res.bytes_sent, 1024)
        self.assertIn("OTA_FLASH_ERR", res.error_message)

    def test_cancelled_error_mid_transfer_sends_abort(self):
        vci = MockBtClassicOtaVci(max_chunk=1024)

        async def mock_connect(**_kwargs):
            return vci, "bt-classic", "MockVCI"

        def cancel_on_progress(sent: int, _total: int, _elapsed: float):
            if sent >= 1024:
                raise asyncio.CancelledError()

        res = asyncio.run(
            run_firmware_update(
                bin_path=self.bin_path,
                verify_reboot=False,
                progress_cb=cancel_on_progress,
                connect_fn=mock_connect,
            )
        )
        self.assertFalse(res.success)
        self.assertEqual(res.exit_code, EXIT_TRANSFER_ERR)
        self.assertTrue(vci.aborted)

    def test_ble_bluez_mtu_acquisition_prevents_20b_fallback(self):
        """Regression test for BUG-001: ensure BlueZ _acquire_mtu() is called before slicing BLE writes."""
        vci_backend = MockBtClassicOtaVci(fw_version=0x00020100, max_chunk=1024)

        class _FakeBluezBackend:
            def __init__(self):
                self._mtu_size = None
                self.acquire_calls = 0

            async def _acquire_mtu(self):
                self.acquire_calls += 1
                self._mtu_size = 256

        class _FakeBleakClient:
            def __init__(self):
                self._backend = _FakeBluezBackend()
                self.write_sizes: list[int] = []

            @property
            def mtu_size(self):
                return self._backend._mtu_size if self._backend._mtu_size is not None else 23

            async def write_gatt_char(self, _uuid: str, data: bytes, response: bool = False):
                assert response is False
                self.write_sizes.append(len(data))
                await vci_backend.send_raw(data)

        ble_mock = MockBleTransportClient(vci_backend, mtu_size=23)
        ble_mock.client = _FakeBleakClient()

        async def mock_connect(**_kwargs):
            return ble_mock, "ble", "MockVCI (BlueZ BLE)"

        res = asyncio.run(
            run_firmware_update(
                bin_path=self.bin_path,
                transport="ble",
                verify_reboot=False,
                connect_fn=mock_connect,
            )
        )
        self.assertTrue(res.success)
        self.assertEqual(ble_mock.client._backend.acquire_calls, 1)
        # 1038-byte OTA_DATA frames must be sliced into 244-byte writes (5 writes/frame), NOT 20-byte writes
        self.assertIn(244, ble_mock.client.write_sizes)
        self.assertTrue(all(sz <= 244 for sz in ble_mock.client.write_sizes))


if __name__ == "__main__":
    unittest.main()
