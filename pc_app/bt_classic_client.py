#!/usr/bin/env python3
"""
Bluetooth Classic (BR/EDR SPP v1.2, RFCOMM Ch 1) Async D-PDU Client & Dual-Mode Auto-Connector.

Connection Priority (Auto Mode):
  1. Attempt Bluetooth Classic (BR/EDR SPP, UUID 0x1101, RFCOMM Channel 1, Encrypted SSP Just Works).
  2. If BT Classic is unavailable or fails, automatically fall back to Bluetooth LE (GATT NUS).
"""

import asyncio
import socket
import struct
import time
from typing import Optional, Tuple

from dpdu_client import (
    DpduFrame,
    PDU_CMD_START_COM_PRIMITIVE,
    PDU_EVT_CMD_ACK,
)
from obd_scanner_app import (
    LeanDpduBleClient,
    VCI_BLE_NAME,
    ensure_bluez_just_works_agent,
)

SPP_SERVICE_UUID = "00001101-0000-1000-8000-00805f9b34fb"
SPP_RFCOMM_CHANNEL = 1


async def discover_bredr_vci_bluez(
    device_name_prefix: str = VCI_BLE_NAME,
    address: Optional[str] = None,
    scan_timeout: float = 6.0,
) -> Optional[Tuple[str, str, dict]]:
    """Discover the VCI over BR/EDR using BlueZ D-Bus ObjectManager & Adapter1.StartDiscovery.

    Returns (mac_address, device_name, properties_dict) or None if not found.
    """
    from dbus_fast import BusType, Variant
    from dbus_fast.aio import MessageBus

    bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
    try:
        introspection = await bus.introspect("org.bluez", "/")
        obj_mgr = bus.get_proxy_object("org.bluez", "/", introspection).get_interface(
            "org.freedesktop.DBus.ObjectManager"
        )

        def _match_device(objects: dict) -> Optional[Tuple[str, str, dict]]:
            for _path, ifaces in objects.items():
                dev = ifaces.get("org.bluez.Device1")
                if not dev:
                    continue
                addr = dev.get("Address").value if "Address" in dev else ""
                name = dev.get("Name").value if "Name" in dev else ""
                uuids = [u.lower() for u in (dev.get("UUIDs").value if "UUIDs" in dev else [])]
                dev_class = dev.get("Class").value if "Class" in dev else 0

                if address and addr.upper() == address.upper():
                    return addr, name or device_name_prefix, {k: v.value for k, v in dev.items()}

                # Prefer entries with BR/EDR Class or SPP UUID and matching name prefix
                if name.startswith(device_name_prefix) and (
                    SPP_SERVICE_UUID in uuids or dev_class != 0
                ):
                    return addr, name, {k: v.value for k, v in dev.items()}
            return None

        # 1. Fast check: already cached / bonded BR/EDR device
        objects = await obj_mgr.call_get_managed_objects()
        cached = _match_device(objects)
        if cached is not None:
            return cached

        # 2. Active BR/EDR Inquiry Scan via hci0
        adapter_intro = await bus.introspect("org.bluez", "/org/bluez/hci0")
        adapter = bus.get_proxy_object("org.bluez", "/org/bluez/hci0", adapter_intro).get_interface(
            "org.bluez.Adapter1"
        )
        try:
            await adapter.call_set_discovery_filter({"Transport": Variant("s", "bredr")})
        except Exception:
            pass

        started_here = False
        try:
            await adapter.call_start_discovery()
            started_here = True
        except Exception:
            pass

        deadline = time.time() + scan_timeout
        try:
            while time.time() < deadline:
                await asyncio.sleep(0.4)
                objects = await obj_mgr.call_get_managed_objects()
                found = _match_device(objects)
                if found is not None:
                    return found
        finally:
            if started_here:
                try:
                    await adapter.call_stop_discovery()
                except Exception:
                    pass

        return None
    finally:
        bus.disconnect()


async def ensure_bredr_paired_bluez(mac_address: str, timeout: float = 12.0) -> bool:
    """Ensure the BR/EDR device is paired via SSP 'Just Works' using BlueZ D-Bus."""
    from dbus_fast import BusType
    from dbus_fast.aio import MessageBus

    await ensure_bluez_just_works_agent()
    dev_path = f"/org/bluez/hci0/dev_{mac_address.upper().replace(':', '_')}"

    bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
    try:
        intro = await bus.introspect("org.bluez", dev_path)
        proxy = bus.get_proxy_object("org.bluez", dev_path, intro)
        props = proxy.get_interface("org.freedesktop.DBus.Properties")
        paired = (await props.call_get("org.bluez.Device1", "Paired")).value
        if paired:
            return True

        dev = proxy.get_interface("org.bluez.Device1")
        await asyncio.wait_for(dev.call_pair(), timeout=timeout)
        return True
    except Exception:
        return False
    finally:
        bus.disconnect()


class LeanDpduBtClassicClient(LeanDpduBleClient):
    """Async PC Host ISO 22900-2 App-Device IF Client over Bluetooth Classic SPP (RFCOMM Ch 1)."""

    def __init__(self, device_name: str = VCI_BLE_NAME, address: Optional[str] = None):
        super().__init__(device_name=device_name, address=address)
        self.sock: Optional[socket.socket] = None
        self._reader_task: Optional[asyncio.Task] = None
        self.peer_address: Optional[str] = address
        self.peer_name: str = device_name
        self.transport_name: str = "BT Classic (SPP RFCOMM Ch 1)"

    async def _rfcomm_reader_loop(self):
        loop = asyncio.get_running_loop()
        try:
            while self.sock is not None:
                data = await loop.sock_recv(self.sock, 4096)
                if not data:
                    break
                for b in data:
                    frame = self.parser.feed_byte(b)
                    if frame is not None:
                        self._rx_queue.put_nowait(frame)
        except (asyncio.CancelledError, OSError):
            pass

    async def connect_bt_classic(self, scan_timeout: float = 6.0, connect_timeout: float = 8.0) -> str:
        if not hasattr(socket, "AF_BLUETOOTH") or not hasattr(socket, "BTPROTO_RFCOMM"):
            raise RuntimeError("Python socket lacks AF_BLUETOOTH / BTPROTO_RFCOMM support on this OS")

        await ensure_bluez_just_works_agent()

        target_mac = self.address
        target_name = self.device_name
        if not target_mac:
            found = await discover_bredr_vci_bluez(
                device_name_prefix=self.device_name,
                address=self.address,
                scan_timeout=scan_timeout,
            )
            if found is None:
                raise RuntimeError(
                    f"Could not discover BR/EDR VCI '{self.device_name}' (SPP UUID {SPP_SERVICE_UUID})"
                )
            target_mac, target_name, _props = found

        # Ensure encrypted SSP 'Just Works' bond exists before RFCOMM Ch 1 connect
        await ensure_bredr_paired_bluez(target_mac, timeout=10.0)

        loop = asyncio.get_running_loop()
        sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        sock.setblocking(False)
        try:
            await asyncio.wait_for(
                loop.sock_connect(sock, (target_mac, SPP_RFCOMM_CHANNEL)),
                timeout=connect_timeout,
            )
        except Exception:
            sock.close()
            raise

        self.sock = sock
        self.peer_address = target_mac
        self.peer_name = target_name
        self.parser.reset()
        self._deferred.clear()
        while not self._rx_queue.empty():
            self._rx_queue.get_nowait()

        self._reader_task = asyncio.create_task(self._rfcomm_reader_loop())
        return f"{target_name} [{target_mac}] (BT Classic SPP RFCOMM Ch {SPP_RFCOMM_CHANNEL}, Encrypted)"

    async def connect_ble(self, scan_timeout: float = 8.0) -> str:
        """Alias so generic callers invoking connect_ble() can also use BT Classic seamlessly."""
        return await self.connect_bt_classic(scan_timeout=scan_timeout)

    async def close(self):
        if self._reader_task is not None:
            self._reader_task.cancel()
            try:
                await self._reader_task
            except BaseException:
                pass
            self._reader_task = None
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    async def send_raw(self, data: bytes):
        if self.sock is None:
            raise RuntimeError("BT Classic RFCOMM socket is not connected")
        loop = asyncio.get_running_loop()
        await loop.sock_sendall(self.sock, data)

    async def send_and_recv_ack(
        self,
        msg_type: int,
        payload: bytes = b"",
        cll_id: int = 0,
        cop_id: int = 0,
        timeout: float = 2.0,
    ) -> DpduFrame:
        if msg_type == PDU_CMD_START_COM_PRIMITIVE and cop_id == 0:
            cop_id = self.alloc_cop_id()
        req = DpduFrame(msg_type=msg_type, cll_id=cll_id, cop_id=cop_id, status=0, payload=payload)
        encoded = req.encode()
        skipped: list[DpduFrame] = []
        await self.send_raw(encoded)
        deadline = time.time() + timeout
        while time.time() < deadline:
            f = await self.recv_frame(timeout=max(0.05, deadline - time.time()))
            if f.msg_type == PDU_EVT_CMD_ACK and f.cll_id == cll_id and f.cop_id == cop_id:
                self._deferred = skipped + self._deferred
                if len(f.payload) < 1 or f.payload[0] != msg_type:
                    echo = f.payload[0] if f.payload else None
                    raise ValueError(
                        f"ICD v1.1 ACK Echo_Msg_Type mismatch over BT Classic: expected 0x{msg_type:02X}, got {echo}"
                    )
                return f
            skipped.append(f)
        raise TimeoutError(f"Timed out waiting for 0x80 ACK (msg_type=0x{msg_type:02X}) over BT Classic SPP")


async def connect_vci_auto(
    device_name: str = VCI_BLE_NAME,
    address: Optional[str] = None,
    transport: str = "auto",
    bt_classic_timeout: float = 5.0,
    ble_timeout: float = 8.0,
) -> Tuple[LeanDpduBleClient, str, str]:
    """Connect to the ESP32-OBD-VCI using the requested transport policy.

    When transport == 'auto':
      1. Try BT Classic (BR/EDR SPP RFCOMM Ch 1) first.
      2. If BT Classic is unavailable or fails, automatically fall back to BLE (GATT NUS).

    Returns (client, transport_used ['bt-classic' | 'ble'], peer_description).
    """
    if transport in ("auto", "bt-classic"):
        btc_client = LeanDpduBtClassicClient(device_name=device_name, address=address)
        try:
            peer_desc = await btc_client.connect_bt_classic(scan_timeout=bt_classic_timeout)
            return btc_client, "bt-classic", peer_desc
        except Exception as btc_err:
            await btc_client.close()
            if transport == "bt-classic":
                raise
            print(f"  [Auto-Connect] BT Classic unavailable ({btc_err}); falling back to BLE GATT NUS...")

    ble_client = LeanDpduBleClient(device_name=device_name, address=address)
    peer_desc = await ble_client.connect_ble(scan_timeout=ble_timeout)
    return ble_client, "ble", peer_desc
