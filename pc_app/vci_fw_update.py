#!/usr/bin/env python3
"""
pc_app/vci_fw_update.py — Standalone Wireless Bluetooth Firmware Updater CLI for ESP32-OBD-VCI.

Usage:
  python3 pc_app/vci_fw_update.py <firmware.bin> [--transport auto|bt-classic|ble] [--address MAC] [--no-verify]
"""

import argparse
import asyncio
import sys

from obd_scanner_app import VCI_BLE_NAME
from vci_ota import EXIT_OK, run_firmware_update


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Wireless Bluetooth OTA Firmware Updater for ESP32-OBD-VCI"
    )
    parser.add_argument(
        "firmware",
        help="Path to the compiled ESP32 firmware .bin image (e.g. .pio/build/esp32dev/firmware.bin)",
    )
    parser.add_argument(
        "--transport",
        choices=["auto", "bt-classic", "ble"],
        default="auto",
        help="Bluetooth transport policy (default: auto = BT Classic SPP first, BLE NUS fallback)",
    )
    parser.add_argument(
        "--address",
        default=None,
        help="Optional Bluetooth MAC address of the target ESP32-OBD-VCI",
    )
    parser.add_argument(
        "--name",
        default=VCI_BLE_NAME,
        help=f"Bluetooth device name prefix (default: {VCI_BLE_NAME})",
    )
    parser.add_argument(
        "--no-verify",
        action="store_true",
        help="Skip post-reboot reconnection and PDUGetVersion verification",
    )
    parser.add_argument(
        "--reboot-timeout",
        type=float,
        default=30.0,
        help="Seconds to wait for VCI to reconnect after reboot (default: 30.0)",
    )
    return parser


def main(argv=None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    result = asyncio.run(
        run_firmware_update(
            bin_path=args.firmware,
            transport=args.transport,
            address=args.address,
            device_name=args.name,
            verify_reboot=not args.no_verify,
            reboot_timeout_s=args.reboot_timeout,
        )
    )

    if not result.success:
        print(f"[OTA] ERROR: {result.error_message}", file=sys.stderr)
    return result.exit_code if not result.success else EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
