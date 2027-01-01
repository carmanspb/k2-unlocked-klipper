# SPDX-License-Identifier: GPL-3.0-or-later
"""Compatibility alias for the Hardware Bus service client."""
from .k2_hardware_bus_client import (
    PACK_HEAD, PACK_LEN_MIN, PACK_LEN_MAX, CFS_DISCOVERY_ADDR,
    CFS_DISCOVERY_FUNC, CFS_DISCOVERY_WINDOW, crc8, build_485_body,
    build_485_frame, check_485_frame_crc, get_address_desc, get_func_desc,
    K2HardwareBusClient, Serial_485_Wrapper, load_config_prefix,
    BusDeferred, BusReadFenced, BusReadAmbiguous, BusReadTimeout,
    BusProtectionLeaseConflict, BusDriverNotReady,
)
