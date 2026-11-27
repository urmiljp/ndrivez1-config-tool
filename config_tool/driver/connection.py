"""Opening an NDrive Z1 through the vendor SDK, and a read-only proxy for it.

open_driver() yields the unguarded driver. The ReadOnlyDriver proxy of open_readonly()
exposes ONLY the getters in vendor_tables.READ_ONLY_GETTERS; any other attribute access
raises PermissionError, so it cannot energize, reconfigure, or persist anything.
"""
from __future__ import annotations

import time
from contextlib import contextmanager

from config_tool.driver.vendor_tables import DENYLIST, READ_ONLY_GETTERS

INIT_SETTLE_S = 2.0  # vendor examples wait 2 s after creating the Driver
DISCOVERY_TIMEOUT_S = 3.0


class ReadOnlyDriver:
    __slots__ = ("_drv",)

    def __init__(self, drv):
        object.__setattr__(self, "_drv", drv)

    def __getattr__(self, name):
        if name in DENYLIST or name not in READ_ONLY_GETTERS:
            raise PermissionError(f"ReadOnlyDriver: '{name}' is not an allowlisted read-only getter")
        return getattr(object.__getattribute__(self, "_drv"), name)

    def __setattr__(self, name, value):
        raise PermissionError("ReadOnlyDriver is immutable")


class ConnectError(RuntimeError):
    pass


def _open_iface(kind: str, port: str):
    import nmotion_transport as nt  # imported lazily so tests never need the SDK
    if kind == "usb":
        iface = nt.USBInterface(port)
    elif kind == "can":
        iface = nt.CANInterface(port)
    else:
        raise ValueError(f"unknown interface kind {kind!r}")
    # The vendor wrapper swallows init failures (prints and returns), so verify.
    try:
        iface.getInterface()
    except AttributeError as e:
        raise ConnectError(f"interface {port} failed to initialise") from e
    return iface


def _discover(iface, timeout_s: float = DISCOVERY_TIMEOUT_S, poll_s: float = 0.1):
    """Poll for devices: the list stays empty until a heartbeat has arrived (<0.5 s measured)."""
    deadline = time.monotonic() + timeout_s
    while True:
        devices = iface.getConnectedDevices()
        if devices or time.monotonic() >= deadline:
            return devices
        time.sleep(poll_s)


@contextmanager
def open_driver(kind: str = "usb", port: str = "/dev/ttyACM0", node_id: int | None = None,
                settle_s: float = INIT_SETTLE_S, log=print):
    """Yield (raw Driver, iface, node_id). Always closes the interface.

    The raw driver is unguarded: callers must wrap it in an allowlisting proxy.
    """
    import nmotion_transport as nt
    iface = _open_iface(kind, port)
    drv = None
    try:
        devices = _discover(iface)
        log(f"connected devices on {port}: {devices!r}")
        if node_id is None:
            ids = list(devices.keys()) if isinstance(devices, dict) else list(devices)
            if len(ids) != 1:
                raise ConnectError(f"expected exactly one device to auto-select, found {ids!r}; pass --node")
            node_id = int(ids[0])
        drv = nt.Driver(int(node_id), iface)
        time.sleep(settle_s)
        if not drv.isConnected():
            raise ConnectError(f"Driver node {node_id} reports not connected")
        st, *_ = drv.getFirmwareVersion()
        if st != 0:
            raise ConnectError(f"getFirmwareVersion returned status {st}")
        yield drv, iface, node_id
    finally:
        if drv is not None:
            del drv
        try:
            iface.close()
        except Exception as e:  # noqa: BLE001 - best-effort close, report it
            log(f"warning: iface.close() raised {e!r}")


@contextmanager
def open_readonly(kind: str = "usb", port: str = "/dev/ttyACM0", node_id: int | None = None,
                  settle_s: float = INIT_SETTLE_S, log=print):
    """Yield (ReadOnlyDriver, iface, node_id). Always closes the interface."""
    with open_driver(kind, port, node_id, settle_s, log) as (drv, iface, nid):
        yield ReadOnlyDriver(drv), iface, nid
