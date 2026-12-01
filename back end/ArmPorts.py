"""Which serial port is which arm: by the USB serial number of its servo bus adapter (Arms.json), never by COM order.

On 2026-11-17 both arms' bus boards (CH343 USB serial adapters, VID 1A86 PID 55D3) went onto one USB hub. Windows
numbered them COM4 (the right arm, the calibrated one the app was built around, USB serial 5AE6083452) and COM3 (the
second arm, 5AE6085304), and /ports listed COM4 first only because comports() happened to. The page connected
`selectedPort || ports[0]`: the day Windows listed COM3 first it would have connected the second arm with the first
arm's home, limits and zero pose. So:

- a port is an arm only when its adapter's USB serial number is that arm's in Arms.json (Identify, PortForArm);
- an automatic connect (a page opening on this PC) connects only the Primary arm, on its own adapter, and a port no arm
  claims, or one the bridge cannot identify, is never connected by itself (BridgeController.ConnectRefusal);
- a port that belongs to another arm is refused even on a Connect click: one arm's calibration never drives the other;
- /ports lists the Primary arm first, then the other arms, then the rest, so an older page's ports[0] is the right one.

A Connect click on a port no arm claims still connects (a replaced adapter has a new serial until Arms.json is
updated; the click is the operator's decision, as before). Run this file to see every port with its serial:

    python "back end\\ArmPorts.py"

Listing ports opens none of them (SetupAPI, about 5 ms).
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path
from typing import Any

import serial.tools.list_ports

ArmsFile = Path(os.environ.get("SO101_ARMS_FILE") or Path(__file__).with_name("Arms.json"))
# With no Arms.json (or an unreadable one) the primary arm keeps its name but has no serial: nothing is identified, so
# nothing connects by itself. Fail closed.
DefaultArms: dict[str, Any] = {"Primary": "right", "Arms": {"right": {"Label": "right arm", "UsbSerial": None}}}


def NormalizePort(Port: Any) -> str:
    """Compare serial ports by substance, not spelling (COM4, com4, \\\\.\\COM4 are one port)."""
    Text = str(Port or "").strip().upper()
    for Prefix in ("\\\\.\\", "\\??\\"):
        if Text.startswith(Prefix):
            Text = Text[len(Prefix):]
    return Text.rstrip("\\")


def NormalizeSerial(Serial: Any) -> str | None:
    Text = str(Serial or "").strip().upper()
    return Text or None


def LoadArms(File: Path | None = None) -> dict[str, Any]:
    """Arms.json: {"Primary": arm id, "Arms": {arm id: {"Label", "UsbSerial", ...}}}. Read on every call (a few hundred
    bytes; connects and port listings are rare), so an edit applies at the next one. Unreadable: DefaultArms."""
    Path_ = File or ArmsFile
    try:
        Data = json.loads(Path_.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return json.loads(json.dumps(DefaultArms))
    Arms = Data.get("Arms") if isinstance(Data, dict) else None
    if not isinstance(Arms, dict) or not Arms:
        return json.loads(json.dumps(DefaultArms))
    Clean = {str(Id): dict(Entry) for Id, Entry in Arms.items() if isinstance(Entry, dict)}
    Primary = str(Data.get("Primary") or next(iter(Clean)))
    if Primary not in Clean:
        Clean[Primary] = {"Label": f"{Primary} arm", "UsbSerial": None}
    return {**Data, "Primary": Primary, "Arms": Clean}


def PrimaryArm(Arms: dict[str, Any] | None = None) -> str:
    return (Arms or LoadArms())["Primary"]


def ArmLabel(ArmId: str | None, Arms: dict[str, Any] | None = None) -> str:
    if ArmId is None:
        return "no known arm"
    Entry = (Arms or LoadArms())["Arms"].get(ArmId) or {}
    return str(Entry.get("Label") or f"{ArmId} arm")


def ArmSerial(ArmId: str, Arms: dict[str, Any] | None = None) -> str | None:
    return NormalizeSerial(((Arms or LoadArms())["Arms"].get(ArmId) or {}).get("UsbSerial"))


def ArmForSerial(Serial: Any, Arms: dict[str, Any] | None = None) -> str | None:
    """The arm whose adapter has this USB serial number, or None (no serial, no arm claims it, or two arms do)."""
    Wanted = NormalizeSerial(Serial)
    if Wanted is None:
        return None
    Found = [Id for Id, Entry in (Arms or LoadArms())["Arms"].items() if NormalizeSerial(Entry.get("UsbSerial")) == Wanted]
    return Found[0] if len(Found) == 1 else None


def ComPorts() -> list[Any]:
    """serial.tools.list_ports.comports(), or [] when listing fails (then nothing is identified: fail closed)."""
    try:
        return list(serial.tools.list_ports.comports())
    except Exception as Exc:
        print(f"[arm-ports] could not list serial ports: {Exc}", file=sys.stderr)
        return []


def ListPorts(Arms: dict[str, Any] | None = None) -> list[dict[str, Any]]:
    """Every serial port, in comports() order, with its USB identity and the arm it is (None: no arm claims it)."""
    Arms = Arms or LoadArms()
    Out = []
    for Port in ComPorts():
        Serial = NormalizeSerial(getattr(Port, "serial_number", None))
        Vid, Pid = getattr(Port, "vid", None), getattr(Port, "pid", None)
        Out.append({"device": str(Port.device), "serial_number": Serial,
                    "vid": f"{Vid:04X}" if isinstance(Vid, int) else None, "pid": f"{Pid:04X}" if isinstance(Pid, int) else None,
                    "description": str(getattr(Port, "description", "") or ""),
                    "location": getattr(Port, "location", None), "arm": ArmForSerial(Serial, Arms)})
    # Two ports claiming one arm (two adapters with one serial: never seen; a clone could): that arm is on neither.
    Claims = [Each["arm"] for Each in Out]
    for Each in Out:
        if Each["arm"] is not None and Claims.count(Each["arm"]) > 1:
            Each["arm"] = None
            Each["ambiguous"] = True
    return Out


def Identify(Port: Any, Listing: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    """What the bridge knows of Port: {"port", "listed", "serial_number", "arm"}. A port that is not listed (gone, a
    test's fake name) has no serial and is no arm."""
    Wanted = NormalizePort(Port)
    for Each in (ListPorts() if Listing is None else Listing):
        if NormalizePort(Each["device"]) == Wanted:
            return {"port": Each["device"], "listed": True, "serial_number": Each["serial_number"], "arm": Each["arm"],
                    "ambiguous": bool(Each.get("ambiguous"))}
    return {"port": str(Port or ""), "listed": False, "serial_number": None, "arm": None, "ambiguous": False}


def PortForArm(ArmId: str, Listing: list[dict[str, Any]] | None = None) -> str | None:
    """The port the arm's adapter is on now, or None (unplugged, or not identified)."""
    for Each in (ListPorts() if Listing is None else Listing):
        if Each["arm"] == ArmId:
            return Each["device"]
    return None


def SortedDevices(Listing: list[dict[str, Any]], Arms: dict[str, Any] | None = None) -> list[str]:
    """Port names for /ports: the Primary arm's first, then the other arms' in Arms.json order, then every other port
    in comports() order. An older page connects ports[0]; this way that is the primary arm whatever COM it got."""
    Arms = Arms or LoadArms()
    Order = [Arms["Primary"], *(Id for Id in Arms["Arms"] if Id != Arms["Primary"])]
    Rank = {Id: Index for Index, Id in enumerate(Order)}
    Indexed = list(enumerate(Listing))
    Indexed.sort(key=lambda Pair: (Rank.get(Pair[1]["arm"], len(Order)), Pair[0]))
    return [Each["device"] for _, Each in Indexed]


def PortsReport(Arms: dict[str, Any] | None = None) -> dict[str, Any]:
    """GET /ports?detail=1: every port with its identity, and where each configured arm is now."""
    Arms = Arms or LoadArms()
    Listing = ListPorts(Arms)
    return {"ports": [{**Each, "label": ArmLabel(Each["arm"], Arms) if Each["arm"] else None} for Each in Listing],
            "order": SortedDevices(Listing, Arms), "primary": Arms["Primary"],
            "arms": {Id: {"label": ArmLabel(Id, Arms), "usb_serial": ArmSerial(Id, Arms), "port": PortForArm(Id, Listing)}
                     for Id in Arms["Arms"]}}


if __name__ == "__main__":
    Report = PortsReport()
    for Each in Report["ports"]:
        print(f"{Each['device']:<8} serial {Each['serial_number'] or '-':<14} {Each['vid'] or '----'}:{Each['pid'] or '----'}"
              f"  {Each['label'] or 'no arm claims it'}  ({Each['description']})")
    for Id, Arm in Report["arms"].items():
        print(f"{Id}: {Arm['label']}, USB serial {Arm['usb_serial'] or 'not set'}, {Arm['port'] or 'not plugged in'}")
