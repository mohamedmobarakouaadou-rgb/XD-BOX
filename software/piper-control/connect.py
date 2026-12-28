"""Optional reconnection of this bench's shared CAN adapter after a reboot."""
import json
import subprocess
import sys
import time
from pathlib import Path
from feedback import SERIAL

DISTRIBUTION = "Ubuntu-22.04"


def windows():
    if subprocess.run(["tasklist.exe", "/FI", "IMAGENAME eq ArmRobotUA*", "/NH"],
                      capture_output=True).stdout.lower().find(b"armrobotua") >= 0:
        raise RuntimeError("Close ArmRobotUA before connecting to WSL.")
    devices = json.loads(subprocess.check_output(["usbipd.exe", "state"]))["Devices"]
    wanted = "USB\\VID_1D50&PID_606F\\" + SERIAL
    matches = [d for d in devices if d.get("BusId") and d["InstanceId"].upper() == wanted]
    if len(matches) != 1:
        raise RuntimeError("Expected one matching candleLight on Windows. Check USB power and data cable.")
    device = matches[0]
    root = ["wsl.exe", "-d", DISTRIBUTION, "-u", "root", "--cd", str(Path(__file__).resolve().parent), "--"]
    if not device.get("ClientIPAddress"):
        if not device.get("PersistedGuid"):
            raise RuntimeError("Only after verifying the adapter, share it in an administrator terminal with usbipd bind --busid " + device["BusId"])
        subprocess.run(root + ["modprobe", "-a", "vhci_hcd", "gs_usb"], check=True)
        subprocess.run(["usbipd.exe", "attach", "--wsl", "--busid", device["BusId"]], check=True)
    subprocess.run(root + ["python3", "-B", "connect.py"], check=True)


def linux():
    from feedback import find_adapter, adapter
    for _ in range(40):
        try:
            net = find_adapter()
            break
        except RuntimeError:
            time.sleep(.1)
    else:
        raise RuntimeError("Expected adapter is not present in WSL. Check usbipd list and gs_usb.")
    if not (int((net / "flags").read_text(), 16) & 1):
        subprocess.run(["ip", "link", "set", "dev", net.name, "up", "type", "can", "bitrate", "1000000"], check=True)
    print(f"Verified {adapter()} at 1 Mbit/s. No arm commands sent.")


if __name__ == "__main__":
    try:
        windows() if sys.platform == "win32" else linux()
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"Connection failed: {exc}")
