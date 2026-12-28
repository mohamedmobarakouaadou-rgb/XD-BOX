"""Windows entry point. DS4 on Windows, CAN confined to one Ubuntu process."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

from controls import Pad

ROOT = Path(__file__).resolve().parent
DISTRO = "Ubuntu-22.04"


def worker(*args):
    return ["wsl.exe", "-d", DISTRO, "--cd", str(ROOT), "--", "env",
            "OPENBLAS_NUM_THREADS=1", "python3", "-B", "-u", *args]


def connect():
    sys.path.insert(0, str(Path(os.environ["LOCALAPPDATA"]) / "PiperPilotLocal" / "deps"))
    try:
        import hid
    except ImportError:
        raise RuntimeError("Run Install.cmd first to install hidapi for Windows.")
    pads = [item for item in hid.enumerate(0x054c, 0x09cc)
            if item["usage_page"] == 1 and item["usage"] == 5 and item["bus_type"] == 1]
    if len(pads) != 1:
        raise RuntimeError("Connect exactly one wired PS4 controller (054C:09CC) to Windows. See README.")
    device = hid.device()
    device.open_path(pads[0]["path"])
    return device


class Reader:
    def __init__(self, done):
        self.done = done
        self.sample = None
        self.error = ""
        self.thread = threading.Thread(target=self._read, daemon=True)

    def start(self):
        self.thread.start()
        until = time.monotonic() + 3
        while self.sample is None and not self.error and time.monotonic() < until:
            time.sleep(.01)
        if self.error or not self.sample:
            raise RuntimeError(self.error or "No fresh DS4 USB reports.")

    def _read(self):
        device = None
        try:
            device = connect()
            last_key = None
            prior = Pad()
            number = releases = 0
            last = last_usb = time.monotonic()
            discard_until = last
            while not self.done.is_set():
                raw = bytes(device.read(64, 25))
                stamp = time.monotonic()
                if stamp-last_usb > (.30 if number else 1.0):
                    raise RuntimeError("USB stopped delivering reports. Check controller and restart.")
                if not raw:
                    continue
                if number and stamp-last_usb >= .080:
                    # Do not renew the previous lease with queued reports after
                    # a scheduling pause. The worker sees the old timestamp
                    # expire and requires a fresh neutral interval.
                    discard_until = stamp + .10
                last_usb = stamp
                pad = Pad.parse(raw)
                # Some wired controllers repeat a sample 2-3 times. Do not refresh
                # its age until the counter or the device timestamp advances.
                key = (raw[7] >> 2, raw[10:12])
                if pad.stop:
                    self.done.set()
                    break
                if stamp < discard_until:
                    continue
                if (prior.held and not pad.held or prior.options and not pad.options
                        or prior.circle and not pad.circle or prior.square and not pad.square):
                    releases += 1
                prior = pad
                if key == last_key:
                    if self.sample and releases != self.sample[2]:
                        self.sample = number, last, releases, raw.hex()
                    continue
                if last_key is not None and stamp - last >= .080:
                    # Preserve a timing fault even if a new sample arrives
                    # between two polls from the Ubuntu worker.
                    releases += 1
                last, last_key = stamp, key
                number += 1
                self.sample = number, stamp, releases, raw.hex()
        except Exception as exc:
            self.error = f"Controller disconnected. {exc}"
        finally:
            if device is not None:
                device.close()


class Bridge:
    def __init__(self, kind):
        self.kind = kind
        self.done = threading.Event()
        self.reader = None if kind in ("monitor", "inspect") else Reader(self.done)
        self.view = {}
        self.last_ui = None
        self.error = ""
        self.cycles = 0
        self.max_age = 0
        self.first_view = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def latest(self):
        self.last_ui = time.monotonic()
        return self.view

    def _run(self):
        try:
            if self.reader:
                self.reader.start()
            args = worker("engine.py", self.kind)
            with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  creationflags=subprocess.CREATE_NO_WINDOW) as proc:
                try:
                    if self.kind == "live":
                        proc.stdin.write(b"CONFIRMED-PIPER-X\n")
                        proc.stdin.flush()
                    for line in proc.stdout:
                        packet = json.loads(line)
                        if "error" in packet:
                            raise RuntimeError(packet["error"])
                        if packet.get("view"):
                            self.view = packet["view"]
                            if self.first_view is None:
                                self.first_view = time.monotonic()
                            self.max_age = max(self.max_age, self.view["age"] or 0)
                        if self.reader and self.reader.error:
                            raise RuntimeError(self.reader.error)
                        if self.kind == "live" and (self.last_ui is None or time.monotonic() - self.last_ui > .4):
                            raise RuntimeError("Dashboard heartbeat lost. Session closed.")
                        if self.done.is_set():
                            proc.stdin.write(b'"exit"\n')
                            proc.stdin.flush()
                            for final in proc.stdout:
                                result = json.loads(final)
                                if "error" in result:
                                    raise RuntimeError(result["error"])
                            break
                        if "request" in packet:
                            self.cycles += 1
                            num, stamp, releases, raw = self.reader.sample
                            reply = [packet["request"], num, time.monotonic()-stamp, releases, raw]
                            proc.stdin.write(json.dumps(reply).encode() + b"\n")
                            proc.stdin.flush()
                finally:
                    proc.stdin.close()
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        proc.terminate()
                if proc.returncode:
                    raise RuntimeError("Ubuntu worker stopped. Check Python, NumPy and the CAN connection.")
        except Exception as exc:
            self.error = str(exc)
            if self.kind == "live":
                self.error += " Check the arm. Motors may still be powered."
            self.view = {"state": "FAULT", "note": self.error}
        finally:
            self.done.set()
            if not self.error:
                self.view = {"state": "ENDED", "note": "Session closed. Escape to exit. Check motor state before approaching."}

    def run(self, seconds=None):
        try:
            if seconds is None:
                import dashboard
                def paint():
                    # Create Tk and load its libraries before starting the HID
                    # reader. Cold startup can otherwise interrupt USB polling.
                    if self.thread.ident is None:
                        self.thread.start()
                    return self.latest()
                dashboard.run(self.kind, paint, self.done.set)
            else:
                self.thread.start()
                start = time.monotonic()
                while not self.done.wait(.05):
                    if self.first_view and time.monotonic()-self.first_view >= seconds:
                        break
                    if time.monotonic()-start > seconds + 12:
                        raise RuntimeError("No telemetry from WSL.")
                if self.first_view and not self.error:
                    print(f"{self.kind}: {self.view['state']}, {self.view['note']}")
                    print("J1..6 (deg):", self.view["q"], "  Gripper mm:", self.view["grip"])
                    if self.reader:
                        print("Bridge cycles:", self.cycles, "  Max displayed HID age + round trip (ms):", self.max_age)
        finally:
            self.done.set()
            if self.thread.ident is not None:
                self.thread.join(3)
        if self.error:
            raise RuntimeError(self.error)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("kind", nargs="?", default="sim", choices=["sim", "monitor", "inspect", "diagnose", "live"])
    parser.add_argument("--seconds", type=float, help="Headless smoke test for sim or monitor")
    args = parser.parse_args()
    if args.seconds is not None and (args.kind not in ("sim", "monitor", "inspect") or not 0 < args.seconds <= 600):
        parser.error("Use --seconds 1..600 only with sim, monitor or inspect.")
    if args.kind == "diagnose":
        return subprocess.call(worker("feedback.py", "--query"))
    if args.kind == "live":
        print("REAL PiPER-X | Motor enable and movement possible. No collision avoidance.")
        print("Only after commissioning. Secure upright mount, clear work area, no load,")
        print("physical stop within reach, correct joint zeros, no other controller.")
        print("If leaving teaching: verify physical zero, recording ended and wrist light OFF.")
        print("Keep clear. Release L1 to request hold. Motors may stay powered after exit.")
        print("At READY, hold L1 + Square for a small J1 test from zero, or L1 + Circle to finish at zero.")
        print("Check the entire motion path first. Keep both buttons held. Either release cancels.")
        if input("Type PIPER-X to confirm these checks, or Enter to cancel > ") != "PIPER-X":
            return 0
    Bridge(args.kind).run(args.seconds)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, OSError) as exc:
        print("Stopped:", exc, file=sys.stderr)
        sys.exit(1)
