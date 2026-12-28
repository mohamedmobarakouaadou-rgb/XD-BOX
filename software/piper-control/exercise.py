"""End-to-end Windows → WSL test. Generates reports only for a simulator child."""
import json
import subprocess
import time
from pilot import worker


def report(held=False, diag=False):
    sticks = [24, 22, 226, 18] if diag else [128]*4
    return bytes([1, *sticks, 3 if diag else 8, int(held)] + [0]*57).hex()


def run():
    args = worker("engine.py", "sim")
    start, deadline = time.monotonic(), 0.
    phase = 0
    tick = 0
    initial = baseline = None
    # Use elapsed time per phase, leaving ample time to display each edge.
    plan = [(0.5, report()), (.35, report(True)), (2., report(True, True)),
            (4., report(True)), (1.2, report(True, True)), (.5, report())]
    with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as child:
        try:
            for line in child.stdout:
                msg = json.loads(line)
                if "error" in msg:
                    raise RuntimeError(msg["error"])
                now = time.monotonic()
                if not deadline:
                    deadline = now + plan[0][0]
                if msg.get("view"):
                    view = msg["view"]
                    if initial is None:
                        initial = view["q"]
                    if phase == 3 and deadline - now < 3.5:
                        if view["state"] != "ARMED":
                            raise RuntimeError(f"Unexpected pause: {view['note']}")
                        if baseline is None:
                            baseline = view["q"]
                        if baseline != view["q"]:
                            raise RuntimeError("Centered sticks drifted.")
                if now >= deadline:
                    phase += 1
                    if phase == len(plan):
                        child.stdin.write(b'"exit"\n')
                        child.stdin.flush()
                        break
                    deadline = now + plan[phase][0]
                tick += 1
                reply = [msg["request"], tick, 0., int(phase == 5), plan[phase][1]]
                child.stdin.write(json.dumps(reply).encode() + b"\n")
                child.stdin.flush()
        finally:
            child.stdin.close()
        if child.wait(timeout=3) or phase != len(plan) or baseline is None:
            raise RuntimeError("Incomplete simulation.")
        for a,b,c,s in zip(initial, baseline, view["q"], (1,1,-1,1,1,1)):
            if (b-a)*s < 2 or (c-b)*s < 1:
                raise RuntimeError("A joint failed to move on both diagonals.")
        if view["state"] != "READY":
            raise RuntimeError("Release failed.")
    print(f"PASS | {tick} simulated cycles in {time.monotonic()-start:.1f} s")
    print("Six axes moved together, held still for 4 s, resumed on the same L1 hold and stopped on release.")


if __name__ == "__main__":
    run()
