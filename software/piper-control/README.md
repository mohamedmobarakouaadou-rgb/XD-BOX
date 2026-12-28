# PiPER-X • PS4 control

Open **[Real-Arm-Checks.cmd](Real-Arm-Checks.cmd)** to see the physical PiPER-X. The six joint readings come from the controller. Keep the PS4 controller connected to Windows over USB. The arm uses Ubuntu-22.04 for CAN.

**Physical motion hasn't been tested. The connected controller reported collision detection off on all six joints. Live control stays locked in that condition.** The gamepad, dashboard and watchdogs are software controls. Use an independent physical stop and a clear, secured work area. The program has no obstacle, table, people, cable or self-collision avoidance.

The latest measured angles were `[0.099, 0.022, -0.057, 0, 0, 0]°`. This passes the ±0.2° zero check. Leave the encoder zero settings alone. **Collision Level** in [ArmRobotUA section 4.14](https://cdn.shopify.com/s/files/1/0551/0630/6141/files/PIPER_X_USER_MANUAL.pdf?v=1791861496#page=38) is the setting to review. See the handoff procedure below before using ArmRobotUA. Close the diagnostic window first.

## Open from Windows

| File | What it does |
|---|---|
| [Real-Arm-Checks.cmd](Real-Arm-Checks.cmd) | Shows actual joint feedback and the startup checks. Queries the controller once at launch, then listens. Reopen after configuration changes. Cannot send motor commands. |
| [1-Simulator.cmd](1-Simulator.cmd) | Runs the USB controller and PiPER-X kinematic model. Opens no CAN socket. Starts from a bent virtual pose. |
| [2-Monitor.cmd](2-Monitor.cmd) | Displays live joint feedback, drive count, mode and gripper reading. Passive listening only. No controller required. |
| [3-Check-Arm.cmd](3-Check-Arm.cmd) | Reads firmware, all six configured ranges, stroke and collision levels. Sends nine diagnostic requests. No configuration or motor commands. |
| [4-Live-Control.cmd](4-Live-Control.cmd) | Real motors. Use only after the checks below. Requires typed confirmation and a separate hold on the controller. |
| [Connect-CAN.cmd](Connect-CAN.cmd) | Optional after a reboot. Attaches this shared candleLight to WSL if necessary and brings up a down interface at 1 Mbit/s. Use only with the arm secured and other controllers closed. |
| [Test.cmd](Test.cmd) | Runs offline tests. No hardware required. |

These launchers are separate from the old projects. Close old control programs before using the gamepad or arm. The old launcher may transfer the PS4 controller into Linux. This project expects Windows to own the gamepad and Ubuntu-22.04 to own only the candleLight adapter. No browser, network control endpoint, ROS or old project files are needed.

## Gamepad

| Input | Joints mode | Tool mode, simulation only |
|---|---|---|
| Left stick left / up | J1 positive / J2 positive | Y positive / X positive |
| Right stick down / right | J3 positive / J6 positive | Z negative / yaw positive |
| D-pad right / down | J4 positive / J5 positive | Roll positive / pitch positive |
| L1 | Hold to run, release to request hold | Same |
| R1 | Hold for 20% precision speed | Same |
| L2 / R2 | Close / open if available | Same |
| Triangle / Cross | Faster / slower, 2, 5 or 10 degrees per second per joint | Same cap |
| Square in simulation | Switch to Tool | Return to Joints |
| Hold L1 + Square in live control | Test J1 from zero and return | Unavailable |
| Hold L1 + Circle in live control | Finish by returning all joints to zero | Unavailable |
| PS / Escape | End session, no automatic homing | Same |

Use the opposite direction for negative motion. Change speed or mode with L1 released and all motion inputs centered. Physical sessions start at 2°/s. Centering a stick stops its axes. Other axes continue and there is no idle timeout. At a limit the affected axis tapers to a stop and can reverse. Multiple inputs can produce higher combined tool speed. Joint diagonals do not guarantee a straight tool path.

The Tool simulation maps base-frame linear and angular velocities to joint speeds at the model flange. It slows near infeasible directions. Switch to Joints to change posture. The drawing is schematic, including the gripper. No physical accuracy or collision clearance follows from it.

## Findings on this laptop

On December 24, 2026 the wired Sony controller reported USB ID `054C:09CC`. Ubuntu saw candleLight `1D50:606F`, serial `002A001B4648570B20303731`, on `can0`. The PiPER reported firmware `S-V1.9-0`, stopped teaching, six enabled drives, joint angles `[0.099, 0.022, -0.127, 0, 0, 0]°` and no arm error. This describes one inspection. Check again before every session.

| Axis | Reported limits | Project limits on this bench |
|---|---:|---:|
| J1 | ±150° | ±150° |
| J2 | 0 to 180° | 0 to 180° |
| J3 | −170 to 0° | −170 to 0° |
| J4 | ±100° | ±89° |
| J5 | ±70° | ±70° |
| J6 | ±170° | ±165° |

Live limits use the intersection of the PiPER-X manual, AgileX software profile and controller feedback. Simulation and monitor use the saved bench limits. The software never widens a firmware limit or corrects a measured joint by clamping it. If the measured pose falls outside a permitted range, resolve the cause with the manufacturer before motion.

- **Collision protection** returned `[0,0,0,0,0,0]`. AgileX defines zero as off. This project's live check requires valid nonzero levels on every joint. This is a project precaution. It cannot establish safe stopping distance.
- **Gripper** reported a configured 100 mm stroke, a signed width of −1.6 mm and flags `0x40`. No valid zero indication was present. The gripper stays locked unless a fresh width is in 0–100 mm, width mode is selected, and status is enabled, zeroed and fault-free. This lock can leave the six joints available after their own checks pass. Neither startup nor exit changes the gripper zero.
- **Arm model** needs verification. The controller's end position was `[56.047, 0.096, 213.997]` mm. The PiPER-X model flange was `[96.551, 0.167, 217.608]` mm. A different reference frame, tool offset or firmware profile could explain the 40.7 mm difference. One sample cannot identify the cause. Confirm the nameplate, wrist type, firmware profile and frame with AgileX. Physical commands use only direct joint positions. Do not use the diagram to judge clearance.

## Before commissioning physical motion

1. Review the [AgileX PiPER-X manual](https://cdn.shopify.com/s/files/1/0551/0630/6141/files/PIPER_X_USER_MANUAL.pdf?v=1791861496). Have a qualified operator verify the exact arm, original gripper, physical zero marks, mounting and wiring. Confirm access to an independent physical stop. Secure the upright base, remove loads and keep people clear of the entire reachable volume and pinch points.
2. **With the arm secured and all control sessions stopped**, use the manufacturer's ArmRobotUA tool to verify the arm configuration. Its Collision Level panel is described in [section 4.14](https://cdn.shopify.com/s/files/1/0551/0630/6141/files/PIPER_X_USER_MANUAL.pdf?v=1791861496#page=38). Have the operator select and validate appropriate levels for all six joints with AgileX guidance. Check the jaw zero, detected stroke and enable status separately. Do not reset joint zeros, clear faults, increase travel or change the firmware just to pass a check.
3. Windows and WSL cannot own the CAN adapter at the same time. If Windows needs the adapter, first close all WSL arm programs and verify its current bus ID with `usbipd list`. Only once safe to hand off, use `usbipd detach --busid <current candleLight bus ID>`. After the manufacturer's checks close ArmRobotUA, run **Connect-CAN**, then **Check-Arm**. Never attach or detach during motion.
4. Confirm the robot is in command-receiving mode with the default CAN identifiers. If leaving teach mode, confirm recording has ended, the wrist indicator is off and the arm is at physical zero. Avoid double-clicking the wrist button, which can start playback. The project additionally requires all measured angles within 0.2° of zero and inside the limits for the transition out of teaching. It won't home automatically.
5. After these checks, an attending operator can open **Live Control**, read the warning and type `PIPER-X`. Start with all controls released. With the arm stationary and the work area clear, hold **Options + L1** centered for 1.5 seconds, keeping both held until prompted to release. This can switch modes and enable the motors. The program checks standby after teaching, requests enable if all drives are off, then selects MOVE J and requests a hold at the measured angles. Verify the arm remains stationary. Release both buttons. A fresh centered L1 press is required to jog.
6. For supervised verification, use R1 and the lowest speed. Verify one small input and direction at a time with space to stop. Check release behavior, actual residual travel, independent stop, loss of input and recovery in controlled conditions before trying two axes or increasing speed. Do not test an unverified range endpoint or carry a load. Stop and investigate unexpected motion. Keep physical stopping provisions independent of this laptop.

## Real joystick test and end-of-session return

Both actions require **READY** after the initial Options + L1 sequence. Stop, release all controls, verify the entire path is clear and keep your physical stop accessible. Hold the indicated buttons through the 1.25-second countdown and the movement. Keep sticks, D-pad and triggers neutral. Releasing either button cancels. Neither action opens the gripper, runs on startup or changes calibration.

- **L1 + Square** tests the base only, starting with all joints within 0.2° of zero. The requested excursion is +0.5° on J1 at up to 0.5°/s. It checks feedback, returns to the starting angles, then displays **TEST OK**. Release both buttons, wait for **READY**, and hold L1 to jog.
- **L1 + Circle** intentionally ends joystick operation. The program computes a coordinated path from the current angles to six existing encoder zeros at up to 2°/s per joint. This path can differ from the outward path. Check for obstacles, the bench, cable snags and self-contact before starting. If all readings are already within ±0.2°, it verifies the stationary pose without sending another movement. It requires repeated fresh readings and target-reached status before **PARKED**. This locks out further jogging until a new live session. Verify actual position and power state separately.

Idle sticks, L1 release, a disconnected controller, closing the app or an arm fault **never start a return**. A control outage gives no assurance the path is still clear. If a return is interrupted, inspect the arm before deliberately starting again.

Releasing L1, centering all controls after jogging, PS and normal exit request one measured-position hold if feedback is valid and this program still owns control. Already accepted motion can finish. A communication failure, a conflicting writer, an arm fault or host failure can prevent a hold. Motors can remain enabled after exit. Removing power can let the arm fall. Follow the manufacturer's shutdown and support procedure.

## Timing and recovery

The nominal control period is 20 ms. Each WSL request receives the newest Windows HID sample over a private process pipe. Duplicate counter/timestamp pairs do not renew input age. Time includes the local HID age and a conservative round-trip estimate. A controller gap of 80 ms requests a hold. The app waits for 250 ms of fresh centered input with L1 released, then requires a new press. If USB disappears, the WSL bridge fails, or a startup or feedback fault occurs, resolve the issue and reopen the session. No automatic re-enable. Persistent gaps merit checking the cable, port, power and controller even if Windows still lists it.

The writer checks kernel arrival times for each joint pair and status (80 ms maximum age, 30 ms maximum skew) and each motor (250 ms). It limits command lead to 0.40° per joint and integrates at most 25 ms per cycle. A slow drive can keep progressing at the lead cap. A stalled drive, unexpected drift, competing commands or lost drive health blocks jogging. These are software bounds. Windows scheduling, WSL and USB forwarding provide no hard real-time guarantees. No software check here measures an actual emergency-stop signal.

## Installation and verification

This laptop already has the dependencies. Windows uses Python 3.14 with Tk and `hidapi==0.16.0` under `%LOCALAPPDATA%\PiperPilotLocal\deps`. Ubuntu-22.04 on WSL uses Python 3.10.12 and NumPy 2.2.6. The CAN path uses Linux SocketCAN, `gs_usb`, iproute2 and usbipd-win. [Install.cmd](Install.cmd) reinstalls the isolated Windows dependency and checks Ubuntu NumPy. If missing, install NumPy in the Ubuntu Python environment with `python3 -m pip install --user numpy==2.2.6`.

From PowerShell in this folder, run any of these checks.

```powershell
.\Test.cmd
py -3.14 -B exercise.py
py -3.14 -B pilot.py sim --seconds 10
py -3.14 -B pilot.py monitor --seconds 5
```

The offline tests include a mock CAN writer, synthetic button reports, both ends of each joint, slow tracking, stalls, lost inputs, setup cancellation, the J1 test and return, end-of-session parking, gripper checks and PiPER-X kinematics. The Windows-to-WSL exercise drives all six simulated axes, idles for four seconds while holding L1, then resumes and releases. Both passed here. A two-minute simulator run with the actual controller at rest completed 5,900 cycles with intermittent input holds. Live CAN feedback and the diagnostic request path were tested. Physical motion, gripper actuation, stopping distance and full-range performance remain unverified.

## Reference implementation details

- [AgileX PiPER-X model](https://github.com/agilexrobotics/agx_arm_urdf/blob/680fa925cd00db7e2628563d2edc5540963045de/piper_x/urdf/piper_x_description.urdf) supplies the nominal simulation geometry. [AgileX joint profiles](https://github.com/agilexrobotics/pyAgxArm/blob/master/pyAgxArm/api/constants.py) inform the travel bounds.
- [AgileX firmware reference](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/piper/firmware_reference.md) and [V3 message definitions](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/assets/V3/CHANGELOG-V3.MD) document position mode. [SDK parameter queries](https://github.com/agilexrobotics/piper_sdk/blob/master/assets/V2/INTERFACE_V2.MD#getcrashprotectionlevelfeedback) document the collision level and gripper settings.
- `pilot.py` reads USB reports on Windows. `engine.py` runs the control loop in WSL. `controls.py` owns input mapping and incremental targets. `feedback.py` decodes CAN and sends only explicit diagnostic queries. `hardware.py` is the sole motion writer. `dashboard.py` renders telemetry and can request shutdown.
