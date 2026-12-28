# System architecture

The current implementation has two development tracks, mechanical integration and arm control. Their complete integration remains to be verified.

## Implemented control path

```mermaid
flowchart LR
    Pad[Wired PS4 controller] --> Windows[Windows HID reader and dashboard]
    Windows --> Pipe[Private process pipe]
    Pipe --> Worker[Ubuntu WSL control loop]
    Worker --> Simulation[Kinematic simulator]
    Worker --> Gate[Hardware checks and command limits]
    Gate --> Writer[Single CAN motion writer]
    Writer --> Adapter[SocketCAN and USB CAN adapter]
    Adapter --> Arm[PiPER controller]
    Arm --> Feedback[Joint and status feedback]
    Feedback --> Worker
```

The diagram describes the application paths. Simulation uses the kinematic model. Hardware operation uses the CAN interface after its checks and deliberate operator activation.

## Source map

| File | Responsibility |
| --- | --- |
| `pilot.py` | Windows entry point, controller reports, WSL process management |
| `dashboard.py` | Operator interface and telemetry presentation |
| `controls.py` | Input mapping, enable state, incremental joint targets |
| `engine.py` | Ubuntu worker and control loop |
| `feedback.py` | CAN feedback decoding and diagnostic requests |
| `hardware.py` | Motion writing and hardware checks |
| `kinematics.py` | Arm model and simulation calculations |
| `return_path.py` | Deliberate return and test movement logic |

The existing implementation uses a nominal 20 ms loop and input/feedback freshness checks. These are application settings. Measured stopping performance remains unverified. The software README contains the detailed operating limits and recorded observations.

## Mechanical interfaces

The concept image shows an arm mounted above a quadruped platform. The local CAD workspace includes frame, shell, mounting, and assembly revisions. The included `final10.f3d` is a candidate baseline whose name alone cannot establish release readiness. Confirm arm mount geometry, platform identity, attachment points, cable paths, service access, and clearances against the physical equipment.

## Electronics and embedded boundary

Windows supplies input and visualization. Ubuntu/SocketCAN handles communication through a USB CAN adapter. The arm controller executes commands using vendor firmware. The source package contains computer-side Python code. Board-level power design, custom embedded source, and complete system wiring still need to be recovered or documented.
