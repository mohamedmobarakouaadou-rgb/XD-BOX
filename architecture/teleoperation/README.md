# PiPER teleoperation

This section documents PiPER SDK integration, trajectory recording and replay, and the communication issues investigated during XD-BOX development. The current milestone covers recording and replay. PS4 controller teleoperation remains under development.

## SDK and development baseline

The inspected environment uses `piper_sdk` version `1.0.0` and the AgileX College trajectory examples at commit `c2688be41e1bc99a9addd555f237a16bc839d936`. The local recording and replay examples have been modified, and a `piper_connection.py` helper has been added.

AgileX supplies the SDK and original examples. The local work covers connection diagnostics, recording timestamps, replay input validation, and transmission monitoring.

## Communication architecture

```mermaid
flowchart LR
    Connection[Adapter selection and feedback check] --> SDK[PiPER SDK]
    Teach[Arm in teach mode] --> Record[Trajectory recorder]
    SDK --> Record
    Record --> CSV[Trajectory CSV]
    CSV --> Validate[CSV validation]
    Validate --> Replay[Trajectory replay]
    Replay --> SDK
    SDK --> CAN[Linux SocketCAN and USB CAN adapter]
    CAN --> Arm[PiPER controller]
    CAN --> Monitor[Local CAN echo monitor]
    Arm --> Feedback[Status and joint feedback]
    Feedback --> Connection
    Feedback --> Replay
```

The Windows attachment service and Linux CAN interface form a host integration boundary. The connection helper can request attachment through a local request file. That external service needs separate documentation before another computer can reproduce the complete setup.

## Trajectory recording

The inspected recorder waits for teach mode and an explicit start input, then samples joint positions and the configured gripper position. It writes a row when the measured position changes. Recording duration and elapsed row delays use `time.monotonic()`.

The current default recording duration is ten seconds. The CSV has no header. Each row stores a delay in seconds, six joint positions in radians, and an optional gripper position in the SDK's native representation. Gripper units need verification against the installed SDK before publishing a portable data contract.

## Trajectory replay

The inspected player validates the CSV before opening the arm connection. It accepts seven or eight columns, requires finite numeric positions, and rejects negative or nonfinite delays. Joint commands use exactly six position fields, with an optional separate gripper command.

The connection helper selects the most recently attached matching adapter, checks a 1 Mbit/s CAN configuration and ERROR-ACTIVE state, checks queued traffic, and requires status and all three joint-feedback frame pairs.

During replay, the monitor checks SDK status freshness and requires CAN control mode. It waits for local SocketCAN echoes for the joint-command group and optional gripper command. Echo waiting time is subtracted from the row's existing delay to reduce added waiting overhead.

Local transmission echoes confirm progress through the host transmission path. Verification of the robot reaching each recorded pose still requires measured joint feedback and a defined tracking tolerance.

## Evidence reviewed on December 30 2026

- The installed SDK reports version `1.0.0` through package metadata.
- The current trajectory contains 610 rows, each with eight columns.
- An offline scan found finite values and nonnegative delays in all 610 rows.
- Earlier replay logs contain repeated `SEND_MESSAGE_FAILED (100017)` errors.
- One earlier replay log ends with `ValueError: sleep length must be non-negative` after a recorded negative delay.
- Source comparison against the upstream example confirms the changes described here.

These checks establish the inspected code and file state. Successful end-to-end replay, exact timing, stopping behavior, and final PS4 teleoperation completion require their own recorded verification.

## Bug investigation

[Bug findings, changes, and remaining limitations](bugs.md)

## Upstream references

- [AgileX College trajectory examples at the inspected revision](https://github.com/agilexrobotics/Agilex-College/tree/c2688be41e1bc99a9addd555f237a16bc839d936/piper/recordAndPlayTraj)
- [AgileX PiPER SDK](https://github.com/agilexrobotics/piper_sdk)

This publication documents the inspected implementation. A portable source release and its dependency instructions can accompany a subsequent milestone.
