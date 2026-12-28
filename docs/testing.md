# Verification record

## Packaging verification

On 2026-12-28, all 59 existing offline tests passed from the copied software folder using Ubuntu-22.04 under WSL, Python 3, and NumPy 2.2.6. The run completed in approximately 0.22 seconds.

The test suite covers controller parsing and mapping, neutral/release requirements, joint limits, stale input and feedback, mock CAN writing, kinematics, and deliberate test/return states. The run used software tests and mocks.

Reproduce it with the command in the root README or the software `Test.cmd` launcher.

## Earlier observations retained from the source

The software README records previous live feedback and diagnostic work, simulator exercises, a disabled collision-protection condition, gripper status restrictions, and an approximately 40.7 mm discrepancy between one reported controller position and the model flange. Those are historical observations requiring rechecking for hardware work.

## Pending verification

- Confirm the CAD baseline and its correspondence to the preview image.
- Review physical mounting, wiring, power protection, and component ratings.
- Record a current interactive simulator demonstration.
- Complete attended hardware commissioning and document measured outcomes.
- Verify actual motion, stopping behavior, gripper actuation, and operating range.
- Demonstrate the integrated XD-BOX assembly.

The current portfolio supports claims about implemented software and passing offline tests. Physical performance claims require recorded hardware evidence.
