# Recording and replay bug investigation

This record is based on the local source diff, connection helper, trajectory CSV, and replay logs reviewed on December 30 2026. Each change describes the current implementation. Hardware verification remains a separate step.

| Finding | Evidence | Current implementation |
| --- | --- | --- |
| Replay crashes on a negative delay | An earlier log records a negative delay followed by `ValueError: sleep length must be non-negative` | Recording uses monotonic elapsed time. Replay rejects negative or nonfinite delays before connecting. The original cause of the negative timestamp has not been independently established. |
| CAN send failures during initialization and replay | Both reviewed logs include `SEND_MESSAGE_FAILED (100017)` | Connection checks inspect adapter identity, interface state, bitrate, queued traffic, and live feedback. Replay monitors local transmission echoes. The logs alone cannot establish one root cause. |
| Fixed `can0` selection can target an obsolete interface | The original examples hard-code `can0`; the helper documents retained WSL interfaces | The helper matches the configured USB serial and selects the highest matching interface index, then rechecks identity after feedback collection. |
| Seven-column rows lose the sixth joint in the original slice | The upstream example uses `pos[1:-1]` for joint commands | The local player uses `pos[1:7]`, preserving six joint positions with or without a gripper field. |
| Invalid CSV values reach replay parsing without a detailed row diagnosis | The original example converts values after reading the whole file | The local player validates column count, numeric finiteness, and delay sign and reports the failing row. |
| Command progress messages can continue despite transmission failures | The earlier replay log interleaves target messages and CAN send errors | The local monitor aborts on missing transmission echoes, stale status, or exit from CAN mode. |
| Echo checks add waiting time to recorded delays | The local player now waits for CAN echoes | It subtracts echo-wait time from each nonfinal row delay, bounded at zero. Exact trajectory timing still needs measurement. |

## Remaining limitations

The recorder opens `trajectory.csv` for writing and replaces its contents. Its position-change test uses exact comparisons. Its loop does not validate freshness for each joint sample.

The replay startup sequence can enable the arm before the final playback prompt. Some startup waits have no bounded timeout. Replay validation checks CSV shape and finite values, while joint-limit validation and first-pose transition planning remain to be established.

The echo monitor checks command identifiers. It does not correlate every echo with an exact payload or prove that the physical target was reached. The status monitor tracks freshness and CAN mode, while continuous comprehensive fault checking remains to be reviewed.

The recording delay describes elapsed time since the preceding sample. The player sends a row and then waits using that row's delay. Their timing alignment, initial pose, and final dwell semantics need an explicit verification run.

The connection helper contains a bench-specific adapter identity and Windows request-file location. Its attachment recovery depends on a separate service. That configuration must be documented and made portable for a standalone source release.

## Verification scope

The current 610-row CSV passed an offline shape, finiteness, and delay-sign scan. This review did not execute recording, playback, adapter resets, or robot movement. Future verification results should identify the firmware, SDK, hardware, test conditions, and observed outcome.
