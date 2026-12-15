# Intermittent CoreXY homing direction

## Symptom and scope

On a K2 Plus, an occasional `G28` after Klipper restart or disabled motors
has sent the toolhead toward the back or sideways when the requested first
axis was Y. One observed Y home ended with `No trigger on stepper_y after full
movement`. A crash into the rear frame can trigger motor protection; a later
sideways move after that protection event is not evidence that the sideways
motion caused the original failure. The failure is intermittent and has not
been reproduced reliably on demand. K2 Pro has not been qualified for this
fault.

CoreXY motion depends on both XY motors. A wrong physical direction can
result from either motor's effective direction or drive state. Klipper's
requested direction and step counts describe what the host scheduled, not a
measurement of the physical DIR pin or motor rotation. An endstop timeout
confirms that the expected switch was not reached; it does not identify why.

## Approaches tried

| Approach | Result | Keep or revisit |
| --- | --- | --- |
| Startup and homing trace in [#78](https://github.com/carmanspb/k2-unlocked-klipper/pull/78) and [#79](https://github.com/carmanspb/k2-unlocked-klipper/pull/79) | Added discovery, requested direction, step-count, driver-state, and endstop logs. The intermittent wrong movement still occurred. [#80](https://github.com/carmanspb/k2-unlocked-klipper/pull/80) was superseded by #79. | Keep the bounded diagnostics. |
| Enable both XY drivers, settle for 250 ms, and verify controller/driver state before reporting motor startup success (#79) | Startup reported both drivers on, but a later wrong-direction home still occurred. | Useful startup readiness check, not a direction fix. |
| Trial of Jacob-style motor startup and XY pin mapping | Live test did not eliminate the wrong-direction home. | Do not repeat as a standalone fix without new evidence. |
| Restore every STEP/DIR strap to physical zero after motor discovery | Live trial did not eliminate the fault. The uncommitted host, test, and documentation changes were discarded. | Do not carry this trial into a PR. |
| Reassert host DIR state after motor disable by invalidating the step compressor's cached direction | The printer still had a wrong-direction home after the host-only trial. It did not require MCU reflashing. | Do not treat as a proven fix; compare host and MCU direction state if revisited. |
| Manually enable both XY motors, wait 250 ms, query driver states, then `G28 Y` | The tested home moved correctly. One successful run does not isolate startup timing as the cause. | Diagnostic observation only. |

In one failed sequence, the host had queued direction commands for both XY
steppers before the first Y steps. At the end of that move both drivers were
reported on. Subsequent protection and driver-off observations occurred after
contact or stall events, so those later states cannot establish the initial
physical motor state. The available logs do not prove a firmware, pin, motor,
or mechanical root cause.

## Current investigation path

[XY preflight PR #94](https://github.com/carmanspb/k2-unlocked-klipper/pull/94)
adds a check immediately before each XY homing contact. It logs both motor
controller and protection states and aborts before movement when a driver is
off, a fault is active, or a stall is unexpectedly latched. It is a guard and
diagnostic discriminator, not a demonstrated fix for reversed motion. It has
software tests but has not been qualified on either printer model.

For the next occurrence, retain the short log window spanning motor startup,
the first Y contact, its retract, and the first X contact. Correlate the
requested axis and direction, both steppers' scheduled direction and steps,
controller/driver enable state, protection status **before** movement, and
endstop results. Note whether motors were disabled or Klipper restarted just
before the attempt. If available, video of the first movement gives the
physical direction that host logs cannot supply. Stop after a wrong move;
repeated homing against the frame can create a second fault and obscure the
first one.
