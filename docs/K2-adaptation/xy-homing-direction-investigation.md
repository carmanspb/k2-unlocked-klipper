# Intermittent CoreXY homing direction

## Symptom and scope

On a K2 Plus, an occasional `G28` after Klipper restart or disabled motors
has sent the toolhead toward the back or sideways when the requested first
axis was Y. One observed Y home ended with `No trigger on stepper_y after full
movement`. A crash into the rear frame can trigger motor protection; a later
sideways move after that protection event is not evidence that the sideways
motion caused the original failure. The failure is intermittent; later
controlled attempts reproduced it once and then passed repeatedly.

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
| Trial of alternate motor startup and XY pin mapping | Live test did not eliminate the wrong-direction home. | Do not repeat as a standalone fix without new evidence. |
| Restore every STEP/DIR strap to physical zero after motor discovery | Live trial did not eliminate the fault. The uncommitted host, test, and documentation changes were discarded. | Do not carry this trial into a PR. |
| Reassert host DIR state after motor disable by invalidating the step compressor's cached direction | The printer still had a wrong-direction home after the host-only trial. It did not require MCU reflashing. | Do not treat as a proven fix; compare host and MCU direction state if revisited. |
| Manually enable both XY motors, wait 250 ms, query driver states, then `G28 Y` | The tested home moved correctly. One successful run does not isolate startup timing as the cause. | Diagnostic observation only. |

## Motor wake pin comparison

The first host trial read physical MCU STEP/DIR levels before motor wake,
held the address straps for 0.7 seconds, waited 2.2 seconds after the wake
broadcast, and restored the measured levels. At startup, physical X DIR was
1 while the host step compressor reported 0. The first requested Y home
then visibly moved right instead of forward and ended with `Endstop
stepper_y still triggered after retract`. The subsequent X tracking fault
followed that wrong movement. This trial did **not** fix the problem.

The mismatch was explained by our pin initialization: the shared outputs
started at their address-strap levels, including X DIR=1. The comparison
implementation initializes those outputs to physical zero, applies the
straps only during wake, then restores the measured pre-wake levels. The
next trial made that same initialization change. After a firmware restart
to clear the prior fault, startup read and restored physical zero on all
shared STEP/DIR pins, and the host XY DIR cache also read zero.

Seven consecutive `G28 X Y` attempts then completed with `xy` homed and
both controllers ready. Both XY motors were disabled before every attempt;
Klipper `RESTART` ran after attempts 2, 4, and 6. Z was not homed, and the
printer operating system was not rebooted. The bounded startup and homing
logs showed no pin-query error or motor fault during these attempts. This
is encouraging K2 Plus evidence, not proof that the intermittent reversal
is eliminated or that K2 Pro behaves identically.

In one failed sequence, the host had queued direction commands for both XY
steppers before the first Y steps. At the end of that move both drivers were
reported on. Subsequent protection and driver-off observations occurred after
contact or stall events, so those later states cannot establish the initial
physical motor state. Those earlier logs did not show the DIR pin levels
during motion.

## Captured direction mismatch

Live GPIO sampling in [#101](https://github.com/carmanspb/k2-unlocked-klipper/pull/101)
captured a wrong-direction first Y home. Klipper queued DIR level 1 for both
CoreXY motors, and its direction cache reported 1/1. The MCU GPIO readback
was 0/0 at 0.35 and 0.75 seconds into that stroke. A later Y stroke read
1/1 and homed normally. The first sample at 0.12 seconds can precede motion
and should not be used to classify a mismatch.

The MCU stepper keeps its last-direction state across a config-only Klipper
restart. The MCU's stepper implementation changes direction by toggling the
physical pin relative to that state. The motor-wake helper also writes the
shared DIR pins while applying and restoring address straps. A mismatch
between the physical level and the retained stepper state can therefore
reverse a move even when Klipper sends the requested DIR command.

An initial host trial skipped the digital-output restart write for shared
DIR pins. The first Y home still showed X DIR=0 while Klipper requested
X DIR=1; X protection then disabled that motor. Preserving the physical pin
alone was insufficient, so that change was reverted.

The revised host fix invokes the existing homing stop path for both CoreXY
steppers after motor wake and before startup success. That path resets the
MCU stepper state and physical DIR pins together, then resets Klipper's step
compression state and synchronizes position. It checks that the Y endstop
owns both CoreXY steppers and fails startup if the reset fails. No MCU
firmware change is required.

## Qualification

[XY preflight PR #94](https://github.com/carmanspb/k2-unlocked-klipper/pull/94)
adds a check immediately before each XY homing contact. It logs both motor
controller and protection states and aborts before movement when a driver is
off, a fault is active, or a stall is unexpectedly latched. It is a guard and
diagnostic discriminator, not a demonstrated fix for reversed motion. It ran
through the K2 Plus XY trials above; K2 Pro remains unqualified.

On K2 Plus, the revised fix passed one motor-disable/XY-home cycle after a
Klipper service restart, one after G-code `RESTART`, and four further cycles
with motor disable before each home and two more G-code restarts. The later
Y DIR samples matched the requested 1/1 in every cycle, and no XY homing
fault occurred. The original failure was intermittent, so these cycles do
not prove its elimination. K2 Pro remains to be qualified on hardware.

For any later wrong move, retain the log window spanning startup and the
first Y stroke. Compare both live GPIO samples after motion starts with the
requested DIR levels, and stop after the first fault. Repeated homing against
the frame can create a second fault and obscure the first one.
