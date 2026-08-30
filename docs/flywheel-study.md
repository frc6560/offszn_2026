# Flywheel recovery study

Why the flywheel gains and current limits are what they are. Two independent simulations agree
within ~5%: an offline scalar model, and `FlywheelIOSim` running inside the real robot loop
(`./gradlew jar` then run with `-Dflywheel.autorun=true`, see below).

Plant: 2x Kraken X60, 1.25 mechanism overdrive, wheel MOI **0.015 kg*m^2 (assumed - measure this)**,
battery 12.6 V open-circuit with 20 mOhm internal resistance.

## What was wrong with the old shooter code

**1. The bang-bang branch never fired usefully.** `ShooterIOTalonFX.setVelocityRPS` dropped to full
12 V when more than `BANGBANG_TOLERANCE` (200 RPM) below target. But at a 50 A/motor stator cap, the
Talon's PID *already* saturates that cap at **155 RPM of error**. By the time the 12 V branch
engaged, the controller was already asking for more current than the limit allowed. Removing the
branch entirely produced byte-identical results (604.6 ms vs 604.6 ms, 96.86 J vs 96.86 J).

**2. kP was copied from a plant with half the resistance.** `kP = 0.6` gives a closed-loop time
constant of `R*J/(Kt*kP)` = **208 ms** on our 2-motor plant. The same 0.6 on a 4-motor direct-drive
plant gives 67 ms. That single number was most of the slow recovery.

**3. The stator cap was the binding constraint, not the control law.** At 50 A/motor, every recovery
past 155 RPM of error runs current-limited, so *every* control law degenerates to the same thing.
"Full 12 V" and a 2x-feedforward bang-bang are literally the same controller under saturation.

**4. `FLYWHEEL_RPM_TOLERANCE = 200` hid all of it.** A tuned PID settles under 4 RPM. A 200 RPM
tolerance reports `atTarget()` long before the wheel is actually there.

## Results

`FlywheelSimHarness` sweeps 3 control laws x 4 target speeds x 4 disturbance sizes. LEGACY runs
against the old 50 A/motor cap; TUNED and BANG_BANG get the raised 120 A/motor cap.

### Recovery from a 500 RPM drop, time to +/-19 RPM

| target | LEGACY | TUNED | BANG_BANG |
|---|---|---|---|
| 1600 RPM | 840 ms | 340 ms | 280 ms |
| 2400 RPM | 900 ms | 380 ms | 340 ms |
| 3200 RPM | 1000 ms | 420 ms | 380 ms |
| 4000 RPM | 1140 ms | 500 ms | 440 ms |

### Spin-up from rest

| target | LEGACY | TUNED |
|---|---|---|
| 1600 RPM | 1.98 s | 0.86 s |
| 2400 RPM | 2.88 s | 1.40 s |
| 3200 RPM | 3.86 s | 2.04 s |
| 4000 RPM | 4.86 s | 2.80 s |

### Overshoot and steady-state ripple (all targets, all drops)

| | overshoot | ripple |
|---|---|---|
| LEGACY | 0 | 0.1 - 3.8 RPM |
| TUNED | **0** | **0.0 RPM** |
| BANG_BANG | 21 - 31 RPM | 8 - 29 RPM |

## What target speed changes

Everything slows down as the target rises, because back-EMF grows with speed and eats the voltage
left to recover with. At 4000 RPM the motor generates ~6.4 V against a ~12.4 V bus, leaving half
the headroom available at 1600 RPM.

**LEGACY degrades worst on small drops.** Time to +/-19 after a 50 RPM drop goes 260 -> 320 -> 380
-> 540 ms across the four targets, more than doubling. Small drops stay inside the 200 RPM deadband
so they are pure PID, and the feedforward does not model viscous drag - so kP has to cover a
residual that grows with speed, and the settling floor rises with it.

**Bang-bang's overshoot *falls* with speed** (31 -> 21 RPM), which is counterintuitive until you
check which limit binds. At 1600 RPM the 2x-feedforward request is what constrains current. At
4000 RPM, 2x feedforward is 13 V - more than the bus - so the supply limit binds first and the
effective overdrive shrinks. The chatter never goes away though; ripple stays 8-29 RPM everywhere.

**TUNED and BANG_BANG converge as speed rises.** Bang-bang's edge shrinks from 18% at 1600 RPM to
12% at 4000, while its 20-30 RPM overshoot and permanent ripple stay. That is why we shipped TUNED.

**Bang-bang is marginally faster and materially less consistent.** Its 50 Hz decision rate produces
a permanent limit cycle of roughly 20 RPM - not a settling transient, it never goes away. That is
why Mechanical Advantage's only measured-velocity check is +/-40 rad/s (+/-382 RPM): a tight
tolerance is unreachable for a chattering controller. We picked TUNED.

**Energy is not the constraint.** Across every variant, worst-case recovery spans 288-375 J against
a 2.4x spread in recovery time. Forty shots a match is roughly 1.5% of an 18 Ah battery either way.

## Running it

```bash
./gradlew jar
java -Djava.library.path=build/jni/release -Dflywheel.autorun=true -jar build/libs/offszn_2026.jar
```

Writes a WPILOG to `logs/`. Open it in AdvantageScope and plot `Flywheel/WheelRpm` against
`RealOutputs/Flywheel/SetpointRPM`, with `RealOutputs/Harness/StrategyIndex` to see which law is
running (0 = LEGACY, 1 = TUNED, 2 = BANG_BANG). Add `-Dflywheel.fast=true` to free-run the loop for
quick iteration, at the cost of a compressed time axis in the log.

## Still to verify on the real robot

- **Wheel MOI.** Everything above assumes 0.015 kg*m^2. Recovery times scale roughly linearly with
  it, so the ratios hold but absolute numbers move. Measure it, or back it out of a coast-down test.
- **kS.** Run `flywheel.characterize()`. kV and kA are computed from the motor model and should not
  need touching; kS is the only genuinely empirical constant.
- **120 A stator.** Confirmed safe transiently for a Kraken X60 (stall is 366 A), and the 50 A
  supply limit still bounds sustained draw. Watch motor temps during a full match sim.
