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

Setpoint 3200 RPM, from `FlywheelSimHarness`. LEGACY runs against the old 50 A/motor cap; TUNED and
BANG_BANG get the raised 120 A/motor cap.

| strategy | spin-up | 300 RPM drop -> +/-19 | 500 RPM drop -> +/-19 | overshoot | ripple |
|---|---|---|---|---|---|
| LEGACY (kP 0.6, 200 RPM deadband, 50 A) | 3.90 s | 760 ms | 1000 ms | 0 | <4 RPM |
| TUNED (kP 2.0, rate limiter, 120 A) | 2.04 s | 280 ms | 420 ms | **0** | **0** |
| BANG_BANG (MA's 2x feedforward, 120 A) | 2.06 s | 240 ms | 380 ms | 24 RPM | ~20 RPM |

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
