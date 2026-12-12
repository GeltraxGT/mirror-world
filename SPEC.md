# Mirror World Twin Sync Protocol

```
Mirror World Project                                          December 2026
Category: Informational (project-internal)

        Mirror World Twin Sync Protocol -- Specification
```

## Status of This Memo

This document is an RFC-style specification written for the Mirror World
project. **It is not an IETF document**, has not been reviewed by the IETF,
and must not be cited as an RFC. It borrows the RFC format because the
format is good at forcing a protocol description to state its messages,
its state machine, and its failure modes plainly. Distribution is
unlimited (MIT, see LICENSE).

## Abstract

A physical system -- here, a simulated heated process tank with a pump, a
heater, and an outlet valve -- is mirrored by a software *digital twin*.
The twin synchronises from noisy sensor observations, predicts the plant's
future, raises a divergence alarm when reality departs from the model
(leak, pump degradation, heater stuck, sensor drift), and answers
*what-if* questions on the mirror before anyone touches the real system.
This specification defines the sync protocol messages, the divergence
semantics, the what-if gate, the fault taxonomy, and -- at equal length,
deliberately -- what the protocol cannot do.

## 1. Introduction

### 1.1. Requirements language

The key words "MUST", "MUST NOT", "REQUIRED", "SHALL", "SHOULD", "SHOULD
NOT", "RECOMMENDED", "MAY", and "OPTIONAL" in this document are to be
interpreted as described in RFC 2119. (That reference is the one genuine
RFC citation in this document.)

### 1.2. System model

Two parties:

* **Plant** -- the physical system. In this project it is itself a
  simulation (`mirrorworld/physical.py`); see Section 9.1 for what that
  does and does not prove.
* **Twin** -- the software mirror (`mirrorworld/twin.py`). It holds a
  nominal model of the plant: the same dynamics, the same constants, and
  *no faults*. Faults are the only intended mismatch between plant and
  model.

State variables (all floats):

| Variable   | Unit | Nominal range | Meaning                          |
|------------|------|---------------|----------------------------------|
| `level`    | L    | 0..1000       | tank level                       |
| `temp`     | degC | 5..95         | liquid temperature               |
| `pressure` | kPa  | 80..220       | derived-ish headspace pressure   |

Controls (dict of floats, each 0..1): `pump`, `heater`, `valve`.

Time is simulated seconds. The protocol tick is `dt` seconds (1 s in the
benchmark). There is no wall-clock, network, or serialisation layer in
this implementation: messages below are Python dicts passed in-process.
The field tables define the protocol shape a wire encoding would carry.

### 1.3. Protocol overview

Each tick:

1. The plant advances under the applied controls.
2. Sensors emit an **Observation** (Section 3.1).
3. The twin **predicts** its state forward under the same controls,
   compares prediction against observation, and emits **Residuals**
   (Section 3.3) and a divergence **score**.
4. The twin corrects its state toward the observation (complementary
   filter, Section 4.2) and updates the **Alarm** state machine
   (Sections 3.4, 4.3).
5. At any time, an operator MAY ask the twin for a **Prediction**
   (Section 3.2) or run a **What-If** (Section 5) -- neither mutates the
   twin, and neither touches the plant.

## 2. Terminology

* **Sync tick**: one observation/predict/correct cycle.
* **Residual**: observed minus predicted, per variable, normalised to a
  z-score (Section 4.1).
* **Divergence score**: smoothed maximum |z| across variables.
* **Detection delay**: time from fault start to first alarm tick.
* **False alarm tick**: an alarm tick while no fault is active.

## 3. Protocol messages

### 3.1. Observation (plant -> twin)

Emitted once per tick by the sensor layer. Values are noisy: multiplicative
Gaussian noise, relative sigma `noise` (default 0.004, i.e. 0.4%).

| Field      | Type  | Unit | Notes                                            |
|------------|-------|------|--------------------------------------------------|
| `t`        | float | s    | plant simulation time at sampling                |
| `level`    | float | L    | noisy; sensor-drift fault offsets this field     |
| `temp`     | float | degC | noisy                                            |
| `pressure` | float | kPa  | noisy                                            |

An observation is a *claim* about the plant, not the truth. The twin MUST
NOT treat any single observation as ground truth (Section 8.2), and the
benchmark scorer -- which does know ground truth -- is the only component
permitted to read the plant's true state or active-fault list. The twin
MUST NOT read either.

### 3.2. Prediction (twin -> operator)

`predict(horizon_s, controls, dt)` rolls the nominal model forward from
the current twin state, holding `controls` constant. It MUST NOT mutate
twin state.

| Field      | Type  | Unit | Notes                              |
|------------|-------|------|------------------------------------|
| `t_offset` | float | s    | seconds ahead of current twin time |
| `level`    | float | L    | predicted                          |
| `temp`     | float | degC | predicted                          |
| `pressure` | float | kPa  | predicted                          |

Returns a list of such records, one per `dt` step. A prediction assumes
the controls are held and no fault begins; both assumptions are false in
general, and the benchmark's prediction RMSE (60 s horizon, sampled every
60 s, against a persistence baseline of "future = current observation")
exists to keep that error visible rather than assumed away.

### 3.3. Residual report (twin -> operator, per sync tick)

`sync(observation, controls, dt)` returns:

| Field           | Type            | Notes                                             |
|-----------------|-----------------|---------------------------------------------------|
| `t`             | float           | observation time                                  |
| `state`         | dict            | twin state after correction (level/temp/pressure) |
| `residuals`     | dict of float   | per-variable z-scores (Section 4.1)               |
| `score`         | float           | smoothed divergence score (Section 4.3)           |
| `alarm`         | bool            | alarm state after this tick                       |
| `alarm_changed` | bool            | true iff the alarm toggled this tick              |

The first sync initialises the twin state from the observation, reports
score 0, and MUST NOT alarm: there is no prediction to diverge from yet.

### 3.4. Alarm (twin -> operator)

The alarm is a boolean state, not an event stream. Consumers that need
events watch `alarm_changed`. Alarm semantics -- what an alarm *means* --
are defined in Section 4.4, and they are weaker than operators usually
assume: an alarm means "reality no longer matches the nominal model",
never "the leak is in the tank wall" (Section 7).

## 4. Divergence semantics

### 4.1. Residual z-scores

For each variable, the twin predicts the current state from its previous
state under the applied controls, then:

```
z = (observed - predicted) / sigma,   sigma = noise * |predicted|
```

Normalising by the expected sensor noise makes variables commensurable:
a 2 L level error at 500 L and a 0.2 degC temperature error at 50 degC
are both z = 1 at the default noise, i.e. both are exactly as surprising
as ordinary sensor noise. |z| near 1 is weather; sustained |z| well above
the alarm threshold (default 3.0) is climate.

### 4.2. Complementary filter correction

After scoring, the twin corrects toward the observation:

```
state = clamp(0.65 * predicted + 0.35 * observed)
```

The 0.65/0.35 split is the protocol's central trade-off. Trusting the
observation more (higher observed weight) tracks the plant closely but
absorbs faults into the twin state, shrinking future residuals and
blinding the alarm -- a slow fault can be *followed* instead of detected
(Section 7.4). Trusting the model more keeps residuals honest but lets
the twin drift from a healthy plant under noise and unmodelled dynamics.
0.35 is a chosen compromise, not a derived optimum; implementations
SHOULD expose it and benchmarks SHOULD report twin drift (mean
|twin - true| per variable) so the cost is measurable.

### 4.3. Score smoothing and alarm hysteresis

The divergence score is the maximum |z| across variables, smoothed over
ticks, so one noisy sample cannot alarm the plant. The alarm state
machine has hysteresis:

* **OFF -> ON**: score > `alarm_threshold` (default 3.0) for
  `alarm_window` (default 5) consecutive ticks.
* **ON -> OFF**: score < `alarm_threshold / 2` for `alarm_window`
  consecutive ticks.

The asymmetric thresholds prevent flapping: a score hovering at the
threshold produces one alarm, not fifty. The cost is detection delay --
at minimum `alarm_window` ticks, plus however long the fault takes to
push the smoothed score over the threshold. Both costs are reported by
the benchmark (detection delay, alarm ticks, false-alarm ticks before the
fault, and tick-level precision/recall across fault scenarios).

### 4.4. What an alarm means

An alarm asserts exactly one thing: *sustained, statistically surprising
disagreement between plant and nominal model*. It does not identify the
fault, locate it, or even establish that the plant (rather than a sensor)
is at fault. Section 7 is normative on this point. Operator runbooks
MUST treat an alarm as "go and look", never as a diagnosis.

## 5. The what-if gate

`what_if(controls_seq, dt)` simulates a sequence of control dicts (each
held `dt`) on a **copy** of the twin and returns:

| Field          | Type       | Notes                                        |
|----------------|------------|----------------------------------------------|
| `trajectory`   | list       | per-step predicted states                    |
| `min_level`    | float (L)  | lowest predicted level                       |
| `max_level`    | float (L)  | highest predicted level                      |
| `max_temp`     | float degC | highest predicted temperature                |
| `max_pressure` | float kPa  | highest predicted pressure                   |
| `violations`   | list[str]  | named breached safe bounds (below)           |

Safe bounds: `level` < 100 L or > 950 L, `temp` > 85 degC, `pressure` >
200 kPa. Each breached bound MUST be named in `violations`.

Rules of the gate:

* A what-if MUST NOT mutate twin state, and MUST NOT actuate the plant.
  It is a question, not a command.
* A control sequence with non-empty `violations` SHOULD NOT be applied to
  the plant without human review. This specification defines no
  mechanism that *prevents* application (Section 9.4).
* A what-if is only as good as the twin state it starts from and the
  nominal model it rolls forward. If the plant is already faulted, the
  what-if answers a question about a healthy plant that no longer exists.
  Operators SHOULD treat a what-if run during an active alarm as
  advisory at best.

The benchmark exercises the gate from a synced pre-fault twin with a
dangerous sequence (heater full, valve shut, pump full, 300 s) and a safe
one (hold current controls, 300 s), and reports the violations found for
each.

## 6. Fault taxonomy

Faults are plant-side (or sensor-side) deviations from nominal, active
from a start time. The benchmark injects each at t=600 s.

| Kind            | Effect                                                        | Primary residual signature        |
|-----------------|---------------------------------------------------------------|-----------------------------------|
| `leak`          | extra outflow, `magnitude` L/s                                | level falls faster than predicted |
| `pump_degraded` | effective pump flow x (1 - `magnitude`), magnitude 0..0.9     | level rises slower than predicted when pumping |
| `heater_stuck`  | heater forced to `magnitude` (0..1) regardless of control     | temp tracks the stuck value, not the commanded one |
| `sensor_drift`  | observed level offset grows `magnitude` L/s; true state unaffected | level residual grows; temp/pressure do not corroborate |

Notes:

* `pump_degraded` is only visible while the pump is commanded on, and a
  feedback controller masks it by commanding more pump -- detection then
  relies on the residual growing as the controller saturates.
* `heater_stuck` at a value near the controller's current command is
  nearly invisible until the command moves away from the stuck value.
* `sensor_drift` is a fault of the *observation channel*, not the plant.
  It is included because a twin that cannot be fooled by its own sensors
  has not been tested.

## 7. Ambiguity: what divergence cannot tell you

### 7.1. Sensor drift vs leak

By level alone, a level sensor drifting down and a real leak are the same
signal: observed level below prediction, growing. The twin MUST alarm on
the divergence and MUST NOT claim to distinguish the two. Partial
corroboration exists -- a real leak also moves pressure (less head) and
eventually temperature (less thermal mass, more cold inflow), while pure
sensor drift moves neither -- but at the noise levels here that
corroboration is weak and slow, and this implementation does not attempt
classification. The benchmark therefore scores `sensor_drift` as a fault
for precision/recall while this section records that a real operator
receiving that alarm cannot know whether to send a plumber or an
instrument technician. That ambiguity is a property of the sensing, not
a bug in the twin.

### 7.2. Controller masking

A feedback controller fights faults: it pumps harder against a leak,
heats less against a stuck heater. This is good for the plant and bad for
detection -- the controlled variable stays near target while the
*control effort* carries the fault signature. Residuals computed from
state alone therefore understate fault severity under closed-loop
control. (The benchmark controller is proportional on the noisy
observation; see `mirrorworld/sim.py`.)

### 7.3. Matched-model generosity

The twin's nominal model uses the plant's exact dynamics and constants.
Real plants are never known this well: unmodelled dynamics, parameter
drift, and fouling all produce residuals in a healthy plant, forcing
higher thresholds and slower detection. Every detection number in this
project is therefore an optimistic bound (Section 9.2).

### 7.4. Slow-fault evasion

The complementary filter (Section 4.2) absorbs a constant-rate fault into
the twin state, leaving a steady-state residual of roughly
`fault_rate * dt / 0.35` per tick. A fault whose per-tick effect is small
against sensor sigma -- a very slow leak, a slowly drifting sensor --
can grow arbitrarily large in total while never pushing the z-score over
threshold. Residual alarms detect *rate* of departure, not accumulated
departure. Mitigations (cumulative-sum detectors, periodic absolute
recalibration against a trusted reference) are out of scope here and are
the first thing a production version would need.

## 8. Security and robustness considerations

### 8.1. Sensor spoofing

Whoever controls the observation channel controls the twin's picture of
the plant. Spoofed observations that track the nominal model will keep
the score at zero while the plant does anything at all: the alarm detects
disagreement with the model, and a competent spoofer simply agrees with
the model. This protocol provides no authentication, freshness, or
plausibility checking of observations. A deployment MUST authenticate
sensor sources and SHOULD cross-check physically coupled variables
(level vs pressure vs temperature) that a spoofer must keep mutually
consistent.

### 8.2. Twin poisoning

Crafted observations can drag the twin state itself: because correction
moves the state 35% toward each observation, a patient attacker (or a
failing sensor) can walk the twin to an arbitrary state in small,
sub-threshold steps, after which predictions and what-ifs are computed
from a fiction -- the what-if gate then certifies dangerous sequences as
safe. Defences not implemented here: bounding per-tick correction,
rejecting observations inconsistent with physics (e.g. level changes
faster than pump+valve capacity allows), and alarming on cumulative
correction, not just per-tick residual.

### 8.3. Alarm fatigue

An alarm that fires often and means little will be ignored, which is
worse than no alarm. The hysteresis and smoothing of Section 4.3, and the
benchmark's false-alarm reporting, exist for this reason. Thresholds
MUST be set from measured false-alarm rates on the nominal scenario, not
from intuition, and any threshold change SHOULD be accompanied by the
nominal-scenario numbers that justify it. Conversely, raising thresholds
to silence alarms trades directly against detection delay and slow-fault
evasion (Section 7.4); that trade must be made explicitly.

### 8.4. What-if misuse

The what-if gate answers questions about the model. Treating "no
violations" as "safe to apply" conflates model with plant, especially
during an active fault or after twin poisoning. The gate is a sanity
check that catches gross errors (heater full, valve shut); it is not a
safety interlock.

### 8.5. Denial of sync

If observations stop, the twin predicts open-loop and its state decays
into fiction while reporting no alarm -- silence is not health. This
implementation has no staleness detection; a deployment MUST alarm on
missing observations separately from divergence.

## 9. Honest limits

### 9.1. The plant is simulated

The "physical system" is a simulation with the same author as the twin.
This project proves the protocol shape -- messages, residuals, hysteresis,
what-if gating, benchmark methodology -- and nothing about performance on
a real tank, real sensors, or real faults.

### 9.2. Matched nominal model is generous

See Section 7.3. Detection delays and false-alarm rates measured here are
best-case. A real twin earns its thresholds against model error this
project does not have.

### 9.3. Sensor drift vs leak ambiguity

See Section 7.1. The twin alarms; it does not diagnose. Any presentation
of benchmark results MUST keep this caveat attached to the sensor-drift
numbers.

### 9.4. No actuator safety case

Nothing here drives a real actuator, and nothing here is a safety case:
no interlocks, no fail-safe states, no redundancy, no certification
argument. The what-if gate advises; it does not protect. Do not connect
this code to equipment that can hurt anyone.

### 9.5. Scope limits

Single tank, three variables, 1 s ticks, in-process dicts, no wire
encoding, no persistence, no multi-plant federation, no fault
classification, no parameter estimation. Each is a deliberate omission,
listed so it is not mistaken for an oversight.

## 10. Benchmark summary (normative reporting)

`run_benchmark(seed=42, duration=1800, dt=1.0)` (`mirrorworld/sim.py`)
runs the five scenarios of Section 6 under one shared deterministic
proportional controller, faults starting at t=600 s, and reports per
scenario: 60 s-ahead prediction RMSE per variable against a persistence
baseline, alarm first-tick/detection-delay/alarm-ticks/false-alarm-ticks,
mean twin drift per variable, and what-if gate results; plus tick-level
alarm precision/recall aggregated across fault scenarios. Results are
written to `bench/results.json` only from a real run against the real
core; if the core is absent, `bin/mirror bench` exits 2 and writes
nothing. Fabricated benchmark numbers are a protocol violation.

## 11. References

* RFC 2119 -- Key words for use in RFCs to Indicate Requirement Levels.
  (Cited for the requirements language only.)
* `CONTRACT.md` -- binding interface between implementation slices.
* `mirrorworld/sim.py` -- benchmark harness and controller definition.
