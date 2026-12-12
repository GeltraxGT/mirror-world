# Mirror World

Digital twin protocol: a physical system mirrored in software. The twin syncs
from noisy sensors, predicts ahead, alarms when reality diverges from the
model, and runs what-if simulations on the twin **before anyone touches the
real system**.

**Live demo:** https://geltraxgt.github.io/mirror-world/ — real tank vs twin
tank side by side, fault injection, divergence alarm, what-if gate.
**Spec:** [SPEC.md](SPEC.md) · **Contract:** [CONTRACT.md](CONTRACT.md)

![Twin vs real, in sync](docs/screenshots/demo.png)
![Leak injected, divergence alarm latched](docs/screenshots/alarm-whatif.png)
![Divergence developing after a leak](docs/screenshots/divergence.gif)

## The system

A heated process tank (level / temperature / pressure; pump, heater, outlet
valve controls) is the "physical" plant. The twin runs the nominal model,
fuses each noisy observation with its prediction (complementary filter,
65% predicted + 35% observed), and scores divergence as normalised smoothed
signed-z residual bias per variable — persistence of sign is the fault signal,
because a steady leak settles to a residual too small for an instantaneous
threshold but impossible to mistake for zero-mean noise. Alarm latches after
5 ticks above 3σ, clears after 5 ticks below 1.5σ (hysteresis).

Seeded faults: **leak**, **pump degraded**, **heater stuck**, **sensor drift**.
The twin never sees ground truth — only observations and the controls applied.

```bash
./bin/mirror demo    # leak at t=120s, alarm, what-if gate
./bin/mirror bench   # full benchmark, writes bench/results.json
python3 -m unittest discover -s tests -v
```

Python 3.10+ stdlib only.

## Benchmark (real run, seed 42, 1800 s, fault at t=600 s)

Reproduce: `./bin/mirror bench` → [bench/results.json](bench/results.json).
Same plant seed and noise stream in every scenario; the fault is the only
difference. Controller: proportional on the noisy observation, shared.

| scenario | detection delay | alarm ticks | false alarms pre-fault | twin level drift (mean \|twin−true\|) |
|---|---:|---:|---:|---:|
| nominal | — | 0 | 0 | 0.80 L |
| leak 2.5 L/s | **8 s** | 1193 | 0 | 3.32 L |
| pump degraded 80% | **7 s** | 1194 | 0 | 6.54 L |
| heater stuck on | **8 s** | 1193 | 0 | 0.80 L |
| sensor drift 0.05 L/s | 513 s | 688 | 0 | 20.20 L |

Tick-level alarm **precision 1.000, recall 0.888** across fault scenarios.
Recall is dragged down by detection delay — overwhelmingly the sensor-drift
case: slow drift is absorbed by the complementary filter for ~8.5 minutes
before the bias is undeniable, and by level alone the twin cannot distinguish
a drifting sensor from a real leak (SPEC §7.1). That ambiguity is inherent,
not tuned away.

**Prediction, honestly:** 60 s-ahead twin prediction RMSE for level is
4.39 L nominal vs **2.31 L for persistence** ("future = now") — the twin
*predicts with controls held constant* while the real closed-loop controller
keeps correcting, so persistence wins on a well-regulated tank. Under faults
the twin's open-loop prediction is far worse (leak 125 L vs persistence
13 L): it predicts the nominal plant, and the plant is no longer nominal.
The twin's value here is divergence detection and what-if gating, not
open-loop forecasting — the numbers say so, so we do too.

**What-if gate:** heater full + valve shut + pump full for 300 s, simulated
on the twin from a synced state, predicts `level>950`, `pressure>200`,
`temp>85` violations before anything is applied. Safe sequence: none.
What-if never mutates the twin, and the demo has no apply button at all.

## Honest limits

- The "physical" system is itself a simulation. This proves the protocol
  shape — sync, residual, alarm, what-if — not plant performance.
- The twin's nominal model matches the plant exactly by construction; real
  twins fight model error everywhere, which inflates residuals and forces
  higher thresholds (slower detection).
- Sensor drift vs real leak is indistinguishable from level alone; slow
  faults evade residual alarms for a long time (measured: 513 s).
- Controller masking: the proportional controller compensates faults, hiding
  them from state while residuals still catch them — and also fooling itself
  when the sensor drifts.
- No actuator safety case, no auth on observations (spoofing/poisoning
  discussed in SPEC), single tank, no transport.

## Layout

- `mirrorworld/physical.py` — plant, faults, shared nominal dynamics
- `mirrorworld/twin.py` — sync, divergence, alarm, predict, what-if
- `mirrorworld/sim.py` — benchmark harness
- `bin/mirror` — CLI (`demo|bench`, exit 0/2/1)
- `web/` — self-contained in-browser simulation demo, zero external resources
- `tests/` — 44 unittest cases (2 skip: missing-core paths, now moot)

MIT. Crazy slate 4.
