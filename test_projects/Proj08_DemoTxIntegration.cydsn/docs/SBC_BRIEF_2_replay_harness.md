# SBC Brief 2 — Offline replay harness + delay-budget instrumentation

**Audience:** agent/developer working the Raspberry Pi (SBC) codebase.
**Prerequisite:** SBC Brief 1 (wire protocol v4). Do that first or nothing decodes.
**Deadline context:** hardware test in 4 days. Goals A and B are on the critical
path — the Kalman filter is tuned against recorded data from this harness, not
on the range.

---

## 1. System context

A Raspberry Pi computes beacon centroids from a camera and streams them over
UART to a PSoC 5LP, which closes a pointing loop on a Freefly MoVI gimbal.

**Plant.** The MCU commands a *normalized rate* `u ∈ [−1, 1]`, clamped to
±0.20. Measured gimbal gain **K = 420 mrad/s per unit** (experiment T1). The
error dynamics are a pure integrator with dead time:

```
ė = v − K·u          v = disturbance rate (target + platform motion)
```

**Current tuning** (PID, hardware-tuned, holding ~100 µrad):
`Kp = 0.005` (norm-rate per mrad), `Ki = 0.002`, `Kd = 0.002`.
Loop crossover is `Kp·K = 2.1 rad/s ≈ 0.33 Hz`.

**Rates.** Control tick 50 ms (20 Hz). Centroid stream moving from ~8.6 Hz
to 50–71 Hz. Once the sensor is that fast, **the 50 ms control tick becomes the
dominant remaining lag**, which is one of the things this harness must quantify.

**What is already logged**, at the control rate, in `PKT_TELEM_CTRL`: `seq`,
`cx`, `cy`, `sample_age_ms`, `dt_us`, `u_pan`, `u_tilt`, `i_pan`, `i_tilt`,
`flags`, and now `cxerr`, `cyerr`, `stale_eff_ms` and the filter state. That is
enough to reconstruct the loop offline. See Brief 1 for exact byte layouts.

---

## 2. Goal A — Bit-exact replay harness (highest priority)

A Python package that ingests a recorded session and reproduces the control loop
offline.

### A1. Recorder
Log every frame in both directions with a Pi-side `CLOCK_MONOTONIC` timestamp,
to an append-only file. Store **raw bytes plus decoded fields** — we must be able
to re-parse after a decoder bug without re-flying. Never drop a frame silently:
count and log parse failures, CRC failures, and version rejects. Buffer and write
off the hot path so recording cannot perturb the live loop.

### A2. Parser → time-aligned table
One row per MCU control tick, keyed on `PKT_TELEM_CTRL.seq`. Detect and report
`seq` gaps — they are dropped ticks and **must not be silently interpolated**.
Join the centroid actually used that tick, the resulting command, and the
nearest `PKT_TELEM_HOT` / quaternion and `PKT_TELEM_ATT` sample.

### A3. Clock alignment
The Pi's `t_ms` and the MCU's `g_tick_ms` are independent, free-running, and
drift. Estimate **offset and rate drift** by regressing MCU-rx-tick against Pi
`t_ms` across the session. Report the residual jitter — **that residual is the
transport latency jitter and goes in the paper.** Do not assume a constant
offset; the MCU's 1 ms tick is not disciplined to anything.

### A4. Bit-exact MCU model
Reimplement the MCU's current controller in Python, including int16
quantization, the ±`rate_max` clamp, the integrator gate, derivative-on-sensor-
clock, and the stale/coast zones. Source of truth is
`app_state_auto.c :: track_axis()` and `app_control_tick()` — ask for the file.

Two behaviours that are easy to get wrong and are load-bearing:
- **The tilt sign is asymmetric on purpose.** Image `+cy` is *down*, gimbal
  `+tilt` is *up*, so tilt is negated and pan is not. Matching the sign pair
  "for tidiness" produces positive feedback.
- **`de` is `+de/dt`, not `−dy/dt`.** The error is already defined as `+y`
  ("the centroid *is* the error"), so the usual derivative-on-measurement
  negation is already folded in. Negating again makes D fight P.

> ### ACCEPTANCE TEST — the deliverable that matters
> Feed the harness the recorded centroids and the recorded `dt`/age sequence.
> Its computed `u_pan`/`u_tilt` must reproduce the **recorded** `u_pan`/`u_tilt`
> to within **1 LSB on ≥99.9% of ticks**.
>
> Until that passes, the harness is not trustworthy and no filter tuned on it
> means anything. Report the mismatch histogram. Treat any systematic
> (non-rounding) deviation as a bug in the model **or** as a genuine undocumented
> MCU behaviour — both are findings worth reporting back, and the second kind is
> more valuable than the first.

### A5. Pluggable controller
Only after A4 passes: make the controller swappable so a Kalman filter can be
dropped in and compared against the recorded PID on identical input.

Report, per controller: RMS error, 95th-percentile error, saturation duty,
actuator RMS effort (control cost), coast-interval statistics, and — once the
filter exists — innovation-gate rejection rate.

The filter to implement is specified in `docs/KF_design_and_day23_plan.md`
(2 states per axis, `[e, v]`, per-sample R from `cxerr`). Read that rather than
inventing a structure; the MCU implementation must match the offline one.

---

## 3. Goal B — Delay-budget instrumentation (needed for the paper)

We need latency **attributed to stages**, not just a total. Add timestamps so
this table can be filled with measured mean and variance:

| Stage | How |
|---|---|
| Exposure midpoint → frame in memory | camera driver timestamp; **use exposure midpoint, not readout completion** |
| Centroid computation | wrap the IWCoG step |
| Centroid → packet on the wire | timestamp immediately before `write()` |
| Wire + MCU RX | from `telem_link_t.sensor_latency_ms` |
| MCU RX → tick consumed it | from `telem_ctrl_t.sample_age_ms` |
| Tick → command on the MoVI wire | MCU scope pin `DPIN_CTRL_HIGH/LOW` already brackets this |
| Gimbal response lag | step-response fit, below |

**Extend `PKT_CENTROID_C` with an exposure-midpoint timestamp.** This needs a
coordinated wire bump (v5) — propose the layout, do not ship it unilaterally,
the MCU rejects on the VER byte. Without it, exposure-to-command latency is
unmeasurable and the largest term in the budget is a guess.

**Gimbal step-response test.** `PKT_RATE_BURST = 0x15`
(`{f32 pan; f32 tilt; u16 duration_ms;}`) drives a commanded rate for a fixed
time. Run a series of steps at several amplitudes, record the quaternion
response from `PKT_TELEM_HOT`, and fit:

- gain `K` (cross-check against the T1 value of 420 mrad/s/unit),
- first-order lag `τ`,
- pure dead time `T_d`.

Report **K's amplitude dependence** — if K is not constant, the day-2 control
law needs a gain schedule, and we would rather know now. This fit is a
prerequisite for the filter, so prioritize it alongside Goal A.

---

## 4. Goal C — Hardware-in-the-loop injection

A mode that replays recorded centroid sequences to the MCU at a controlled,
configurable rate, with optional synthetic impairments:

- dropouts of specified duration and duty,
- added noise scaled by `cxerr`,
- injected outliers (to exercise the innovation gate),
- **`cxerr` inflation without a corresponding centroid error**, and vice versa —
  the two failure modes the filter must handle differently.

This is how we test coasting and gating against reproducible fades instead of
waiting for weather.

---

## 5. Goal D — Data quality for the filter

Confirmed: `cxerr`/`cyerr` are the per-frame standard deviation of the IWCoG
centroid. Two things still need doing:

1. **Confirm the wire scaling** is genuinely 0.1 µrad per LSB and that the
   values vary frame to frame under real conditions. Brief 1 §4.1 has the
   round-trip check.
2. **Characterize them.** Plot `cxerr` against actual centroid residual (from a
   period of known-good tracking). If the reported σ is systematically optimistic
   or pessimistic by a constant factor, we want that factor — it becomes a scale
   on R rather than a mystery. A σ that does not correlate with actual error is a
   finding, and an important one.

Also worth checking: whether the **fine stream** (`PKT_CENTROID_F`, 1 µrad LSB)
is worth enabling. *Not for this build* — that decision is deferred until after
the paper. Mentioned only so nobody spends time on it now.

---

## 6. Constraints

- Pure Python, standard scientific stack. No hard real-time requirement on the
  harness itself.
- Every figure must be regenerable from a logged session by one command. These
  go in a paper.
- The recorder must not perturb the live loop.

## 7. Deliverables

1. Recorder + parser, with the A4 acceptance test **passing** and its mismatch
   histogram reported.
2. Pluggable-controller replay with the comparison metrics from A5.
3. Delay-budget table with measured mean/variance per stage.
4. Fitted plant model (`K`, `τ`, `T_d`) with amplitude dependence.
5. HIL injection mode.
6. Short written report: what fraction of total latency is which stage, and
   where the achievable bandwidth ceiling sits.

---

## 8. Context on why the ceiling matters

At `Kp·K = 2.1 rad/s` the loop crosses over at ~0.33 Hz. With an integrator
plant, phase margin is `90° − ω_c·T_d`, so a 200 ms dead time caps a 45°-margin
crossover near 0.6 Hz. That means the current tuning is running at roughly half
the delay-imposed ceiling, and **no controller redesign — Kalman filter, LQR, or
otherwise — moves that ceiling.** Only reducing latency, or predicting through
it, does.

Raising the centroid rate from 8.6 Hz to 71 Hz removes ~100 ms of sampling
contribution outright. Goal B exists to tell us what is left after that, and
whether the next thing to attack is camera exposure, IWCoG compute, the UART
hop (being moved to SPI later), or the MoVI's own inner loop.
