# Kalman filter for the FSO pointing loop — current state, design, and Day 2/3 plan

**Branch:** `dev_kfImplementation`
**Status:** Day-0 firmware landed (commit `d1bf4b2`). Day 2/3 not yet written.
**Purpose of this document:** review. Section 8 lists the specific questions.
**Hardware test:** 4 days out.

---

## 1. The plant, from the code

| Element | Source | Value |
|---|---|---|
| Actuator | `build_auto_tracking` → `HAMFLY_RATE` | normalized rate `u ∈ [−1,1]`, clamped to `track_rate_max = 0.20` |
| Plant gain | `gimbal_k_mrad_s` (T1) | **420 mrad/s per unit** |
| Sensor | `PKT_CENTROID_C` | error directly in mrad, 0.01 mrad LSB, 8.6 Hz → **50–71 Hz** |
| Sensor σ | `cxerr`/`cyerr` | per-frame IWCoG stdev, 0.1 µrad LSB |
| Control rate | `CONTROL_PERIOD_MS` | 50 ms, ZOH |
| Controller | `track_axis()` | PID, `Kp=0.005, Ki=0.002, Kd=0.002` |
| Achieved | measured | ~100 µrad hold |

The physics is one line — **command a rate, and the error is the integral of it**:

$$\dot e = v - K u, \qquad e_{k+1} = e_k + T\,(v_k - K u_k)$$

`v` is disturbance rate: target motion plus platform motion plus atmospheric
wander. Everything below follows from that.

### 1.1 Where the bandwidth ceiling is

Open loop `L(s) = K_p K e^{-sT_d}/s`. Crossover `ω_c = K_p K` (units cancel:
`[unit/mrad]·[mrad/s/unit] = 1/s`), phase margin `90° − ω_c T_d`.

- Now: `ω_c = 0.005 × 420 = 2.1 rad/s ≈ 0.33 Hz`.
- With `T_d ≈ 200 ms`, a 45°-margin crossover caps near **0.6 Hz**.

So the tuned loop sits at roughly **half** the delay-imposed ceiling. This is the
single most important framing fact for the project:

> **No controller redesign moves that ceiling.** Kalman, LQR, H∞ — all of them
> are bounded by the same dead time. Bandwidth is bought by *reducing latency*
> or by *predicting through it*. That is why the filter (which predicts) is the
> right next step and LQR (which does not) is not.

Raising the centroid stream to 71 Hz removes ~100 ms of sampling contribution.
What remains — camera exposure, IWCoG compute, the UART hop, the MoVI inner
loop — is unmeasured, which is why the delay-budget work is on the critical path.

---

## 2. What Day 0 changed (landed)

### 2.1 The bug: a leaked shared request slot

`hamfly_gimbal_t` has **one** outstanding-request slot. When the GCU settings
submodule landed (`9078b0f`), `hamfly_request_busy()` was redefined:

```c
/* Claimed from the moment a request is sent until the consumer releases it.
 * Deliberately NOT `pending_attr && !pending_ready` ... */
return (g != NULL) && (g->pending_attr != 0u);
```

The settings engines honour that contract and release on their terminal states.
`telemetry_pump()` did not: it called `hamfly_request_attr()`, never consumed
`pending_ready`, never released, and left `pending_sent_ms` at 0 — and the
library documents that field as *the caller's* to stamp, so nothing else could
time it out either.

**Consequence:** the first attribute request of the session claimed the slot
permanently; `telemetry_pump()` returned at its busy check for the rest of the
run. Request-only attributes stayed empty forever. SYSSTAT and GPS survived only
because the gimbal *also* pushes them unsolicited and `hamfly_pump()` decodes
whatever arrives. And the `>=` tiebreak in the scheduler meant the single request
that did escape was the *last* table entry (MAG) — so BARO was never requested at
all, which matches the reported symptom exactly.

`gcu_settings.h` documents this precise leak as the hazard to avoid. The GCU path
was defended against it; the telemetry path — written earlier, against the older
semantics — was not. Classic shared-resource contract change where one consumer
was updated and the other was not.

Same root cause would also make every `PKT_GCU_SET`/`GET` return `ACK_BUSY`
after boot, which is a second symptom worth confirming on the bench.

**Fix:** explicit ownership. Stamp `pending_sent_ms`, release on reply or on a
300 ms timeout, never issue while anyone else holds the slot, and stop
discarding the request return value. Reply and timeout counters are published in
`PKT_TELEM_LINK` so a recurrence is visible rather than silent.

### 2.2 Everything else in the commit

- **attr 22 (Euler + body rates) added to the request schedule at 5 Hz.** It was
  decoded by HamFlyAPI but never requested. It is the rate channel a filter would
  propagate on. **Its scaling is unverified upstream** — the decoder carries a
  `TODO: verify against iOS Charts` and an earlier revision used different
  offsets *and* a different divisor.
- **`gimbal_k_mrad_s` is now persisted and range-checked away from zero.** It was
  runtime-only, defaulted to 0, and marked "informational". The day-2 law divides
  by it, so a zero would be a divide-by-zero in the loop rather than a lost note.
- **`nv_params_t` v2.** Compile-time gain defaults updated to the tuned values,
  because the version bump invalidates saved v1 blocks — without that, the bump
  would have quietly un-tuned the loop on the next boot. The v2 block (72 B) also
  overflowed its 3-row EEPROM reservation, which would have surfaced only as
  `PARAM_SAVE` never succeeding; grown to 5 rows with a compile-time assert.
- **Age gate and dropout threshold now derive from the measured stream period**
  (`stale_limit_ms = 0` selects AUTO, 3 × EWMA of inter-arrival, clamped
  30–500 ms). `STALE_LIMIT_MS = 290` was 2.5 frames at 8.6 Hz but is 20 frames at
  71 Hz — one constant cannot serve both.
- **Dropout statistics**, counted in the RX ISR (a control-tick counter would
  miss 2–3 of every 4 arrivals at 71 Hz), episode-scoped, published as
  `PKT_TELEM_DROP`.
- **`PARAM_COAST_ENABLE`**, gating the stale-hold zone on the PID today and the
  filter estimate from day 2 — so the coast study is a controlled A/B.
- **Hot/cold telemetry tiers.** Cold packets roll one per 200 ms slot instead of
  bursting six back-to-back every 5 s.
- **`cxerr`/`cyerr` echoed in `PKT_TELEM_CTRL`.** Received since v1, never read.

Wire protocol 3 → 4 (breaking). Encoder lengths verified against buffers for all
ten packets; all edited files compile clean under `-Wall -Wextra`.

---

## 3. Why a linear KF and not an MEKF

**Recommendation: 2-state-per-axis linear KF. No MEKF.** Not "not yet for
schedule reasons" — the MEKF is the wrong tool for this problem *today*, for
three independent reasons:

1. **No independent gyro.** The rate channel (attr 22) is the MoVI's own
   estimator output, correlated with the quaternion it also publishes. Feeding a
   filtered estimate into a second filter double-counts information and makes the
   covariance optimistic. Covariance is *precisely* what smart coasting keys off,
   so an MEKF built on a dependent gyro is worse than no MEKF.
2. **We live at ±2 mrad.** The multiplicative formulation exists to stop the
   covariance going rank-deficient over large attitude excursions — a quaternion
   has 4 components for 3 DOF, so a naive 4-state EKF has a singular P. At 100
   µrad the error state and a plain Euler error are numerically identical.
3. **The cost is validation, not CPU.** A 6-state MEKF costs ~1.5% duty on this
   part; it fits. What it costs is sign-convention risk on a system that already
   carries two all-caps warnings about sign errors flinging the gimbal, four days
   before a test.

MEKF belongs in the paper as future work **gated on an external IMU**, which is
a clean and defensible gate.

### 3.1 On LQR

Also deferred, and worth stating positively rather than as an omission: write
out the optimal controller for the 2-state model below and you get *proportional
feedback plus disturbance feedforward* — which is exactly §4.3. That **is** the
LQR solution for this plant. Solving a Riccati equation would recover a control
law obtainable by inspection.

LQR earns its keep when the state grows: actuator-lag states (automatic lead
compensation), explicit delay states `u_{k−1}, u_{k−2}` (the only principled
linear answer to dead time), or cross-axis coupling (`cos(tilt)` on pan). None
is worth four days. **We lose almost nothing by skipping it**, and that is a
stronger sentence for the paper than "we ran out of time".

---

## 4. The filter

### 4.1 State and model, per axis

$$x = \begin{bmatrix} e \\ v \end{bmatrix} \quad
e = \text{pointing error (mrad)}, \quad v = \text{disturbance rate (mrad/s)}$$

Pan and tilt run as two independent scalar-measurement filters. At ±2 mrad the
`cos(tilt)` cross-coupling is a sub-0.1% effect and not worth a 4×4.

$$F = \begin{bmatrix} 1 & T \\ 0 & \alpha \end{bmatrix}, \quad
B = \begin{bmatrix} -KT \\ 0 \end{bmatrix}, \quad
H = \begin{bmatrix} 1 & 0 \end{bmatrix}, \quad \alpha = e^{-T/\tau_c}$$

`τ_c = 32 s` to start — the same disturbance correlation time already assumed
informally by the `TRACK_I_KEEP_MS` reasoning in `entry_auto_tracking()`. The
disturbance is modelled as Gauss–Markov, not a random walk, because it is
physically a bounded drift, and `α < 1` keeps `v̂` from running away during a
long coast.

**`u` in the propagation is the clamped, actually-applied command.** Propagating
the *requested* value diverges from reality on every saturated tick. The
saturation is already flagged (`CTRL_FLAG_SAT_PAN/TILT`).

### 4.2 Measurement

$$R = (\texttt{cxerr} \times 10^{-4}\,\text{mrad})^2 + \sigma_q^2, \qquad
\sigma_q = \frac{0.01}{\sqrt{12}} = 0.0029\ \text{mrad}$$

The quantization term matters: at a 100 µrad hold the error is only 10 LSB, so
the floor is ~3% of the budget and should not be omitted from R.

Confirm the `cxerr` wire LSB before trusting the first term — getting that scale
wrong silently detunes the entire filter, and it is the one number in the design
that nobody has yet verified end to end.

### 4.3 Control law

$$u = \frac{\hat v + \omega_c\,\hat e}{K}, \qquad u \leftarrow \text{clamp}(u, \pm r_{max})$$

Read physically: *the filter says the target is drifting at `v̂` mrad/s — command
exactly that to cancel it — plus a proportional term to null the residual.*

Three consequences worth being explicit about:

- **`ω_c` is the closed-loop bandwidth in rad/s**, directly. Not an abstract
  gain. The current tuning corresponds to `ω_c = 2.1`.
- **Dividing by K makes the gain invariant to gimbal gain.** Re-tune once, in
  physical units. This is why `gimbal_k` had to become a real persisted param.
- **The I and D terms disappear.** `v̂` *is* the integrator, with correct
  dynamics and no windup — so `track_i_gate_mrad`, the anti-windup block in
  `track_axis()`, and `TRACK_I_KEEP_MS` all go. `v̂` is also a model-based rate
  estimate, replacing a derivative of a quantized signal (which is why `Kd`
  wanted to be small). **The filter is a net simplification of
  `app_state_auto.c`, not an addition.**

### 4.4 Fading and scintillation — three mechanisms

1. **Graded trust via per-sample R.** Scintillation drops centroid SNR → `cxerr`
   rises → Kalman gain falls → the loop leans on the model instead of chasing
   speckle. A PID has no channel to express "this measurement is worse than the
   last one"; this is the core reason to filter at all.
2. **Innovation gating.** `ν = z − Hx̂`, `S = HPHᵀ + R`; reject when
   `ν² > n²S` (n = `kf_gate_nsig`, default 3) and predict only. This catches what
   R alone cannot: a partially occluded or speckle-split beam reporting a
   *confident* but *wrong* centroid. Rejection rate is itself a scintillation
   metric — logged as `kf_rejects`.
3. **Coasting on covariance, not a stopwatch.** No measurement → propagate; P
   grows on its own; command from `x̂`. Trip `AUTO_LOSS` when `√P₀₀` exceeds
   `kf_sigma_trip_mrad`. A fade entered from a high-SNR lock coasts longer than
   one entered from a marginal lock — **correct behaviour that a fixed
   `TRACKING_LOSS_TIMEOUT_MS = 5000` cannot express.**

Note how much existing special-casing this collapses: the three-zone age gate,
the integrator freeze, `track_d_valid`, and the duplicate-sample hold all become
*"was there a usable measurement this tick? if so update; either way propagate."*

### 4.5 Numerics on a no-FPU Cortex-M3

Run the **full 2×2 covariance**, not a fixed-gain α–β filter: the entire point
is R varying per sample, which a fixed gain cannot use. ~30 soft-float ops per
axis per tick; 3 floats of covariance state (symmetric). Hygiene: force symmetry
after update (`P01 = P10 = ½(P01+P10)`) and floor `P00`, `P11` at a small
positive value. That is the whole numerical story for 2 states.

---

## 5. Day 2 / Day 3 plan

### Day 1 (SBC, in parallel — already briefed)
Replay harness passing its bit-exact acceptance test; plant fit (`K`, `τ`, `T_d`);
delay budget. Filter tuning (`σ_a`, `τ_c`, gate threshold) happens **offline
against recorded data**, not on hardware.

### Day 2 (MCU)
1. `kf.c` / `kf.h`: `kf_axis_t` (e, v, P00, P01, P11), `kf_predict(dt, u)`,
   `kf_update(z, R)` returning accept/reject. Standalone and unit-testable on a
   host — no `app_ctx` dependency.
2. Wire into `app_control_tick()` **behind `PARAM_CTRL_MODE`** (0 = PID,
   1 = KF). Keep the PID intact and switchable — we need the A/B for the paper
   and the fallback at the range.
3. Populate the `kf_*` fields already on the v4 wire.
4. Honour `coast_enable` / `coast_max_ms` in the KF path as the PID path now does.
5. Host-side unit test replaying a recorded centroid sequence through `kf.c`,
   asserting agreement with the Python filter to within float tolerance. **The C
   and Python filters must agree** or the offline tuning does not transfer.

### Day 3
Bench A/B (runs A/B/C from SBC Brief 1 §5), tune `ω_c` upward now that the
sensor is faster, ship whichever wins. Decide the control-period increase
(50 → 20 ms) on the measured bandwidth data, not in advance.

### Explicitly out of scope
Fine centroid stream; MEKF; LQR; SPI transport for the error packets; external
IMU.

---

## 6. Open risks

| Risk | Impact | Mitigation |
|---|---|---|
| `cxerr` is not a trustworthy per-frame σ | Filter is mistuned in a way that looks like it works | SBC Brief 1 §4.1 round-trip check + correlation against actual residual |
| attr-22 rate scaling wrong | Any use of the rate channel is silently wrong | SBC Brief 2 §3 step test; **the day-2 filter does not depend on attr 22** — see §7 |
| `UART_SBC` baud unknown | CTRL packet nearly doubled; a control-rate increase could saturate the link | SBC Brief 1 §4.4 |
| EEPROM v1 → v2 migration | Operator sees "no valid saved params" once | Expected; defaults are the tuned values; re-save once |
| Derived stale gate misbehaves at a rate we have not run | Loop stalls or drives on stale data | `PARAM_STALE_LIMIT` pins it manually; AUTO clamped 30–500 ms |
| 4 days | KF not ready | PID path untouched and selectable; day-0 work stands alone and is already an improvement |

---

## 7. A deliberate design choice worth flagging

**The day-2 filter does not use attr 22.** It propagates on the model
(`ė = v − Ku`) with the *commanded* rate as the input, not on a measured rate.

Rationale: the attr-22 channel is unverified in both offset and scale, arrives at
5 Hz with unknown latency, and comes from the MoVI's own estimator. Making the
filter depend on it would couple a well-understood 2-state design to the least
trustworthy signal in the system, four days before a test.

Attr 22 is therefore being **logged and characterized this cycle, and used the
next one.** If the step test validates its scaling, adding it as a second
measurement is a small change to a filter that already exists — and at that point
it also buys observability separation between "the target moved" and "the
platform moved", which the centroid alone cannot provide.

---

## 8. Review questions

1. **Gauss–Markov vs. random walk for `v`.** `α = e^{−T/τ_c}` with `τ_c = 32 s`
   bounds `v̂` during long coasts, but 32 s came from an existing informal
   assumption about disturbance correlation time, not from data. Is it worth
   fitting `τ_c` from the recorded error autocorrelation before day 2, or is
   "bounded, roughly right" good enough given the coast ceiling is 1 s anyway?
2. **Innovation gate vs. R inflation for scintillation.** The design uses both
   (hard 3σ reject + graded R). Under strong scintillation the centroid
   distribution is heavy-tailed, so a hard gate may reject a large fraction of
   genuinely informative samples. Would a soft weighting (Huber / variational
   outlier model) be materially better, or is that complexity we cannot validate
   in the time available?
3. **Coast ceiling semantics.** `coast_max_ms` is currently a wall-clock cap
   (1 s). Once the filter exists, `√P₀₀ > kf_sigma_trip` is the more principled
   trigger. Should the wall-clock cap remain as a belt-and-braces bound, or does
   keeping both invite confusing interactions?
4. **Control period.** At 71 Hz sensor the 50 ms tick becomes the dominant lag.
   Is there a reason not to move to 20 ms once the bandwidth data is in — beyond
   the UART budget (§6) and the fact that `dt` appears in the integrator?
5. **Is the "no MEKF" argument in §3 sound?** Specifically point 1: is
   double-counting a dependent gyro genuinely worse than not using it, or is
   there a standard way to decorrelate that is being overlooked?
