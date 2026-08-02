# SBC Brief 1 — Wire protocol v4 (BREAKING) and new telemetry

**Audience:** agent/developer working the Raspberry Pi (SBC) codebase.
**Status:** MCU side is implemented and pushed on `dev_kfImplementation`.
**Priority:** do this first. Until the SBC moves to v4, **every packet in both
directions is rejected** and the system is dead on the bench.

---

## 0. Why this is breaking

The frame is unchanged:

```
[MAGIC=0xAB][VER][TYPE][LEN][PAYLOAD...][CRC8]      CRC8 over VER+TYPE+LEN+PAYLOAD
```

`SBC_PROTO_VERSION` moved **3 → 4**. Both peers reject on the VER byte before
any decode, so there is no partial-compatibility mode and no soft migration.
The MCU counts rejections in `telem_link_t.ver_err` — if that field is climbing,
the two sides disagree about the version.

All multi-byte fields are **little-endian**, packed with no padding. The MCU
serializes field-by-field (not a struct memcpy), so C struct padding is not on
the wire. Use `struct.unpack('<...')` with explicit formats, not `ctypes`.

Encoder lengths on the MCU are verified against their buffers for all ten
packets; the lengths below are exact.

---

## 1. Changed packets

### `PKT_TELEM_CTRL = 0x27` — 23 B → **45 B**

Emitted once per control tick while in `AUTO_TRACKING`.

| Off | Type | Field | Notes |
|----:|------|-------|-------|
| 0  | u32 | `t_ms` | MCU tick when the command was built |
| 4  | u16 | `seq` | control-tick counter; **gaps == dropped ticks** |
| 6  | i16 | `cx` | error used this tick, 0.01 mrad |
| 8  | i16 | `cy` | " |
| 10 | u16 | `sample_age_ms` | now − centroid arrival |
| 12 | u16 | `dt_us` | control period, µs |
| 14 | i16 | `u_pan` | command as sent, ×32767 |
| 16 | i16 | `u_tilt` | " |
| 18 | i16 | `i_pan` | integrator contribution Ki·I, ×32767 |
| 20 | i16 | `i_tilt` | " |
| 22 | u8  | `flags` | see below |
| **23** | u16 | `cxerr` | **NEW** — measurement 1σ as received, 0.1 µrad LSB |
| **25** | u16 | `cyerr` | **NEW** |
| **27** | u16 | `stale_eff_ms` | **NEW** — age gate in force this tick |
| **29** | i16 | `kf_e_pan` | **NEW** — filter error estimate, 0.01 mrad |
| **31** | i16 | `kf_e_tilt` | **NEW** |
| **33** | i16 | `kf_v_pan` | **NEW** — filter rate estimate, 0.01 mrad/s |
| **35** | i16 | `kf_v_tilt` | **NEW** |
| **37** | u16 | `kf_sig_pan` | **NEW** — √P₀₀, 0.01 mrad |
| **39** | u16 | `kf_sig_tilt` | **NEW** |
| **41** | i16 | `kf_nu_pan` | **NEW** — innovation, 0.01 mrad |
| **43** | i16 | `kf_nu_tilt` | **NEW** |

`flags` bits: `0x01` SAT_PAN, `0x02` SAT_TILT, `0x04` I_GATED, `0x08` STALE_HOLD,
`0x10` FINE_USED, **`0x20` COASTING**, **`0x40` COAST_CAP** (coast ended on the
`coast_max_ms` ceiling), **`0x80` KF_REJECT** (innovation gate rejected the
sample).

> **The `kf_*` fields read zero until the day-2 firmware lands.** They are on the
> wire now specifically so you write the decoder and the replay parser once.
> Do not treat zeros as a bug before then.

> **`cxerr`/`cyerr` are the important addition.** They have been arriving on
> every centroid since v1 and the MCU has never read them. Echoing them back
> means a log finally shows what the SBC claimed about its own centroid quality,
> which is the precondition for using them as a Kalman measurement covariance.
> See §4 — there is a verification job for you here.

### `PKT_TELEM_LINK = 0x23` — 39 B → **43 B**

Two `u16` appended at offset 39; everything before is unchanged.

| Off | Type | Field |
|----:|------|-------|
| 39 | u16 | `movi_attr_replies` |
| 41 | u16 | `movi_attr_timeouts` |

These are the health of the MoVI shared-request slot. Expect `attr_replies` to
climb ~5/s and `attr_timeouts` to stay near zero. **`attr_replies` frozen at a
small value is the signature of the bug fixed this commit** — please surface both
on the UI, they are the regression detector.

---

## 2. New packets

### `PKT_TELEM_ATT = 0x29` — 19 B, ~5 Hz

Gimbal Euler angles and body rates from MoVI attr 22.

| Off | Type | Field | Scale |
|----:|------|-------|-------|
| 0  | u32 | `t_ms` | |
| 4  | u8  | `flags` | bit0 = `att_valid` (sticky — see below) |
| 5  | i16 | `pitch_c` | deg × 100 |
| 7  | i16 | `yaw_c` | deg × 100 |
| 9  | i16 | `roll_c` | deg × 100 |
| 11 | i16 | `roll_rate_c` | dps × 100 — **SCALE UNVERIFIED** |
| 13 | i16 | `pitch_rate_c` | dps × 100 — **SCALE UNVERIFIED** |
| 15 | i16 | `yaw_rate_c` | dps × 100 — **SCALE UNVERIFIED** |
| 17 | u16 | `age_ms` | ms since the last attr-22 reply, clamped 65535 |

⚠️ **Gate on `age_ms`, not on `flags`.** `att_valid` is sticky once attr 22 has
ever decoded, so it says nothing about freshness.

⚠️ **The rate scaling is unconfirmed upstream.** HamFlyAPI's decoder carries
`TODO: verify rate values against iOS Charts screen`, and an earlier revision
placed the rates at different offsets with a different divisor. There is a
verification job for this in §4.

### `PKT_TELEM_DROP = 0x2A` — 47 B, 1 Hz

Centroid dropout statistics, **scoped to the current tracking episode** (reset
on every `AUTO_TRACKING` entry). Counted in the MCU's RX ISR so none are missed
at 71 Hz.

| Off | Type | Field | Notes |
|----:|------|-------|-------|
| 0  | u32 | `t_ms` | |
| 4  | u32 | `episode_ms` | since AUTO_TRACKING entry |
| 8  | u32 | `samples` | centroids received this episode |
| 12 | u16 | `events` | gaps exceeding threshold |
| 14 | u16 | `longest_ms` | longest single gap |
| 16 | u32 | `total_dropout_ms` | summed gap duration |
| 20 | u16×6 | `bucket[0..5]` | `<50 / 50–100 / 100–250 / 250–500 / 500–1000 / >1000` ms |
| 32 | u16 | `dt_ewma_ms_x16` | smoothed inter-arrival, **1/16 ms LSB** (divide by 16) |
| 34 | u16 | `thresh_ms` | dropout threshold in force |
| 36 | u16 | `coast_events` | coast episodes this tracking episode |
| 38 | u32 | `coast_total_ms` | summed coast time |
| 42 | u16 | `coast_longest_ms` | |
| 44 | u16 | `kf_rejects` | innovation-gate rejections (0 until day 2) |
| 46 | u8  | `coast_enable` | the setting in force, so the log is self-describing |

Note buckets below `thresh_ms` can never be populated — the threshold filters
first, the histogram bins what survives.

**This is the pre/post-coast benchmark.** See §5 for the capture protocol.

---

## 3. New parameters (`PKT_PARAM_SET 0x11` / `PKT_PARAM_GET 0x12`)

Payload is unchanged: `u8 id, f32 value`.

| ID | Name | Range | Meaning |
|----|------|-------|---------|
| 0x09 | `GIMBAL_K` | 1 … 1e6 | mrad/s per normalized unit. **Now persisted and used.** Currently 420. Lower bound is no longer 0 — the day-2 control law divides by it. |
| 0x07 | `STALE_LIMIT` | 0, or 10 … 60000 | **0 now means AUTO**: the MCU derives the age gate from the measured centroid period. Non-zero pins it manually. |
| **0x0A** | `COAST_ENABLE` | 0 / 1 | 0 = command zero rate the moment the sample goes stale; 1 = bridge the gap |
| **0x0B** | `COAST_MAX_MS` | 0 … 60000 | ceiling on any single coast episode (default 1000) |
| **0x0C** | `KF_SIGMA_A` | 0 … 1e4 | disturbance accel PSD, mrad/s²/√Hz |
| **0x0D** | `KF_TAU_C` | 0.01 … 1e4 | disturbance correlation time, s (default 32) |
| **0x0E** | `KF_GATE_NSIG` | 0 … 100 | innovation gate in σ; 0 = gate off (default 3) |
| **0x0F** | `KF_SIGMA_TRIP` | >0 … 1e4 | √P₀₀ that trips AUTO_LOSS, mrad (default 1) |

All fifteen params are emitted as a burst of `PKT_PARAM_VALUE` on every AUTO
entry, so each log is self-describing.

**Please expose `COAST_ENABLE` as a UI toggle** — it is the A/B switch for the
whole coasting study and needs to be flippable between runs without a rebuild.

> ⚠️ **EEPROM note for the operator:** `NV_PARAMS_VERSION` moved 1 → 2, so any
> previously saved block is rejected and the firmware falls back to compile-time
> defaults. Those defaults were updated to the tuned values (Kp 0.005, Ki 0.002,
> Kd 0.002) in the same commit, so nothing is lost — but **send `PKT_PARAM_SAVE`
> once after the first boot on this firmware** to repopulate EEPROM at v2.

---

## 4. Verification jobs (please report results back)

1. **Are `cxerr`/`cyerr` real?** They are documented as the per-frame IWCoG
   centroid standard deviation with a 0.1 µrad LSB. Confirm on the SBC side that
   this is what is actually being transmitted — real per-frame values, correct
   units, correct LSB. Then confirm from an MCU log that the echoed values match
   what was sent and that they **vary frame to frame**. A filter fed a constant
   or placeholder R is worse than one fed a hand-tuned constant, so this needs to
   be positively confirmed, not assumed.
2. **Attr-22 rate scaling.** Command a known slew with `PKT_RATE_BURST` (0x15) at
   several rates, log `PKT_TELEM_ATT`, and check whether `*_rate_c / 100` matches
   the commanded degrees per second. If it does not, report the observed ratio —
   the fix belongs in HamFlyAPI's decoder, not in a scale factor on your side.
3. **Baro/mag are back.** Confirm `PKT_TELEM_BARO` and `PKT_TELEM_MAG` now carry
   changing values with `flags` bit 0 set. They were empty for the whole of the
   previous session because of the MCU-side slot leak.
4. **Bandwidth headroom.** Nobody has confirmed the `UART_SBC` baud rate. Please
   measure or read it from the hardware config and check it against the budget:

   | Direction | Traffic | Bytes/s |
   |---|---|---|
   | Pi → MCU | centroid 17 B @ 71 Hz | ~1210 |
   | MCU → Pi | HOT 31 B @ 20 Hz | ~620 |
   | MCU → Pi | CTRL 50 B @ 20 Hz (tracking) | ~1000 |
   | MCU → Pi | cold, ≤1 packet / 200 ms | ~260 |

   ≈3.1 kB/s total. Comfortable at 115200 (~27%), tight at 57600 (~54%), and if
   the control rate goes to 50 Hz the CTRL row triples. **Report the actual
   baud** so we know whether the control-rate increase is affordable.

---

## 5. Capture protocol for the coast benchmark

Do this **before** the day-2 filter lands. It is the only chance to get a clean
baseline with the tuned PID.

For each configuration, run a tracking episode long enough to accumulate
dropouts (target ≥ 60 s of `AUTO_TRACKING`), and archive the full packet log:

| Run | `COAST_ENABLE` | Controller | Purpose |
|-----|---------------|-----------|---------|
| A | 0 | PID | true baseline: no bridging at all |
| B | 1 | PID | hold-last-command bridging |
| C | 1 | KF (day 3) | estimate-based coasting |

Report per run: RMS and 95th-percentile pointing error, dropout `events` and
`total_dropout_ms`, `coast_events` / `coast_total_ms`, and the fraction of ticks
with `STALE_HOLD` set. Keep the centroid rate and the gains identical across
runs — only the one variable moves.
