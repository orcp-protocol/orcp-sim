# orcp-sim — Changelog

---

## 0.4.1 — 2026-12-14

### Fixed: `el`/`er` were emitted on a no-encoder platform

ORCP v1.2 §4 says a controller configured with `kin.counts_per_rev=0` **MUST NOT**
emit `el`/`er`, because no count is defined. 0.4.0 emitted them unconditionally,
so the reference implementation violated a `MUST NOT` in the specification it
exists to demonstrate.

```
# 0.4.0, with kin.counts_per_rev=0
! STREAM tl=0.000 ... battery=93% t=0 el=0 er=0

# 0.4.1
! STREAM tl=0.000 ... battery=93% t=0
```

⚠️ **`el=0 er=0` is not a harmless zero.** Absent and zero are different
answers: absent means the platform has no encoders, while zero means it has them
and has not moved. A host that reads `el=0` every frame sees a robot whose
wheels never turn — a permanently stalled drive — rather than one that cannot
report position at all. A `ros2_control` hardware interface decides from exactly
this whether to export position state interfaces, and the 0.4.0 behaviour would
have made it export a position that never changes instead of failing loudly.

MC1 FW 1.20.2 gates the same way (`App/Src/stream.c`); this brings the reference
back in line with both the specification and the firmware.

Found by cross-checking captured simulator output against the new `orcp-cpp`
parser, which models the two cases as `std::optional` and so could not collapse
them.

---

## 0.4.0 — 2026-12-14

### `CAPS` (ORCP v1.2 §4)

ORCP v1.2 promotes `CAPS` from a reserved vendor name to a standard command, and
the simulator now implements it — **ungated in `base`**. That is the opposite
treatment from `coast_park` and `stop_hold`, which default off so `base` stays a
clean reference of the standard; `CAPS` *is* the standard now, so a `base` that
withheld it would be the thing that was wrong.

```
>>> CAPS
<<< OK CAPS cmd=PING,CAPS,CMD_VEL,WHEEL,STOP,STATUS,ENABLE,PRESET,INFO,HB,STREAM,GET,SET,SAVE,LOAD,DEFAULTS
```

⚠️ **The reply is filtered by conformance level, not taken from the full command
table.** A Level 1 instance rejects `GET` with `BAD_CMD`, so a Level 1 instance
must not advertise it — v1.2 says the response MUST NOT list a command the
implementation does not support. Advertising one anyway would certify a host for
a call that this very instance fails, which is the exact failure this simulator
exists to catch. `test_caps_is_filtered_by_conformance_level` asserts both halves
together: absent from `CAPS` **and** rejected in fact.

### Now advertises `proto=ORCP/1.2`

`PROTO_VERSION` was held at `1.1` while v1.2 was being drafted. The simulator
implements `CAPS` and emits `el`/`er`, both of which only v1.2 defines, so
advertising 1.1 meant the reference implementation declared a version that did
not define the commands it offered.

### `test_mc1_identity` reads the versions from the profile

They were literals in the test, which made the profile's firmware version a
fact stated in two places - and the 1.20.0 re-sync updated only one. The
firmware-drift tripwire lives in orcp-python's integration test, which pins the
real version deliberately; the invariant here is only that INFO reflects the
profile, so the test now asserts exactly that and cannot go stale again.

### `mc1` profile re-synced to firmware 1.20.0

The profile claimed `fw=1.17.0` while the firmware was at **1.20.0**, and the
bootloader string `bl=1.4.0` while it was at **1.5.2**.

⚠️ **One default was actually wrong, by 27 %:** `batt.divider_ratio` was `5.7`
against the firmware's `7.267`, moved in FW 1.19.1 for the R15 rework. Every
other one of the 63 keys matched on default, min **and** max — so the drift was
narrow, but it was in the key that converts the ADC reading to a battery
voltage.

⭐ **Why it went unseen for three releases.** The only check was an orcp-python
integration test, and it **skips when orcp-sim is not installed** — which was
the default, because orcp-sim was not in orcp-python's dev extras. A test that
skips silently is not a test. orcp-sim is now a dev dependency there, so it
runs; the pins have been bumped to 1.20.0 / 1.5.2.

### `tools/check_mc1_profile.py`

Makes the re-sync a command rather than an archaeology session. It reads the
firmware's own key table, `config_fill_defaults` assignments and `DEFAULT_*`
macros out of `App/Src/config.c`, resolves each dotted key to its
default/min/max, and exits non-zero on any disagreement.

```
tools/check_mc1_profile.py /path/to/MC1/App/Src/config.c
```

📋 Three defaults stay unresolved and are reported rather than guessed at:
`motor.max_rads` and `batt.divider_ratio` are macros from other headers, and
`kin.max_v` is an expression. Those need an eye on the headers; the other 60
resolve automatically.

### `mc1` profile: `CAPS` removed from `not_modelled`

The profile emulates 16 of the controller's 20 commands, up from 15. `ENC`,
`PID`, `SERIAL` and `BOOTLOADER` still answer `ERR code=BAD_CMD`.

⚠️ **`CAPS` puts the vendor-surface gap on the wire for the first time.** Against
the `mc1` profile it lists the standard commands only, while a real MC1 also
advertises `ENC`, `SERIAL` and `BOOTLOADER`. A host reading `CAPS` from the
profile and concluding the device has no `ENC` is wrong about the real
controller.

➡️ It cannot be fixed by adding names to the profile — that would advertise
commands the simulator rejects, breaking conformance and defeating the point.
A profile needs real handlers first. Recorded in
[`docs/vendor-surface-gap.md`](docs/vendor-surface-gap.md), which this turns from
a latent tidiness problem into a reason to act.

📋 `proto=` still reports `ORCP/1.1`. The simulator now implements two v1.2
features (`el`/`er`, which it has emitted all along, and `CAPS`), so the
declaration is behind — but v1.2 is not tagged yet, and claiming a version of an
untagged spec is worse than lagging it. Bump `PROTO_VERSION` at the v1.2 release.

---

## 0.3.1 — 2026-10-14

### `mc1` profile: `kin.max_v` default 1.0 → 0.40

The `mc1` profile matched MC1 firmware on every kinematic default except this
one. The board derives it rather than choosing it:

```
kin.max_v = motor.max_rads × kin.wheel_radius = 8.0 × 0.050 = 0.40 m/s
```

i.e. the fastest the reference drivetrain can actually turn its wheels. At 1.0
the clamp sat above anything the model could reach, so it never engaged.

⚠️ 1.0 is also the value the Getting Started guides instructed readers to set
until Rev C removed it. A reader working through Appendix A against the
simulator would `GET kin.max_v`, see the number the guide had just told them was
wrong, and have no way to tell which to believe — while Appendix A claims the
profile carries "the same defaults" as the board.

Nothing else changes: `motor.max_rads`, `kin.wheel_radius`, `kin.track_width`,
`kin.counts_per_rev` and `kin.max_w` were already correct. The generic `base`
profile is deliberately a different machine and is untouched.

---

## 0.3.0 — 2026-10-14

### ⚠️ `CMD_VEL` answered `wl`/`wr`; the spec and MC1 both say `tl`/`tr`

The simulator had reported the wheel targets under the wrong field names since
its first commit:

```
before   OK CMD_VEL v=0.050 w=0.100  wl=0.422 wr=0.602
after    OK CMD_VEL v=0.050 w=0.100  tl=0.422 tr=0.602
```

ORCP v1.1 §CMD_VEL names them `tl` and `tr` — "target left wheel velocity ...
what the left-side PID will be asked to track" — and that is what MC1 emits. A
host written against the spec, or developed against real hardware, found **no
wheel-target fields at all** in the simulator's reply.

Nothing broke, which is precisely why it survived this long: `orcp-python`
treats `CMD_VEL` as acknowledge-only and never parses the targets, so no test
and no example ever looked. ⭐ But a wrong field name in a *reference
implementation* is worse than most bugs, because it does not fail — it quietly
certifies hosts that the standard would reject, and the error only surfaces
when someone moves from the simulator to a real board.

`wl`/`wr` are not arbitrary: they are the correct spelling in `ENC`, where they
carry wheel *counts*. The simulator does not implement `ENC`, so there was no
collision to disambiguate the two and the mistake had nothing to trip over.
`tests/test_orcp_sim.py` now pins the reply's field names to the spec.

> Note on earlier entries below: where they write `CMD_VEL ... -> wl=… wr=…`,
> the arrow means "produces these left/right wheel targets". That notation is
> left as written; the wire format is `tl`/`tr`.


### ⚠️ `motor.max_rads` was a dead config key — the scaling ceiling ignored it

⚠️⚠️ **The key was settable, stored and reported, and had no effect on
behaviour.** Both scaling sites computed the ceiling from the module constant
`MAX_MOTOR_RADS` instead of from the configuration:

```
before   _scale_to_ceiling(..., self.duty_limit * MAX_MOTOR_RADS)
after    _scale_to_ceiling(..., self._vel_ceiling())   # duty_limit x cfg[motor.max_rads]
```

⭐ MC1 firmware computes `cfg.motor_max_rads × duty_limit`, and the key is
runtime-settable precisely so each chassis can be calibrated. ⚠️ **A simulator
that ignored it made the key look inert and could never reproduce the
straight-arc failure an overstated ceiling causes** — which is the single most
expensive bug this platform has had.

📋 Profiles that do not define the key (it is an MC1 vendor extension, not base
ORCP) fall back to the physical model, i.e. no artificial ceiling below
capability.

### `MAX_MOTOR_RADS` 20.9 → 11.5, and it now means only one thing

⭐ It is **the simulated drivetrain's physical capability** — what the model can
actually deliver at full duty — and no longer doubles as the scaling ceiling.

⚠️ 20.9 was a motor no-load **nameplate** figure (200 RPM). The MC1 reference
drivetrain measures **~11.2 rad/s loaded** and ~11.65 free-running (2026-10-07),
so the model was nearly 2× optimistic.

⭐⭐ **With an honest model, the simulator reproduces the hardware — including
the failure:**

```
capability 11.5 rad/s, SLOW duty limit 0.30 -> 3.45 rad/s achievable

motor.max_rads = 8.0   ceiling 2.40  REACHABLE     wl=1.538 wr=2.400
motor.max_rads = 20.9  ceiling 6.27  UNREACHABLE   wl=4.019 wr=6.270
```

⭐ Those 20.9 figures are **identical to what MC1 produced on the bench**. A
student who sets 20.9 now sees the same saturation the real robot showed.

### mc1 profile synced to firmware 1.17.0

`motor.max_rads` default 20.9 → **8.0**, and `identity.fw` 1.14.3 → **1.17.0**.

📋 A full 63-key comparison against the firmware found **only that one**
divergence — the profile already carried `pid.kp` 0.5, `pid.ki` 7.0,
`kin.wheel_radius` 0.050 and `kin.max_accel` 5.0, i.e. the values MC1's own
documentation had wrong until 2026-10-07. ⭐ The profile was built from the
firmware, not from the docs.

### Tests derive the ceiling instead of hard-coding it

⚠️ Five tests hard-coded `6.27` (= 0.30 × 20.9) and broke the moment the
physical model changed — **the same trap as hard-coding wheel targets from
another profile's `wheel_radius`**, which caught this suite out a day earlier.
They now ask the simulator via a `_ceiling()` helper, and the protocol tests
scale their commands to fit so they stay protocol tests.

### `CMD_VEL` now echoes the accepted target, not the request

ORCP v1.1 §CMD_VEL defines `v`/`w` as *"echo of the accepted target after any
clamping the controller applied"*. With pair scaling in place (below), the
request and the acceptance diverge — and that difference is precisely what tells
a host the drivetrain could not do what it was asked:

```
SLOW preset, ceiling 6.27 rad/s
  asked  v=1.000 w=1.000           radius 1.000 m
  before OK CMD_VEL v=1.000 w=1.000   ← claimed a speed it never delivered
  after  OK CMD_VEL v=0.283 w=0.283   ← radius still 1.000 m, speed honest
```

⭐ **The commanded shape survives the round-trip; the speed is what drops.**
That is the whole point of scaling the pair rather than clamping each wheel, and
now the response says so. Mirrors MC1 firmware **1.16.0**.

📋 `WHEEL mode=VEL` already echoed its post-scaling values, so it needed no
change beyond the scaling itself.

### ⚠️ Arcs straightened out as speed rose, and the robot curled as it stopped

Both halves of the defect fixed in **MC1 firmware 1.15.0**, mirrored here. The
simulator had them independently — it is a reference implementation, and it was
reproducing the bug rather than the standard.

**Wheel-target pairs are now scaled, not clamped individually.** `CMD_VEL` and
`WHEEL mode=VEL` both limit targets to `duty_limit × MAX_MOTOR_RADS`. Clamping
each wheel against that ceiling separately changes `left:right` — and for a
differential drive that ratio **is** the turn radius. An arc whose outer wheel
exceeded the ceiling came out wider than asked; once **both** exceeded it they
pinned to the same value and the robot drove **dead straight while still
echoing the commanded `w`**:

```
before   CMD_VEL v=1.00 w=1.000  ->  wl=6.270 wr=6.270   identical. straight.
after    CMD_VEL v=1.00 w=1.000  ->  wl=5.261 wr=6.270   radius 1.000 m
before   CMD_VEL v=0.30 w=0.750  ->  wl=4.783 wr=6.270   radius 0.650 m
after    CMD_VEL v=0.30 w=0.750  ->  wl=4.019 wr=6.270   radius 0.400 m
```

Scaling gives up speed and keeps the commanded path, which is the correct trade:
the caller asked for a shape, and speed is the part physically unavailable.
Nothing saturates at low speed, which is why this only ever showed above a
threshold — and why it survived so long.

**The acceleration ramp now advances both wheels as a pair.** `kin.max_accel`
was applied to each wheel independently, so the wheel with less distance to
cover arrived first and the ratio drifted throughout every acceleration and
deceleration. On release the inner wheel reached zero while the outer was still
turning, so the robot curled at both ends of every arc, worse the faster it was
going. Both wheels now travel the straight line to their targets and land on the
same tick.

📋 The simulator did **not** share the firmware's third defect: its
`kin.max_accel = 0` handling was already correct.

⚠️ **Note for anyone matching a real controller:** correct targets are not
sufficient. If `motor.max_rads` overstates what the drivetrain delivers, the
ceiling is unreachable, both wheels saturate their duty limit and the *actual*
ratio collapses toward 1.0 — the same symptom, downstream of this fix. On the
MC1 reference chassis the shipped default overstated it ~2×, and a commanded
0.400 m radius was driven as 5.423 m until it was measured and corrected.

Eight regression tests added, including a speed-invariance check (the same
commanded radius must come out the same shape at every speed) and a paired-ramp
check (ratio held throughout, both wheels reaching zero on the same tick).

### Fixed: `test_mc1_identity` asserted a stale profile version

Asserted `fw=1.13.3` after the profile below was re-synced to **1.14.3**, so the
suite has been one test red since that change. 📋 The real MC1 is now on
**1.15.0** — the profile is due another re-sync, which is a separate change.


### `mc1` profile re-synced to firmware 1.14.3

Was declaring **1.13.3**. Three changes, no key-surface change — the profile
still models all **63** keys and `CONFIG` is still 25:

* `identity.fw` → **1.14.3**.
* ⚠️ **`kin.wheel_radius` default `0.049` → `0.050`.** The firmware changed this
  in **1.14.1** and the profile had not followed. It is a **2 % odometry scale
  error**, so anyone comparing simulated odometry against a real board would
  have seen a genuine, small, and very confusing discrepancy.
* ⚠️ **`active` added to `not_modelled.status_fields`.** The real MC1 emits
  `active=0xNNNN` — a bitmask of live safety conditions — in **every** `STATUS`.
  The simulator does not model it, which is fine, but it was the **one gap that
  was not declared**: it read as a missing field rather than a stated
  limitation. Now announced at start-up with the other fourteen.

📋 **R-STOP is deliberately still not modelled.** `reflex` was already in the
declared list and stays there — the firmware gained a real `REFLEX` fault in
1.14.0, but the input is a hardware line a simulator has no way to represent.

---

## 0.2.0 — 2026-08-27

### ⚠️ Behaviour change: unknown parameters are now rejected

`base` and every profile now **reject unrecognised `key=value` parameters**
instead of ignoring them, per ORCP v1.1 §4:

> *"Conformant implementations MUST reject unknown bracketed parameters they do
> not recognise, rather than silently ignoring them, so a host writing against
> the spec cannot accidentally invoke vendor-specific behaviour on a different
> controller."*

**This will fail host code that previously passed**, which is precisely the
point — and precisely why it is a surprise. `WHEEL l=1 r=1 torque=5`,
`ENABLE ON force=1` and `CMD_VEL v=0.1 w=0 accel=9` all used to answer `OK`.

⚠️ **A simulator that ignores an unknown parameter does not merely tolerate a
bad host — it CERTIFIES one**, telling the author their code is fine while it
asks for behaviour no controller implements. `--profile base` is what people run
to check conformance, so getting this wrong is worse here than in a product.

`SET` additionally rejects more than one parameter.

**Also removed: `STREAM ON rate=10`.** §STREAM's syntax is
`STREAM <ON|OFF> [rate]` — the rate is a *bare* argument. The kv form was
non-standard and accepting it certified hosts the spec does not. Bare
`STREAM ON 10` is unaffected.

### Added

* **Three profile capability fields**, all defaulting off so `base` stays a clean
  ORCP v1.1 reference: `config_decimals` (fractional digits in `GET`),
  `coast_park` (`STOP COAST` rolls to rest then parks), `stop_hold`
  (`STOP … hold=` and the `STATUS hold=` field).
* **`not_modelled`** — a profile declares what it does *not* reproduce, announced
  at start-up. The MC1 profile implements 15 of the controller's 20 commands;
  without this, a vendor tool reaching for `CAPS` or `SERIAL` gets a bare
  `ERR code=BAD_CMD` and looks broken rather than unmodelled. A test asserts the
  declaration is honest in both directions — ⚠️ *a stale disclaimer would be
  worse than none, because it would be believed.*
* `STOP [mode=…] [hold=…]`, coast-and-park, and the position-hold model.

### Fixed — the MC1 profile had drifted five firmware releases

Regenerated **from `App/Src/config.c`** rather than hand-maintained: 46 → **63
keys**, tracking FW 1.13.3 / CONFIG 25.

⚠️ **It still offered `current.scale`**, which the firmware split per-side at
CONFIG 24 — so host code written against the simulator would `SET` a key that
`ERR`s on a real board. **A "missing keys" check would never have caught that**,
which is why the drift check must fail on *removed* keys too.

Also: 13 wrong defaults, **the motor and encoder invert flags reversed on all
four channels** (anyone establishing wheel direction against the simulator got
the opposite of a real board), `battery` rendering as a band label when the MC1
reports a percentage, and `GET` at 3 decimals when the MC1 moved to 6.

📋 The profile and its own test asserted the same wrong battery value, which is
how it survived. Tests written against the thing they test do not check it.

### ⚠️ Known limitation

A vendor profile models the **protocol surface, not the whole command set**. See
`docs/vendor-surface-gap.md`.
