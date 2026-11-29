# Palisade LX3 (2026, gas, HDA II/LFA2) — porting findings

Owner's vehicle: 2026 Hyundai Palisade Calligraphy, gas (non-hybrid), LX3 platform, HDA2, CAN-FD, comma 3X.
Harness: comma Hyundai N with the CAN H/L pairs manually swapped from stock pinout. **Confirmed correct** — see "Bus mapping" below. Keep the flip.

Routes referenced:
- Before pin flip: `69fb86b6677ce882/00000000--3284f58264/0`
- After pin flip: `69fb86b6677ce882/00000003--94eb544029` (3 segments)
- Deliberate button-press test: `69fb86b6677ce882/00000008--c7bfd877d8` (7 segments, car unrecognized → panda in passthrough)
- First run of this branch, car recognized, parked passive test (LFA ×4 on/off, full-lock sweep, no cruise): `69fb86b6677ce882/00000004--925bf85ead` (2 segments)
- Second run, MADS on, longitudinal off, parked LFA presses + door cycles + ~5 s of driving: `69fb86b6677ce882/00000008--89dc7fcd9c` (see "Run with MADS on" below)
- Reference (known-working, same `hyundai_n` harness, not the owner's car): `KIA_SPORTAGE_HEV_2026` test route `1635e7fee82dec3b/00000000--aa7efe7199`

## Bus layout (from the owner's own captured logs, after the pin flip)

- Bus 1: powertrain/steering (`STEERING_SENSORS` 0x125, `LFA_ALT` 0xCB, `SCC_CONTROL` 0x1A0, `CRUISE_BUTTONS_ALT` 0x1AA, `LFAHDA_CLUSTER` 0x1E0, `CCNC_0x161` 0x161 — everything of interest lives here)
- Bus 0: camera/radar
- Bus 2: mirror of bus 0

## Bus mapping — resolved

Bus roles for CAN-FD cars are **not** fixed by our static `values.py` flags. `interface.py` auto-detects them per-vehicle from the fingerprint:

```python
cam_can = CanBus(None, fingerprint).CAM                          # bus 2, single panda
lka_steering = 0x50 in fingerprint[cam_can] or 0x110 in fingerprint[cam_can]
CAN = CanBus(None, fingerprint, lka_steering)
```

If `0x50`/`0x110` show up on the camera's own transmit bus (bus 2), `lka_steering` is detected `True` and the code assigns powertrain (`ECAN`) = bus 1, camera (`ACAN`) = bus 0. Otherwise `ECAN` = bus 0, `ACAN` = bus 1. This is independent of the `CANFD_ANGLE_STEERING` flag we set — a car can be (and Sportage HEV 2026 is) both `lka_steering=True` *and* angle-steering at the same time.

Checked all three routes for `0x110` (0x50 never appears in any of them):

| | bus 0 | bus 1 | bus 2 | 0x110 seen on |
|---|---|---|---|---|
| Owner, before flip | 215 IDs (steering/cruise) | 86 IDs (camera/radar) | 29 msgs (nearly dead) | bus 1 |
| Owner, after flip | 87 IDs (camera/radar) | 222 IDs (powertrain) | 150 IDs | bus 0 **and** bus 2 |
| Sportage HEV 2026 reference | 86 IDs | 235 IDs | 148 IDs | bus 0 **and** bus 2 |

The owner's after-flip topology (87 / 222 / 150) closely matches the known-working reference (86 / 235 / 148) — same shape, and the same 0x110-on-bus-0-and-2 signature that drives `lka_steering=True` → `ECAN=1`, which is exactly where the owner's powertrain data actually is. The before-flip topology doesn't resemble the reference at all, and its near-dead bus 2 (29 messages vs. ~150 on a healthy one) indicates that connection was genuinely mis-wired, not merely cross-labeled.

**Verdict: keep the flip. No code-side bus override is needed** — the existing fingerprint-based auto-detection already resolves to the correct bus for this wiring.

**Side effect worth knowing:** because `lka_steering` auto-detects `True` for this car, it will *also* pick up `HyundaiFlags.CANFD_LKA_STEER_MSG` at runtime (dynamically — not something set in `values.py`). For lateral-only operation (`openpilotLongitudinalControl=False`), this means `carcontroller.py` sends steering as `"LKAS"`/`"LKAS_ALT"` (not `"LFA"`), and does **not** send the `"LFA"` (0x12A) or `LFAHDA_CLUSTER` (0x1E0) messages at all — confirmed on-car, see Open issue 1 (resolved) below.

## Fingerprint

Platform code `LX3` confirmed in ECU firmware (radar `0x7d0`, camera `0x7c4`). Fingerprint added as `CAR.HYUNDAI_PALISADE_LX3` (`HyundaiFlags.CANFD_ANGLE_STEERING | HyundaiFlags.CANFD_ALT_BUTTONS`).

**EPS firmware (corrected):** earlier passive routes showed no `eps` (MDPS) response, and this doc previously said so. On the first recognized run (`00000004--925bf85ead`) the MDPS *did* answer at `0x7d4`, bus 1:

```
b'\xf1\x00LX3 MDPS R 1.00 1.03 57700P9000  2551_LX3kI_RLN103'
```

The car still fingerprinted from FW (source `fw`, not fuzzy, 15 FW entries) with that extra ECU present. Other `CANFD_ANGLE_STEERING` cars in this codebase have no `eps` entry, so the earlier "none of them respond" observation was about those fingerprints, not a property of the MDPS.

Runtime flags observed in `carParams` on the recognized run: `CANFD | CANFD_ANGLE_STEERING | CANFD_ALT_BUTTONS | CANFD_LKA_STEER_MSG | CANFD_LKA_STEER_MSG_ALT` (the last two auto-detected, see bus mapping). `safetyParam` = 1200, `openpilotLongitudinalControl` = False, `pcmCruise` = True.

## Steering messages

- `0x125` `STEERING_SENSORS` — measured angle, confirmed present continuously on bus 1, decodes sanely (full-lock sweep both directions observed, ±510°).
- `0xCB` `LFA_ALT` — the angle command message (confirmed to exist in the shared CAN-FD dbc; this is what `carcontroller.py` sends for angle-steering cars via `create_steering_messages` under the "LFA" message name — same address).

## Button message: `CRUISE_BUTTONS_ALT` (0x1AA) present, but its button fields are dead

- Standard `CRUISE_BUTTONS` (0x1CF, 8 bytes) **never appears on any bus**, in ~550s of combined logs across two routes.
- `CRUISE_BUTTONS_ALT` (0x1AA, 16 bytes) is present continuously on bus 1 — confirms `CANFD_ALT_BUTTONS` is the correct flag for the *address*.
- However, across a route with deliberate presses of every cruise button (main, RES, SET, CANCEL, gap×4, LFA×4), the DBC's named fields in this message never moved:
  - `CRUISE_BUTTONS` (bit 36, 3 bits): always 0
  - `ADAPTIVE_CRUISE_MAIN_BTN` (bit 34): always 0
  - `LDA_BTN` (bit 39): always 0
  - `NORMAL_CRUISE_MAIN_BTN` (bit 41): always 0 (byte 5, which never changes at all in this message)
- The bytes that *do* change in 0x1AA (bytes 4, 6, 8, and low bits of 10/11) are rolling counters/heartbeats (binary-counter halving pattern confirmed), not button state.
- One genuine sparse signal was found at byte 9 / byte 10 bit 7 (mirrored), 5 discrete pulses, but all 5 occur while the vehicle is *moving*, not during the parked test — best (unconfirmed) guess is turn-signal-stalk activity, not a button.

**Conclusion: on LX3, cruise/LFA button state is not carried in `CRUISE_BUTTONS_ALT` at all.** `CANFD_ALT_BUTTONS` gets the parser looking at the right *address*, but the fields carstate.py reads from it (`CRUISE_BUTTONS`, `ADAPTIVE_CRUISE_MAIN_BTN`, `LDA_BTN`) will never produce a button event on this car. The real button message is `WHEEL_BUTTONS_ALT` 0x10B, next section.

## Wheel buttons — resolved: `WHEEL_BUTTONS_ALT` (0x10B)

Found by scanning every bit on every bus for toggles within 0.2 s of each button press on the two recognized runs, then
decoding the full payload on the passthrough button-press route (`00000008--c7bfd877d8`), where the panda forwarded the
camera untouched so the cluster and SCC answered every press.

Message: **0x10B, 16 bytes, 25 Hz, E-CAN (bus 1).** Bytes 0-1 are the standard HKG CAN-FD checksum (matches `hkg_can_fd_checksum` on
501/501 logged frames), byte 2 is the counter and it **advances by 2 per frame** (5745 of 5747 deltas, same gateway
half-rate pattern as 0x100/0x130). Not multiplexed: bytes 3-15 hold one fixed pattern (byte 11 = 0x20) and only **byte 10**
ever changes. Byte 10 is a button-ID byte held for ~0.2-0.25 s per press:

| Byte 10 | DBC bit | Car's response on the passthrough route | Button | Signal |
|---|---|---|---|---|
| 0x80 | 87 | `LFA_ICON` (0x1E0 and 0x161) toggled ~0.45 s after every pulse; 6 pulses = 4 parked + 2 driving LFA presses | LFA | `LFA_BTN` |
| 0x08 | 83 | `SCC_CONTROL.MainMode_ACC` and `ACCMode` went 0→1 with `VSetDis` 20 (t=143.3, 219.3); second press turned it off (t=218.4). In Park it only raised cluster `ALERTS_5`=4 | cruise / main (speedometer icon) | `MAIN_BTN` |
| 0x01 | 80 | cluster `SETSPEED_SPEED` and `VSetDis` +1 per press (145.8 … 152.0, 220.5 … 222.5) | RES + | `RES_ACCEL_BTN` |
| 0x02 | 81 | `SETSPEED_SPEED` and `VSetDis` −1 per press (149.2, 224.9 … 227.1) | SET − | `SET_DECEL_BTN` |
| 0x03 | 80+81 | 5 presses in Park (61.6 … 82.4), no cluster or SCC response | **unidentified: gap or cancel** | deliberately unmapped |

The parked part of that route was described as RES, SET, CANCEL, gap×4, main, LFA×4 but the log holds 2× 0x08, 5× 0x03,
4× 0x80, so the parked codes cannot be assigned from the description alone; the Drive segment is unambiguous. 0x03 needs one
short test in Drive with cruise engaged (press gap, then cancel, ~5 s apart) so the cluster distinguishes them. Until then both
openpilot and the panda treat RES+SET-together as *no button*.

The camera's `LKAS_ALT.LFA_BUTTON` (bit 56, bus 2) is an echo of the 0x80 press: it pulses ~20 ms after the 0x10B bit falls.
It is superseded by 0x10B, which is earlier, checksummed, on the validated powertrain bus, and readable by the panda.

**Implemented on this branch** (`HyundaiFlags.CANFD_ALT_WHEEL_BUTTONS`, `HyundaiSafetyFlagsSP.CANFD_ALT_WHEEL_BUTTONS` = safety_param_sp bit 9):

- DBC: `WHEEL_BUTTONS_ALT` with the four bit signals above.
- carstate: `cruise_buttons` (RES/SET), `main_buttons` and `buttons_counter` from 0x10B; `mads.py` reads `LFA_BTN` from it (the camera-echo path is gone). Parser counter step 2.
- panda: `HYUNDAI_CANFD_ALT_WHEEL_BUTTONS_RX_CHECKS` = the alt-buttons + half-rate set **plus** 0x10B (checksum, exact +2 counter, 25 Hz). 0x1AA stays in the set. The rx hook decodes RES/SET/main/LFA from 0x10B for `hyundai_common_cruise_buttons_check` and the MADS button, and skips the 0x1AA field decode (those fields are always zero here and feeding both messages into the recent-press counter would shrink its window). The flag only takes effect on top of `CANFD_ALT_BUTTONS` + `CANFD_HALF_RATE_COUNTERS`; without them the panda falls back to the previous set and ignores 0x10B.
- panda checksum: `hyundai_common_canfd_compute_checksum` had no final XOR for 16-byte frames (only 24 and 32). No 16-byte message was checksum-checked before (every 16-byte RX entry has `ignore_checksum`), so nothing existing changes; the 16-byte constant `0x041D` from `hkg_can_fd_checksum` was added and a test feeds real logged 0x10B frames through the panda.
- Replay of both recognized routes through `CarInterface` with the rebuilt `carParams`: `canValid` on every frame after startup; on `c7bfd877d8` the events are mainCruise ×2 (Park), lkas ×4, mainCruise, accelCruise ×7, decelCruise, mainCruise ×2, accelCruise ×4, decelCruise ×4, lkas ×2 in exactly the logged order, `cruiseState.enabled` follows `ACCMode` (143.3-153.1, 219.3-236.2), and the five 0x03 presses produce no event. On `89dc7fcd9c` all 9 presses are `lkas`.

## Where the real state lives instead

**`SCC_CONTROL` (0x1A0/416, sender ADRV)** — `MainMode_ACC` (bit 66), `ACCMode` (bit 68, 3 bits), `DISTANCE_SETTING` (bit 88, 3 bits) all correctly reflect main-cruise-on, engage, and cancel, but **only once the vehicle is moving** — pressing these buttons while parked produced no observable state change at all (the ACC system appears to refuse to arm while stationary; not a decode failure).

**`LFAHDA_CLUSTER` (0x1E0/480) `LFA_ICON`** (bit 47, 2 bits) and **`CCNC_0x161` (0x161/353) `LFA_ICON`** (bit 224, 4 bits) both toggled 0↔1 at the *identical* timestamps, matching the owner's described LFA on/off/on/off sequence (4 transitions while parked, one more pair while driving). `LFA_ICON == 0` corresponds to LFA off.

## Open issue 1 — resolved (LFA button is `LKAS_ALT.LFA_BUTTON` on the camera bus)

**Question:** is `LFA_ICON` (in `LFAHDA_CLUSTER` 0x1E0 and `CCNC_0x161` 0x161) a genuine car signal we can use as the LFA/MADS button, or is it circular with something we transmit?

**Answer from the recognized passive run (`00000004--925bf85ead`):**

- We never transmit 0x1E0, 0x12A (`LFA`) or 0xCB (`LFA_ALT`). `sendcan` only carried `LKAS_ALT` (0x110) and `CAM_0x362` (0x362) on bus 0 (A-CAN), from t=15.6 s when the panda entered `hyundaiCanfd` safety mode, plus one-shot diagnostic queries. So `LFA_ICON` is **not** circular with our code.
- But `LFA_ICON` **never moved** in this route. Both 0x1E0 and 0x161 were byte-for-byte constant for all 86 s, despite 4 on/off LFA cycles (8 button presses).
- The button itself was found in the **camera's own** `LKAS_ALT` (0x110) message on bus 2: signal `LFA_BUTTON` (bit 56, 1 bit, already in `hyundai_canfd.dbc`) pulsed to 1 for ~30 ms at t = 36.2, 40.1, 43.9, 47.4, 51.2, 55.0, 58.5, 62.0 s — 8 pulses, ~3.7 s apart, matching the presses.
- Why the icon stayed off: in `hyundaiCanfd` mode with `CANFD_LKA_STEER_MSG_ALT`, the panda **blocks** the camera's 0x110 from being forwarded bus 2 → bus 0 (bus-0 receptions of 0x110 stop at t=15.6 s exactly) and openpilot sends its own 0x110 with `LFA_BUTTON = 0`. The ADRV never sees the press, so it never toggles `LFA_ICON`.
- Cross-check on the unrecognized button-press route (`00000008`, panda in `elm327` passthrough, camera 0x110 forwarded untouched): `LFA_BUTTON` pulsed at 87.16, 92.16, 96.68, 102.12, 228.81, 232.45 s and `LFA_ICON` in 0x1E0 toggled ~180 ms after each (87.34, 92.34, 96.83, 102.29, 228.97, 232.62). Causal chain: button → camera `LKAS_ALT.LFA_BUTTON` → forwarded to ADRV → `LFA_ICON`.

**Conclusion:** `LFA_ICON` was a real car signal, but it is *downstream of a message we intercept*, so it is dead whenever openpilot is running. Do not use it. The camera-bus `LKAS_ALT.LFA_BUTTON` was used as the button source for one run; it has since been replaced by the physical button message `WHEEL_BUTTONS_ALT` 0x10B bit 87 on E-CAN (see "Wheel buttons — resolved"), which precedes the camera echo and is also what the panda reads.

## What blocked engagement on the recognized run (must be fixed before any engagement test)

The car was recognized and openpilot never engaged (as intended: `selfdriveState.enabled` false on all 7618 frames, MADS disabled/unavailable, `cruiseState.enabled` never true, panda `controlsAllowed` false throughout). But it also *could not* have engaged, for two independent reasons:

### A. openpilot side: `carState.canValid` was False on every frame → permanent `canError` ("Unknown Vehicle Variant") from t=16.5 s

Replaying the route's CAN through the car's own parsers (`Bus.pt` on bus 1, `Bus.cam` on bus 2) gives five failing messages:

| Message | Addr | Failure | Notes |
|---|---|---|---|
| `DOORS_SEATBELTS` | 0x411 | never appears on any bus | LX3 equivalent unknown |
| `BLINKERS` | 0x413 | never appears on any bus | LX3 equivalent unknown; blinkers were used in route `00000008` |
| `HOD_FD_01_100ms` | 0x2AF | never appears on any bus | hands-on-detection; LX3 equivalent unknown |
| `GEAR_SHIFTER` | 0x130 | received, checksum OK, **counter +2 per frame** | 4242 frames in 86.6 s ≈ 49 Hz; `MAX_BAD_COUNTER` hit immediately |
| `ACCELERATOR_BRAKE_ALT` | 0x100 | received, checksum OK, **counter +2 per frame** | same 49 Hz / +2 pattern |

`GEAR_ALT` 0x40 shows the identical 49 Hz / +2 pattern (not currently parsed because 0x130 is present). `ACCELERATOR_ALT` 0x105 has a constant counter. Everything else parsed (`WHEEL_SPEEDS`, `STEERING_SENSORS`, `MDPS`, `IMU_01_10ms`, `TCS`, `SCC_CONTROL`, `CRUISE_BUTTONS_ALT`, `ADAS_CMD_50_50ms`, `FR_CMR_02_100ms`, `CAM_0x362`) was valid with good counters and checksums. The +2 pattern looks like the LX3 gateway relaying nominally 100 Hz messages at half rate; the DBC checksum still verifies, so the frames are genuine.

Note also: bus 0 and bus 2 carry a *different* 0x100 (24 bytes) than bus 1 (32 bytes). Only the bus-1 one is `ACCELERATOR_BRAKE_ALT`.

### B. panda side: `safetyRxChecksInvalid` True on 698 of 700 `hyundaiCanfd` frames → `controlsMismatch`, and `controls_allowed` forced false

`opendbc/safety/modes/hyundai_canfd.h`, LKA-steering branch (`hyundai_canfd_lka_steer_msg && !longitudinal`), used `HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)` unconditionally — the comment literally said "Does not use the alt buttons message". That requires `CRUISE_BUTTONS` **0x1CF** on bus 1, which this car never emits (confirmed across every route). The common checks also require either `0x35` or `0x100` with a +1 counter; 0x35 is absent and 0x100 steps by 2, so that check fails too. Either failure alone keeps `controls_allowed` false.

**Fixed on this branch (not yet driven):**

- The LKA-steer branch now selects `HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1)` (0x1AA instead of 0x1CF) when `CANFD_ALT_BUTTONS` is set. The 0x1CF variant is untouched for cars that use it.
- A new generic `counter_step` field on `CanMsgCheck` (default 0 → +1, so every existing message is unchanged) lets a message declare a fixed counter increment. `HYUNDAI_CANFD_HALF_RATE_GAS_COMMON_RX_CHECKS` uses it to expect exactly +2 on 0x100 — checksum, counter and frequency checks all still apply; only 0x100 is listed (0x35 absent, 0x105 present but its counter never moves, so it must not be an alternative). Selected only when `CANFD_ALT_BUTTONS` **and** the new `HyundaiSafetyFlagsSP.CANFD_HALF_RATE_COUNTERS` (safety_param_sp bit 8) are set; `interface.py` sets that bit from `HyundaiFlags.CANFD_HALF_RATE_COUNTERS`.
- `HYUNDAI_ANGLE_MODEL_HYUNDAI_PALISADE_LX3` (id 11) added with `slip_factor = -0.0005647415830223231`, `steer_ratio = 14.3`, `wheelbase = 2.97`, computed with `calc_slip_factor(VehicleModel(CP))` exactly like the existing entries. The ISO lateral accel/jerk limits are the shared ones in `steer_angle_cmd_checks_vm`; the entry only fixes the physics so they are enforced at this car's angle scale. `test_lateral_jerk_limit` passes for `HYUNDAI_PALISADE_LX3` with it.
- New safety tests: `TestHyundaiCanfdLKASteeringAltAngleAltButtons` (0x1AA satisfies the checks, 0x1CF no longer does, +2 gas counter still rejected without the flag) and `TestHyundaiCanfdLKASteeringAltAngleHalfRateCounters` (+2 accepted, +1 and repeated frames rejected, flag without alt buttons falls back to the standard checks).

### Fix status (openpilot side) — implemented, not yet driven

Implemented on this branch (opendbc), verified only by replaying the two routes above through
`CarInterface` with `carParams` rebuilt via `get_params` (`canValid` holds for the whole route once
fingerprinting finishes; the panda-side blocker below is untouched):

| Need | Where it lives on LX3 | How it was verified |
|---|---|---|
| Driver seatbelt | `SEATBELTS_ALT` 0x3E0 (24 B, ~5 Hz, E-CAN), `DRIVER_SEATBELT` bit 24, 1 = latched | Route `00000008`: bit was 1 the whole drive and dropped to 0 at t=387.5 s, 0.2 s after the shift to P at the end. Route `00000004` (parked test): 0 throughout. |
| Driver door | `DOORS_ALT` 0x3E2 (16 B, ~5 Hz, E-CAN), `DRIVER_DOOR` bit 64 | **Verified** on `00000008--89dc7fcd9c`: three driver-door open/close cycles (165.3-167.3, 168.6-175.8, 178.1-179.8 s) registered as `doorOpen`. Byte 9 bits 2/4/6 + byte 10 bit 0 all cleared right after the shift out of P (auto door lock), so those are lock states. |
| Blinkers | `BLINKERS_ALT` 0x3E3 (16 B, ~5 Hz + event frames, E-CAN). Left: lamp bit 90, active bit 93. Right: lamp bit 92, active bit 95. Each side is a 2-bit field (on = lamp bit, off = the bit below it); byte 12 bit 1 = any indicator active. | Route `00000008`: lamp bits flash at 1.25 Hz inside constant "active" envelopes. Left/right assignment from steering direction: all 3 left bursts sit at positive (left) angles (e.g. +239° mean leaving the parking spot), all 5 right bursts at negative angles (down to −330°). Matches the third-party DBC. |
| Hands-on detection | **Not found.** 0x2AF does not exist on this car. 0x3D4 byte 5 (0x90/0x60) only follows driver *torque* direction (non-zero in 19 % of high-torque samples, 1.6 % otherwise), so it is not a capacitive hands-on signal. | `hands_on_steering_grip` is not read on this platform; it is unused elsewhere anyway. `steeringPressed` comes from MDPS torque and works (16 transitions during the parked sweep). |
| Gear / accelerator counters | `GEAR_SHIFTER` 0x130 and `ACCELERATOR_BRAKE_ALT` 0x100 arrive at ~49 Hz with COUNTER +2 per frame (4238 of 4241 deltas). `GEAR_ALT` 0x40 same pattern; `ACCELERATOR_ALT` 0x105 counter is constant. | New `HyundaiFlags.CANFD_HALF_RATE_COUNTERS` → `CANParser.set_counter_step(msg, 2)` for the gear and accelerator messages. Replay of `00000008` decodes P→R→N→D→N→R→P, brake before the shift to R, gas pulses while driving. |
| LFA / MADS button | `WHEEL_BUTTONS_ALT` 0x10B (E-CAN), `LFA_BTN` bit 87, held ~0.2 s per press | See "Wheel buttons — resolved". Replay: 6/6 on `c7bfd877d8`, 9/9 on `89dc7fcd9c`, each followed by the car's own `LFA_ICON` toggle on the passthrough route. |
| Cruise buttons | `WHEEL_BUTTONS_ALT` 0x10B: `RES_ACCEL_BTN` bit 80, `SET_DECEL_BTN` bit 81, `MAIN_BTN` bit 83 | Cluster set speed ±1 per RES/SET press, SCC on/off per main press on `c7bfd877d8`. Gap and cancel not yet identified (code 0x03 is one of them). |

Flags added: `HyundaiFlags.CANFD_ALT_BODY_MSGS` (0x3E0/0x3E2/0x3E3 instead of 0x411/0x413, no 0x2AF) and
`HyundaiFlags.CANFD_HALF_RATE_COUNTERS`; both set statically on `HYUNDAI_PALISADE_LX3`.

Still open after this: which of gap / cancel is byte-10 code 0x03 in 0x10B (the other one has not been seen at all). Until
that is tested, openpilot never emits a `gapAdjustCruise`/`cancel` button event on this car and the panda does not count
0x03 as a recent press. RES, SET and main are decoded from 0x10B on both sides now, so the panda's recent-press
requirement for stock-cruise engagement (`hyundai_common_cruise_state_check`) can be met.

## Run with MADS on (`00000008--89dc7fcd9c`) — why every LFA press ended in "Controls Mismatch: Lateral"

Build 1a57f8a25e (0x1AA RX checks + half-rate counter + angle model, LFA from the camera echo). Fingerprinted, `canValid`
throughout, `safetyRxChecksInvalid` false throughout, no TX blocked, no panda faults — the previous run's blockers were gone.

- Nine presses of the LFA button (all nine: 0x10B byte 10 = 0x80; no 0x08 anywhere, so the cruise button was not pressed
  on this run despite what it felt like). Five in Park (MADS toggled on/paused, "Gear not D"), three in Drive.
- Each Drive press: openpilot MADS `enabled/active` at once (from the camera-echo `LFA_BUTTON`), then exactly 2 s later
  `controlsMismatchLateral` → "TAKE CONTROL IMMEDIATELY" and MADS disabled. Panda `controlsAllowedLateral` was false for
  the entire route: its MADS button is read from 0x1AA bit 39 and its ACC-main edge from `SCC_CONTROL` bit 66, and neither ever
  moved. `mads.py` counts 200 frames of "openpilot active, panda not" and disengages. This is what the 0x10B work fixes.
- openpilot never commanded steering: `carControl.latActive` stayed false because MADS was always dropped before `vEgo`
  exceeded the standstill threshold (max 0.5 m/s). The transmitted `LKAS_ALT` kept `LKAS_ANGLE_ACTIVE` = 1 (inactive),
  torque gain 0, angle request tracking the measured angle, identical to the (blocked) camera frame except
  `LKA_SysIndReq` 1 vs 0. `SCC_CONTROL` and the cluster (0x161) never changed. Nothing in the log explains the "held
  off-center" feel; the angle request tracks the MDPS angle (0xEA), which reads ~7 % larger than 0x125.
- Calibration: calibrated, 100 %, 15 blocks, pitch 0.137 rad (within limits).
- Door bit verified (three open/close cycles), seatbelt buckled at 192.8 s, gear P→R→N→D→N→R→D→N→R→P all decoded.

### Also confirmed on this run

- `STEERING_SENSORS` 0x125: continuous, 100 Hz, valid; full-lock sweep +510.6° (t=68.6) / −509.9° (t=74.8), mirrored in `carState.steeringAngleDeg`.
- No panda faults, no relay malfunction. Alerts were only `startupMaster` and the permanent `canError`; events `canError`, `controlsMismatch`, `locationdTemporaryError` (side effect of invalid carState).
- Benign log noise: "car doesn't match any Neural Network model", iso-tp bad responses during the FW query, athenad websocket exceptions.

## Open issue 2 — resolved

Bus mapping is no longer an open issue. See "Bus mapping — resolved" above: the flip is correct, matches the reference car's topology, and needs no code change.

## First road test (`00000011--6f004f6f07`, lane lines, 15-25 mph) and override tuning

122 s active, one LFA engage, no alerts, no panda blocks. Hands-off tracking: command minus MDPS angle mean 0.03°, std 0.38°,
lag under 50 ms, no oscillation, command rate p99 10°/s. The model put the car 1-16 cm right of lane center (not left);
the wheel held +0.9° (left) on straights, which the angle-offset learner (reset that drive, +0.27° by the end) had not
absorbed. Both `paramsd` and `calibrationd` reset at the start of that drive; calibration finished at 98 s and its yaw
ended ~1° from the previous drive, so the perceived left bias is unconfirmed until calibration settles.

**Override stiffness.** `STEER_THRESHOLD` is 175 torque units for every `CANFD_ANGLE_STEERING` car and tripped promptly
(peaks 185-541, similar scale to the Sportage HEV reference route, median override peak 392). The stiff feel came from
`compute_torque_reduction_gain`: at 23 mph the stock table only reaches its floor (~0.19) at ~525 units, so 400-470 unit
pushes left the gain at 0.25-0.40. `HyundaiFlags.CANFD_FAST_OVERRIDE_HANDOFF` (LX3 only) keeps the ceiling, shelf, floor and
the nudge region (bp1/bp2) but starts the drop at 180-200 units (always above the 175 override threshold) and reaches
the floor at 240-360 units instead of 400-700. Panda untouched (it only checks raw gain <= 250 and zero while inactive).
Trade-off: torque spikes above ~200 (rough road) now cut authority sooner, and the recovery ramp (+0.004/frame) is
unchanged, so a brief spike costs up to ~0.5 s of reduced assist. Tests: `tests/test_torque_reduction_gain.py`.

## Stock HDA takes lateral while stock ACC is engaged (`00000018--30cfc70d81`)

How steering reaches the MDPS on this car: our `LKAS_ALT` (0x110) goes out on A-CAN, the ADRV re-transmits it on E-CAN
as `LFA_ALT` (0xCB), and the MDPS steers to 0xCB only. With MADS alone the relay is byte-faithful (angle within 0.3°,
gain identical, one-frame lag; 0xCB has a +1 counter and valid checksum on every frame). 0.7 s after stock ACC engaged
(`ACCMode` 1 at 104.60 s) the ADRV lit `HDA_ICON`, switched `LFA_ICON` to 2 and **substituted its own request on 0xCB**
(angle 3-8° from ours, gain 0.0-0.4 while we sent 0.85). The MDPS followed 0xCB to 0.44° and ignored us by 3.4° on
average; driver torque p90 rose from 65 to 141. The camera's own 0x110 stayed inactive throughout, so the request came
from the ADRV. Substitution ended ~3 s after the brake cancel. The green wheel (`LFA_ICON` = 2 in 0x1E0, an ADRV message
we cannot override) mirrors our active steering once main cruise has been on; it stayed lit because `MainMode_ACC` was
left on until engine off. On the Sportage HEV reference route the ADRV kept relaying openpilot through ACC-on driving,
so the 0x362 "no lane lines" spoof (which is sent on the LX3 too, same byte layout) is not enough here. Likely trigger:
our own 0x110 reporting LFA active (`LKA_RcgSta` 3, `LKAS_ANGLE_ACTIVE` 2, `LKA_SysIndReq` 2 once openpilot is enabled).

**Implemented (opendbc + sunnypilot, no panda changes), gated on `HyundaiFlagsSP.CANFD_ADRV_LATERAL_TAKEOVER`:**

1. `carStateSP.stockLateralActive` = `cruiseState.enabled`. MADS raises `stockLateralActive` ("openpilot steering paused /
   Steer manually"), goes to *paused* whether or not openpilot is PCM-enabled, refuses LFA presses while it lasts
   (`lkasBlockedByStockLateral`: "openpilot Unavailable / Cancel cruise to resume steering", no state change so cancel
   restores the pre-cruise MADS state), and resumes silently when ACC disengages.
2. Relay watchdog (`opendbc/sunnypilot/car/hyundai/adrv_relay.py`): 0xCB vs a *model* of what a faithful ADRV would relay
   from the last 0x110 we sent. The relay is not a byte copy: it clamps the angle at ±176.7° and slews it at ~200°/s
   (route `0000001b`, 143.2-143.6 s and 257.3-257.6 s), while our command can move at 250-500°/s when unwinding an
   override or sprinting on a standstill re-engage. The model clamps at 176.7° and slews at 250°/s, tracking 0xCB while
   inactive. Mismatch = relay inactive while we command, or gain differs by > 0.10, or angle differs from the model by
   > 2° + 0.03 s × model rate. The comparison is skipped while `steeringPressed` and for 0.5 s after release (the MDPS
   follows the driver then, and both false trips on `0000001b` were inside or right after an override). 30 consecutive
   frames (0.3 s) raise `steerFaultTemporary` for 5 s ("Steering Assist Temporarily Unavailable", lateral dropped).
   Replayed against the logs: `0000001b` 0 trips and no mismatch streak ≥ 5 frames (the raw-command version tripped
   at 143.6 and 257.6 s); `00000018` trips at 109.0 s (substitution began 105.2 s, driver overriding until 107.6 s plus
   grace), 180.5 s (0.3 s after the second engage) and 195.7 s, then 222.1 and 259.4 s while the ADRV kept altering
   the relay with main cruise left on.
3. Override gain floor for `CANFD_FAST_OVERRIDE_HANDOFF` lowered to 0.10 at all speeds (stock: 0.10 at 4.5 mph rising to
   0.30 at 49 mph; on `00000017` the 0.18-0.28 floor still left the EPS fighting 400-600 unit overrides).

**Suppression experiments for later (each behind a flag, parked/low-speed first):**

- Send `LKA_RcgSta` 0 and keep `LKA_SysIndReq` 1 in our 0x110 while active; check the MDPS still follows the angle.
- Zero the byte 8/9 lane-quality fields of 0x362 in addition to byte 7.
- Compare which forwarded camera messages change at HDA arming to find the ADRV's lane-availability source.

**`steerTempUnavailableSilent`:** `MDPS_ADAS_AciFltSig_Lv2` = 4 for ~20 ms at crawl speed on `00000017` (84.7 s) and
`00000018` (163.0 s). Harmless so far; watch for it at speed.

## Handoff test (`0000001b--e709e280e9`, build cd5ba319ad)

The gate worked: `stockLateralActive` went true in the same 10 ms frame as `ACCMode` = 1 (156.72 s), MADS paused and our
0x110 went inactive 10 ms later, the alert text appeared after 200 ms, and lateral resumed 20 ms after the brake cancel.
**With our 0x110 inactive the ADRV never armed HDA** (`HDA_ICON` stayed 0, 0xCB stayed inactive), so nobody steered while
cruise was on; the alert now says "Steer manually". Two things were wrong and are fixed above: the watchdog tripped twice
on faithful-but-slewing relay behavior during overrides, and an LFA press while paused went through
`manualSteeringRequired` and switched MADS off, so lateral did not come back after cancel. Override gains with the 0.10
floor: -461 units at 10 mph reached 0.10 in 0.25 s, +400 at 20 mph in 0.70 s. Angle-offset learner: 0.89° → 0.39°
average, calibration stable (50 blocks). Traffic left no clean hands-off straight time for a lane-position number.

## HDA suppression experiments (opt-in; stock cruise + openpilot lateral)

Param `HyundaiLx3HdaSuppressionExperiment` (Vehicle settings → Hyundai → "LX3 HDA Suppression Experiment"; default Off).
`set_hyundai_hda_suppression_experiment` maps it onto `HyundaiFlagsSP` bits and into `carParamsSP.hdaSuppressionExperiment`,
which is logged once per route, so the value is the marker for what ran (the raw param is also in `initData.params`).

| Value | Name | What changes in our TX | Bypasses the cruise gate |
|---|---|---|---|
| 0 | Off | nothing; `stockLateralActive` pauses lateral while ACC is engaged | no |
| 1 | Exp A | `LKAS_ALT.LKA_RcgSta` 3 → 0 and `LKA_SysIndReq` 2 → 1 while active | yes |
| 2 | Exp B | `CAM_0x362` bytes 8 and 9 zeroed as well as the byte-7 lane fields | yes |
| 3 | Exp C | A and B | yes |

The ADRV relay watchdog is untouched by the experiments: if the ADRV substitutes its own 0xCB, lateral drops within
0.3 s (plus any override grace) with "Steering Assist Temporarily Unavailable".

**Why the changed bytes should not break normal lateral (ACC off):** the MDPS steers only to `LFA_ALT` (0xCB), which
carries the angle request, the torque-reduction gain and `ADAS_ActvACILvl2Sta` (mirrors our `LKAS_ANGLE_ACTIVE`); it has
no `LKA_RcgSta`/`LKA_SysIndReq` field. Those two are relayed into `LFA` (0x12A) for the cluster/gateway. `LKA_SysIndReq` 1
while active is already what every MADS-only drive sent (openpilot sets 2 only when PCM-enabled) and the MDPS followed.
`LKA_RcgSta` 0 while active has not been sent before; if the ADRV gates the relay on it, `ADAS_ActvACILvl2Sta` stays 1
and the watchdog trips within 0.3 s of engaging: lateral drops with an alert, which is the safe failure. `CAM_0x362` is a
camera→ADRV message the MDPS never sees; byte 7 has been zeroed on every drive so far, and bytes 8/9 carry the same
0x00-0x33 two-bit pattern, so blanking them can only change what the ADRV believes about lanes, with the same failure mode.

## Exp A result (`00000035--a701ae3a3f`, 2026-09-15): stock cruise + openpilot lateral works — **corrected below**

> **Correction (2026-09-20, from route `00000050`):** this section's conclusion was wrong. Both "clean" Exp A drives
> (`00000035`, `00000037`) were on roads the ADRV's navigation does not consider HDA-eligible, so nothing was being
> suppressed; Exp A was never tested where HDA would have armed. See "What actually triggers the HDA takeover" below.

`carParamsSP.hdaSuppressionExperiment` = 1. Two ACC-on windows (470.8-678.2 s and 696.9-718.7 s), openpilot active for
142 s of them, hands off 134 s. The ADRV kept relaying our 0x110 onto 0xCB the whole time: |angle diff| 0.22° mean /
2.4° max, |gain diff| 0.006, MDPS tracking us to 0.94°, 0xCB `ADAS_ActvACILvl2Sta` mirroring our active flag on every
transition, `HDA_ICON` never lit, watchdog silent (longest mismatch streak 5 frames), and both brake cancels left the
steering running. The relayed 0x12A carried `LKA_RcgSta` 0 / `LKA_SysIndReq` 1 all drive.

**Conclusion (superseded, kept for the record):** the ADRV arms HDA from what our 0x110 reports about LFA state (in Route B the fields flipped to
`LKA_RcgSta` 3 / `LKA_SysIndReq` 2 at the moment openpilot became PCM-enabled and HDA armed 100 ms later), not from
lane data: the 0x362 spoof was identical in both drives. Exp A changes both fields at once, so which one is the trigger
is not isolated; a SysIndReq-only variant would tell. Exp B and C are not needed for function. Plan: two more clean A
drives at 25-45 mph, then make A the default (Off stays selectable, the relay watchdog stays the backstop). Known cost
of `LKA_RcgSta` 0: the cluster's lane-line graphics and any ADRV lane-departure logic see "no lanes" while openpilot is
active; the MDPS is unaffected because 0xCB carries neither field.

## Standstill resume (0x10B) and cancel

Stock ACC needs a RES press to resume after a stop. openpilot's resume path sent nothing on `CANFD_ALT_BUTTONS` cars
(TODO in the controller). On the LX3 the press must be `WHEEL_BUTTONS_ALT` (0x10B) with byte 10 = 0x01, the 16-byte HKG
checksum and a counter continuing the car's +2 sequence. Implemented: `create_wheel_buttons_alt` sends six frames
(counter +2 … +12, a ~0.24 s press at the message's 25 Hz) on E-CAN when `cruiseControl.resume` is set; the panda TX list
for the alt-wheel-buttons configuration adds 0x10B and the tx hook passes it only when byte 10 is exactly 0x01 and
controls are allowed (SET, main, LFA and the unidentified 0x03 can never be injected). **Not yet driven.**

Cancel: openpilot cancels stock ACC on `CANFD_ALT_BUTTONS` cars with an `SCC_CONTROL` (0x1A0) `ACCMode` 4 frame, but
0x1A0 is not in the LKA-steer non-longitudinal TX list, so the panda blocks it: every cruise cancel on every route shows
`safetyTxBlocked` +1 (233.55 s on `0000001b`, 678.25 s on `00000035`, …). A button cancel would need the 0x10B cancel
code, which is still unidentified: byte 10 = 0x03 was seen 5× in Park with no cluster response and is gap or cancel.
Test to resolve it: in Drive with ACC engaged, press gap once, wait 5 s, press cancel once; `SCC_CONTROL.DISTANCE_SETTING`
/ CCNC `DISTANCE` will change on the gap press and `ACCMode` will go to 4 on cancel, and the byte-10 codes at those
instants settle both. The main button (0x08) is a known fallback that turns ACC off entirely.

## MDPS_ADAS_AciFltSig_Lv2 blips are engine auto start-stop restarts

On `00000035` the flag went to 4 for a single frame at 490.43 and 589.84 s, both at 0 mph inside ACC stop-and-go holds,
each producing an audible "Steering Assist Temporarily Unavailable". A bit scan of every E-CAN message finds the same
set of ECU status bits flipping at 481.5/490.7, 558.3/590.1 and 653.7/654.8 s (0x6A byte 11, 0x100 byte 7, 0x260 byte
26, 0x3E5 byte 11: none in the DBC), i.e. an engine stop a few seconds into each hold and a restart at its end, with
the MDPS blip 0.3 s before each restart's status change (crank). The cluster's `ALERTS_4` = 81 "engine stopped by auto
stop" never appears (that alert is HDP-specific). With no documented engine-state signal to gate on, the flag is now
debounced to 0.1 s for the LX3 (`carstate_ext.py`); the genuine 1.9 s fault at MDPS power-up still passes.
`MDPS_LkaFailSta` is not debounced.

## Route `00000037--c6c04f2038` (2026-09-16): resume verified, button codes complete, HDA suppression is now default

**Standstill resume works.** After a 22 s ACC hold behind a stopped lead, openpilot requested resume at 195.78 s, six
`WHEEL_BUTTONS_ALT` frames with byte 10 = 0x01 and counters 16…26 went out at 195.79 s (all six echoed, nothing blocked),
the ADRV cleared `CRUISE_STANDSTILL` at 195.89 s, the engine restarted and the car was rolling 2.5 s later with no
driver input. Second clean drive with HDA suppression: 183 s active under ACC, relay |angle diff| 0.09° / 0.17° mean per
window, gain diff ≤ 0.08, `HDA_ICON` never lit, watchdog silent, two automatic lane changes under ACC. The debounced
MDPS fault flag suppressed two start-stop blips (37.4 s before drive-off, 196.0 s at the resume restart).

**Complete `WHEEL_BUTTONS_ALT` (0x10B) byte-10 table:**

| Byte 10 | Bit | Button | Evidence |
|---|---|---|---|
| 0x01 | 80 | RES + | cluster set speed +1 per press; six spoofed frames resume the car |
| 0x02 | 81 | SET − | cluster set speed −1 per press |
| 0x03 | 80+81 | **gap** | `SCC_CONTROL.DISTANCE_SETTING` 2→1 and cluster `DISTANCE` 2→1 at 209.9 s |
| 0x04 | 82 | **speed knob pushed in** = Hyundai's `CANCEL`, which is pause/resume here | route `00000104`: pressed in standby, `ACCMode` 4→1 with `VSetDis` untouched. See below. |
| 0x08 | 83 | **cruise button, a toggle** | press while off: `MainMode_ACC` + `ACCMode` → 1 (engage); press while engaged: `MainMode_ACC` → 0 (ACC off entirely, 217.99 s) |
| 0x80 | 87 | LFA | the car's own `LFA_ICON` toggles after every pulse |

**Now default:** `HyundaiLx3HdaSuppressionExperiment` defaults to 1 ("LX3 HDA Suppression": On), Off (0) stays
selectable; values 2/3 (the removed B/C experiments) are treated as Off. The ADRV relay watchdog is unchanged.

**Cancel via the cruise button.** The `SCC_CONTROL` cancel frame was never in this configuration's panda TX list. openpilot
now sends six 0x10B frames with byte 10 = 0x08 instead, after the same 100 ms delay as the 0x1CF path so a driver's brake
cancel already in progress never triggers it. Because that button is a toggle, the panda passes 0x08 only while cruise
is currently engaged (`cruise_engaged_prev`) and controls are allowed, so a spoofed frame can only ever turn ACC off.
Effect in the car: an openpilot cancel turns ACC main off (the driver presses the cruise button once to re-engage),
which is exactly what the driver's own press does. openpilot requests a cancel whenever the car reports ACC engaged
while openpilot is not enabled (`cruiseControl.cancel = cruiseState.enabled and not enabled`): after a soft or
immediate disable while cruising (driver-monitoring escalation, the relay watchdog's steer fault, controls mismatch),
or when a no-entry (seatbelt, door, calibration, …) keeps openpilot from enabling at the moment ACC is engaged. **Not
yet driven.**

## What actually triggers the HDA takeover (`00000050--7fc69936d8`, 2026-09-19): navigation, not our LFA status

HDA suppression on (default). Seven ACC engagements on the Bay Ridge loop; three ran clean, the rest ended in the relay
watchdog's steer fault with the green (stock) wheel on the cluster. The difference is the road, not anything openpilot
sent:

- Within 0.11 s of every ACC engage the cluster message `LFAHDA_CLUSTER` (0x1E0, E-CAN, 20 Hz) either lit `HDA_ICON`
  (with `NAV_ICON` 2 or 4) or stayed dark. On the engagements where it lit, the ADRV took the steering the moment speed
  passed ~11 mph (first takeover at +14.8 s / 11.3 mph after a standstill engage): it substituted its own 0xCB, set
  `LKA_RcgSta` 3 in the relayed 0x12A and `LFA_ICON` 2, and the watchdog tripped. Route `00000018` had the same shape
  (icon at +0.1 s, takeover at +0.2-1.0 s because the car was already at 15-30 mph). On the engagements where it stayed
  dark it never took over, exactly like `00000035` and `00000037`.
- Our 0x110 was identical in both cases: `LKA_RcgSta` 0 / `LKA_SysIndReq` 1 (Exp A), same 0x362 spoof, same gain and
  angle. Exp A therefore has **no causal effect on HDA**: the ADRV arms it when its own navigation decides the road
  qualifies (`HDA_ICON` is that decision made visible), and takes over lateral above ~11 mph regardless of what we
  report. `00000035`/`00000037` were on non-eligible roads, which is why they looked like a success.
- **Stock LFA stayed alive after every handoff.** After the takeover the ADRV's own LFA kept steering the car through
  the ACC cancel and until shutdown (282.4-317 s), because our inactive 0x110 still reported `LKA_SysIndReq` 1. The
  stock camera sends 0 with LFA off and 1 only while the driver has LFA on (`00000008--c7bfd877d8`: 0 throughout, 1
  from 228.94 to 232.57 s with `LFA_ICON` 1; 1 during ACC-engaged in `00000050`), 2 active, 4 warning.

**Current mitigation (build after f7188a8305): the HDA-road gate.** `carstate_ext` reads `LFAHDA_CLUSTER.HDA_ICON`
(0x1E0 verified parse-safe: 16 bytes, 20 Hz, counter +1 on 6359/6359 frames, checksum valid on every frame). While
`cruiseState.enabled` and the icon is lit, `carStateSP.hdaRoadActive` goes true and MADS pauses lateral with the same
silent-pause handoff as the stock-cruise gate, under the alert "HDA road, stock lane centering / openpilot steering
paused" (`EventNameSP.hdaRoadLateral`, a no-entry while it lasts; an LFA press is refused with "openpilot Unavailable /
Cancel cruise to resume steering"). The yield happens at ACC engage, ~15 s before the ADRV would have taken over from a
standstill, so the handoff is at the ADRV's own choosing rather than a watchdog trip. Lateral resumes on its own when
ACC is canceled (icon goes dark). `stockLateralActive` (the Off-suppression gate) is unchanged and is now also false
while the HDA-road gate holds, so only one pause event is raised at a time. The relay watchdog stays armed as the
backstop for a takeover the icon does not announce.

**LFA-off fix (same build).** While openpilot lateral is inactive the LX3 now sends `LKA_SysIndReq` 0 in 0x110, the
value the stock camera sends with LFA off, so after any handoff the ADRV's LFA should drop out once ACC is canceled
instead of steering until shutdown. Active behavior is unchanged (Exp A still reports 0 / 1 while active).

**Next attempt at real suppression: Experiment D** (deferred). Report `LKA_SysIndReq` 0 ("LFA off") while openpilot
lateral is *active* too, with the HDA-road gate disabled for that test, to see whether the ADRV declines to arm HDA
when it believes LFA is switched off. Unknown risks: the ADRV may drop the 0xCB relay when LFA reads off, in which case
the MDPS stops steering and the watchdog trips immediately; parked test first.

## The stuck stock lane centering, and the fix (`0000005e--ef39be0c84`, 2026-09-24)

Long drive on the build above (HDA-road gate + `LKA_SysIndReq` 0 while inactive). The gate worked on all seven HDA
windows, but after the first one the car's own lane centering stayed on for the remaining twelve minutes and nothing the
driver pressed switched it off. 29 segments, 1724 s.

**What happened.** openpilot steered through stock cruise for 175 s with `LFA_ICON` = 0 (the car's own lane centering
off). At 977.5 s ACC re-engaged at 42 mph, `HDA_ICON` lit 0.11 s later, the gate yielded in the same 10 ms frame, and the
ADRV ramped its own 0xCB gain from 0.056 to 0.60 over two seconds and took the wheel. At 977.63 s `LFA_ICON` went 0 to 2:
**the ADRV switched the car's own lane centering on as part of arming HDA, and it never went off again** (45 transitions
after that, all between 1, 2 and 3; 533 s of it in the active state 2). From then on every openpilot re-arm met a relay
that was carrying the ADRV's own request, tripped the watchdog in 0.3 s, held for 5 s, released, and tripped again:
twelve trips, 61 s in fault, eleven full-screen takeover alerts. Twice (1025.9 s and 1164.6 s) openpilot's own 0x08
cancel turned the driver's ACC off 0.2 s after they pressed cruise. After the last ACC-off at 1556.5 s the ADRV kept
steering alone for 157 s until the car was parked, with openpilot off and transmitting nothing.

**Mechanism.** The LFA on/off state is owned by the ADRV and the only input that toggles it is
`LKAS_ALT.LFA_BUTTON` (0x110 bit 56) coming from the camera. Route `00000008--c7bfd877d8` proves the chain, because the
panda was still in elm327 there and the camera's 0x110 reached the ADRV: press on 0x10B, camera pulses LFA_BUTTON for
2-4 frames, `LFA_ICON` toggles ~0.16 s later, four presses four toggles. With openpilot driving, panda statically blocks
the camera's 0x110 (it is in the TX list with `check_relay`), and our own 0x110 always sent LFA_BUTTON = 0, so the LFA
button could not turn the car's lane centering on *or* off. That is also why it sat at 0 for the first sixteen minutes.
Nothing else we send is implicated: in the stuck window our 0x110 was identical to the camera's LFA-off baseline in
every status field (RcgSta 0, SysIndReq 0, ANGLE_ACTIVE 1, gain 0, all warnings 0), while the ADRV published its own
RcgSta 3 to the cluster. Our `LKA_SysIndReq` 0 change did take effect and is not read by the ADRV once it has taken
lateral.

**Fix (three parts, LX3-gated, no toggle).**

1. `sunnypilot/car/hyundai/stock_lfa.py`: pulse `LKAS_ALT.LFA_BUTTON` for three frames (30 ms, inside the camera's 2-4
   frame shape) whenever `LFA_ICON` is non-zero and openpilot wants the wheel, then wait 0.5 s (3x the ADRV's response
   time) and look again, up to three attempts before backing off for good. The intent signal is MADS enabled, not
   `latActive`, because it has to survive the relay fault; that is exactly when the press is needed. The HDA-road gate
   window is excluded on purpose: there the stock system is deliberately the one steering, and switching it off would
   leave nobody steering at speed.
2. `adrv_relay.py`: the 5 s hold now only runs down once the relay is idle (inactive, or active with gain at or below
   `IDLE_GAIN_TOL` = 0.05). Consequence, intended: if the ADRV never lets go, lateral stays out for the rest of the
   drive rather than re-arming into a fight it cannot win.
3. `carcontroller.py`: the 0x08 cancel is not sent while the relay watchdog fault is up. Canceling ACC does not return
   lateral, and it was taking the driver's own cruise away.

**Caveats.**

- **HDA armed while the car's lane centering was still off** (`LFA_ICON` 0 at 977.48 s, `HDA_ICON` 1 at 977.59 s, then
  `LFA_ICON` 2 at 977.63 s). So this fix gives the wheel back after a handoff; it does not by itself stop HDA from
  arming. Whether pulsing LFA off *during* an active HDA window also drops HDA is untested and cannot happen with the
  gate exclusion above; it needs a deliberate test before anyone relies on it.
- **The cancel change leaves stock ACC engaged** while the stock system steers. That is the honest state of the car: the
  driver's own cruise button still turns it off, and openpilot no longer fights them for it.
- The pulse is a spoofed button press on a message we already transmit, so no panda change was needed. It only toggles
  a driver-facing lane-centering feature.

**How to check it on a log.** Our 0x110 byte 7 bit 0 should pulse for three frames, `LFA_ICON` in 0x1E0 should go to 0
within ~0.2 s, 0xCB should drop to `ADAS_ActvACILvl2Sta` 1 with gain 0, and `steerFaultTemporary` should clear 5 s after
that with no second trip. If `LFA_ICON` stays non-zero after three pulses, the ADRV is not accepting the bit and the
next lever is the lane data in the 0x362 spoof.

## The LFA-off spoof verified, and the driver take-back (`0000007a--e0bfdd25dc`, 2026-09-26)

First drive with the spoof (commit 9acf3d481a). Segments 0-2 of 5 uploaded, covering everything below.

**The spoof works, and this is the first proof the ADRV accepts that bit from us.** Two HDA windows, both gated
cleanly. After the driver's brake cancel at 55.39 s: our first LFA_BUTTON pulse went out at 55.398 s, `LFA_ICON` moved
2 -> 3 exactly 0.16 s later (the same latency the camera gets), the icon reached 0 at 56.88 s, and openpilot had the
wheel with the relay tracking us to 0.10 deg mean / 0.60 deg worst and 0.001 mean gain error over the next 37 s. Zero
watchdog trips, zero takeover alerts, zero 0x10B cancels in the whole drive. Compare route `0000005e`, where the same
situation produced twelve trips, eleven full-screen alerts and a green wheel that survived to ignition-off. A second
pulse at 174.537 s was cut to a single frame when MADS dropped mid-pulse, and the ADRV honored even that.

**Two things the drive exposed, both now fixed:**

- The ADRV takes about a second to leave the active state and shows `LFA_ICON` = 3 while it does. The old 0.5 s
  re-check fired into that transition, so of the four pulses in that episode two were wasted and one toggled the
  feature back on (icon 0 at 56.57 s, back to 1 at 56.67 s, off again at 56.88 s). `RECHECK_FRAMES` is now 150 (1.5 s)
  and state 3 holds the state machine instead of triggering another pulse. One pulse should now do the job.
- The handback itself nearly tripped the watchdog. With the stock system switched off, its gain decayed 0.336 -> 0
  while ours ramped up from 0 at +0.004/frame, and the gain-only mismatch ran for 26 frames against the 30 frame
  threshold, a 40 ms margin. Gain-only mismatches with the angle still tracking now need
  `GAIN_ONLY_PERSIST_FRAMES` = 90 (0.9 s); a single frame of angle divergence puts the run back on 30. Real
  substitutions run for tens of seconds, so they still trip, 0.6 s later than before.

**Why the driver's own LFA press did nothing, and the take-back.** Six presses during the second HDA window
(157.1 to 172.5 s) changed nothing: the camera echoed each one with a four-frame LFA_BUTTON pulse ~0.2 s later, panda
blocked that message as it always has, our own 0x110 did not pulse because the HDA-gate exclusion suppressed it, and
`LFA_ICON` stayed at 2. So the press failed because of our own exclusion, not the block and not the ADRV ignoring it.
A driver LFA press inside an HDA window is now a request for the wheel back: it arms the same pulse sequence
(`driver_request` in `stock_lfa.py`), shows "Requesting stock LFA off / Taking back steering", and falls back to
"Stock lane centering will not switch off / Cancel cruise to resume steering" if three attempts do not clear the icon.
MADS still does not toggle on that press. Once the stock system lets go, `take_back` drops the HDA-road gate even
though `HDA_ICON` is still lit, otherwise nobody would be steering; the latch clears when the HDA window ends. We still
never press on our own inside an HDA window.

**Open question and the branch.** Whether the ADRV honors the bit *during* an HDA window is untested: both pulses it
honored on `0000007a` landed within 0.08 s of `HDA_ICON` going dark, so the window was already ending. The take-back is
the experiment.

- If it honors it, the driver has a real "take the wheel back" button on an HDA road, and the follow-up question is
  whether `HDA_ICON` also goes dark (the ADRV giving up the road) or stays lit with its lateral off. If the icon stays
  lit, watch for it re-arming its lane centering, which would show up as `LFA_ICON` returning to 2 and a fresh set of
  pulses.
- If it does not, the sanctioned channel only works at the edges of HDA windows, the alert will say so, and the next
  levers are the lane data in the 0x362 spoof (only byte 7 is zeroed today, the geometry the ADRV steers from is still
  passed through) and Experiment D (`LKA_SysIndReq` 0 while openpilot lateral is active), neither of which has been
  tried.

## The take-back verified, and the two options built on it (`00000087--9ebcb9bbdd`, 2026-09-29)

105 minute drive on the take-back build (commit ea3e952b53). Only segment 0's rlog had uploaded, so the route numbers
below come from qlogs: openpilot's own state at 10 Hz, no CAN. The CAN-level timings come from the fully uploaded
routes `0000007a`, `0000005e`, `00000018` and the parked passthrough route `00000008--c7bfd877d8`.

**The driver take-back works, four times out of four.** Six HDA windows, four ended with a driver LFA press and two
with cruise going off. Every press raised "Requesting stock LFA off"; the fallback alert never appeared, so the first
attempt cleared it each time.

| HDA armed | request | stock system released | openpilot steering | press to control |
|---|---|---|---|---|
| 823.03 | 827.79 | 828.00 | 828.01 | 0.22 s |
| 1064.93 | 1068.47 (button seen) | 1068.67 | 1068.66 | 0.19 s |
| 2457.37 | 2459.71 | 2459.82 | 2459.84 | 0.13 s |
| 2521.35 | 2522.47 | 2522.67 | 2522.69 | 0.22 s |

No watchdog trip followed any of them. The only full-screen takeover alert in the whole drive came after a cruise-off
handback where no button was pressed, and even that recovered once without a re-arm loop, so the hold latch works. Three
of the four take-backs left stock cruise engaged; after the first, openpilot steered for 163 s, the first 130 of them
with stock cruise still doing the pedals. The yield gate released 0.13-0.16 s after each request, which matches the
ADRV's acknowledge latency rather than the ~1.2 s it needs to switch its lane centering off from the actively-steering
state, so the likely mechanism is the ADRV dropping the whole HDA state on the press. The rlogs will settle that.

**The HDA-arm floor: 0.3 to 1.3 s.** From the three clean fresh armings, with the HDA icon lighting as zero:

| | 6 mph | 14 mph | 42 mph |
|---|---|---|---|
| car's lane centering switches on | 0.042 s | 0.052 s | 0.042 s |
| ADRV 0xCB gain > 0.05 | 0.25 s | 0.07 s | 0.02 s |
| > 0.10 | 0.42 s | 0.18 s | 0.11 s |
| > 0.20 | 0.60 s | 0.48 s | 0.29 s |
| > 0.40 | none in 3 s | 2.13 s | 0.82 s |

Shortest press-to-icon latency anywhere is 0.152 s (parked passthrough); our own pulses got 0.181 and 0.185 s. Off from
standby takes 0.17 s, off from actively steering takes ~1.18 s through the transition state. So the earliest an
automatic pulse can land is ~0.11 s after the icon (0.05 for the car to switch its lane centering on, 0.06 to confirm
the icon over two 20 Hz messages), acknowledged at ~0.29 s, by which time the car's gain is 0.05-0.20. If the press
collapses the HDA state the floor is about 0.3 s; if it goes the slow route it is about 1.3 s with the gain peaking
0.3-0.45. It cannot be zero, and it is not the 1-2 s a full handoff takes. One more piece of evidence that the press is
what makes the ADRV let go: with a pulse its gain reached zero 0.59 s and 0.89 s after a cancel, against 1.60 s in the
best case and never in three others without one.

**Feature: auto-suppress HDA** (`HyundaiLx3AutoSuppressHda`, "LX3 Auto-suppress HDA", default off). Pulses the car's
lane centering off as soon as the ADAS ECU arms HDA, using the same state machine, latch and caps as the driver
take-back: 3-frame pulse, 1.5 s re-check, three attempts, then it backs off. Alerts: "Suppressing stock lane centering /
Taking back steering" while it works, "Stock HDA active / Cancel cruise to override" if it runs out of attempts. The
driver take-back works whether this is on or off. Expect the 0.3-1.3 s nudge above at every HDA arm.

**Feature: separate engage** (`HyundaiLx3SeparateEngage`, "LX3 Separate cruise / lateral engage", default off).
"Cruise engages both; LFA engages lateral only":

| action | cruise | openpilot lateral |
|---|---|---|
| LFA button, lateral off | untouched | on |
| LFA button, lateral on | untouched | off |
| cruise-main on | on | on |
| cruise-main off | off | stays on |

So each button switches off only what it switched on, and lateral outlives a cruise cancel. This removes the coupling
that caused the churn on route `0000005e`, where every cruise-main press toggled MADS with it and the driver had to
re-arm after each one; there the stock-cruise handoff was not yet clean, and now it is. The option takes precedence over
the general `MadsMainCruiseAllowed` setting for the engage half, so its description holds whatever that is set to. The
LFA button already worked with cruise main off on every Hyundai CAN-FD car (`allow_always`).

**The three hard rules in `stock_lfa.py`**, all from the logs:

1. Never pulse while `LFA_ICON` reads off, and confirm it over two 20 Hz messages first. The button is a toggle, so a
   pulse there switches the car's lane centering **on**.
2. Never pulse on our own inside an HDA window unless auto-suppress is on. There we have deliberately handed the stock
   system the wheel, and switching it off would leave nobody steering. A driver press is the exception, since they are
   asking for the wheel back.
3. Wait out `LFA_ICON` = 3. The ADRV sits there for about a second on its way out and a pulse only toggles it back on
   (route `0000007a`: of four pulses, two wasted and one re-armed the feature).

## Both options on, 49 minutes (`0000009b--ff814efa26`, 2026-10-03)

Auto-suppress and separate engage both on. All 50 segments uploaded. Driver reported it felt seamless through HDA
roads with no felt handoff.

**Auto-suppress fired once and that was enough.** One HDA arming in the whole drive, at 1242.69 s at 71 mph:

| after the HDA icon | event |
|---|---|
| 0.000 s | icon lights, the yield gate arms, our lateral goes inactive at 0.023 s |
| 0.055 s | the ADRV switches its own lane centering on |
| 0.112 s | our three-frame LFA_BUTTON pulse |
| 0.226 s | acknowledged, LFA_ICON leaves the active state |
| 0.260 s | **HDA_ICON goes dark: the ADRV dropped the whole HDA state** |
| 0.276 s | openpilot commanding again |
| 1.31 s | LFA_ICON reaches 0 |

The ADRV's own steering authority peaked at 0.056 of full and openpilot was out of command for about 0.18 s. That
settles the question left open on route `00000087`: the press collapses HDA itself, not just the lane centering. The
car's lane centering then stayed off for the remaining 28 minutes, including 9 more minutes of cruise on the same
highway, and HDA never armed again. One pulse per drive, not per arming. Zero watchdog trips in 49 minutes.

**Still to confirm about auto-suppress.** The 0.3 to 1.3 s arming-latency range is bounded at the fast end by this
single sample; the slow end is still only the arithmetic (0.05 s for the icon, 0.06 s to confirm it, 0.15-0.18 s to
acknowledge, plus up to 1 s if the ADRV takes its slow route out of the active state). And the "Suppressing stock lane
centering" alert never rendered on this drive, because the whole event lasted 260 ms; the event fired but the screen
stayed blank. The alert text is unverified until a slower arming shows up, which is also when the upper end of the
latency range gets measured.

**Fixed after this drive: the yield gate fluttered at the arm.** The ADRV lights HDA_ICON about 0.05 s before it
switches its lane centering on, and the take-back latch released the gate in that gap, so `hdaRoadActive` went on, off
and on again inside 60 ms and lateral paused, resumed and paused again. Harmless, nothing felt, but untidy. The latch
now requires LFA_ICON to have been seen on during the request before it can release (`icon_was_on` in
`stock_lfa.py`), with a 0.5 s fallback so that an HDA window where the icon never comes on at all still releases the
gate rather than leaving nobody steering.

**Separate engage: two of four paths exercised.** Lane-assist-only engage worked at 11.4 s with cruise unavailable, and
a brake cancel left lateral engaged at both 1206.6 s and 1781.8 s. Cruise-main engaging lateral, and a lane-assist
press switching lateral off while cruise stays on, were not exercised: the driver pressed the button once at the start
and MADS stayed enabled for all 49 minutes.

## Three car-side behaviors, documented rather than fixed

**"Consider taking a break" is the camera's, on a bus we cannot reach.** Six instances, each exactly 4.0 s, at 5.7,
10.4, 15.1, 16.5, 21.8 and 23.0 minutes. The warning is `DAW_WrnMsgSta` = 1 ("Rest Recommend Warning") inside
`FR_CMR_01_10ms` (0x11A, 16 bytes, 100 Hz) sent by the front camera to the cluster. The same message carries
`DAW_SysSta`, the camera's own attention level, and `DAW_TimeRstReq`, which asks the cluster to reset its "last break
time". It is not a cruise timer: the level started at 5, decayed to 1 over the first five minutes, fired each warning
while sitting at 1 with gaps of 282, 283, 86, 320 and 67 s, then recovered to 5 by 39 minutes once the driving became
slower and more varied, after which no warnings appeared. The reset request never fired once.

There is no software suppression path. 0x11A appeared 294144 times on E-CAN and never once on the camera bus, so the
camera reaches the cluster on a pair the panda does not sit between: we cannot block it, and injecting a competing copy
would leave the camera's own 100 Hz frames in place with conflicting counters. The fix is in the car: `DAW_OptUsmSta`
reads 2 ("System On"), so switching Driver Attention Warning off in the car's own settings menu stops the camera
requesting the popup.

**RES after a brake cancel engages at current speed, not the stored speed.** At the cancel the stored speed was 77 mph.
Thirty-six seconds later a RES+ tap re-engaged at 73 mph, which is the car's speed at that moment (71.4 by wheel speed,
about 73 on the cluster). `VSetDis` displayed 77 throughout the standby and the car overwrote it on re-engage, so from
the canceled state (`ACCMode` 4) a RES+ press behaves like a fresh engage rather than a resume. This is not an
openpilot issue: across the whole drive we transmitted only 0x110 (288862 frames) and 0x362 (57773), zero button frames
and no cruise message of any kind, and the panda blocked nothing. For reference, a short RES+ tap while engaged is
+1 mph and holding it ramps in 5 mph steps. A "resume to the remembered speed" feature would mean openpilot spoofing
RES+ taps to climb back, which is openpilot changing the set speed on its own; **deferred**, and if it is ever built it
belongs behind its own toggle.

**The left bias is real, and it was still converging.** Over 27781 samples of straight, hands-off, confident-lane
driving at 60-80 mph (about 23 minutes), the car sat 0.17 m left of the lane center the model itself reports, 77 % of
samples more than 5 cm left against 12 % right, worst 1 % at 0.58 m, in a lane the model measured at 3.30 m wide, while
openpilot held 0.43 deg of right steering. The sign convention was re-verified rather than assumed: steering angle
against the model's yaw rate correlates at -0.93. It improved through the drive, 0.229 then 0.163 then 0.131 m by
ten-minute block, while the learned steering-angle offset climbed from 0.308 to 0.453 deg, and that value persists
between drives. Calibration was settled at 100 % with 0.95 deg of camera yaw, inside range but the next lever if the
bias plateaus above about 0.1 m.

## Current behavior, 2026-10-04: no LX3 toggles

A week of driving on all road types with both options on. They are now the only behavior, matching how openpilot works
on any other supported HDA2 car, and all three LX3 settings entries are gone. **This section supersedes the toggle
descriptions in the sections above.**

| behavior | how it works now |
|---|---|
| HDA arming | openpilot pulses the car's lane centering off as soon as the ADAS ECU flags an HDA road. No toggle. |
| driver LFA press during a yield | still a take-back request, which is also the way back if the automatic pulse ever fails |
| stuck icon | three attempts then back off, with "Stock HDA active / Cancel cruise to override" |
| relay watchdog | unchanged, still the backstop |
| cruise-main on | engages cruise and lateral together, governed by the general MADS main-cruise setting like any other car |
| cruise-main off | turns cruise **and lateral** off (changed 2026-11-29, see the `0000020f` section at the end) |
| LFA button | engages and disengages lateral, never touches cruise |
| brake cancel | leaves lateral engaged, which was already true before any of this |
| LFA status masking | fixed on: `LKA_RcgSta` 0 and `LKA_SysIndReq` 1 while active, gated on the platform flag |
| blanket stock-cruise gate | **removed.** openpilot steers through stock cruise and only yields inside an HDA window |

What that means in code: `HyundaiFlagsSP.CANFD_HDA_EXP_LFA_STATUS` and `CANFD_AUTO_SUPPRESS_HDA` are gone, both gated
on `CANFD_ADRV_LATERAL_TAKEOVER` instead; the params `HyundaiLx3HdaSuppressionExperiment`, `HyundaiLx3AutoSuppressHda`
and `HyundaiLx3SeparateEngage` are gone along with their settings entries and the two helper functions that read them;
`carStateSP.stockLateralActive` is never set on this platform any more, so its event and alert are unreachable here
(the field stays in the schema and the MADS handling stays generic, in case another platform ever needs it);
`carParamsSP.hdaSuppressionExperiment` is no longer written.

Two judgment calls worth recording. The LFA-status masking was kept as fixed behavior rather than dropped, even though
route `00000050` proved it has no causal effect on HDA arming, because it is what the week of driving used and dropping
it would change what we report to the ADAS ECU in an untested direction; the known cost is that the cluster shows no
lane graphics while openpilot is active, and it can be removed later in its own change. And the cruise-main *engage*
side was left to the general MADS setting rather than forced on, since "engages both" is the normal behavior and
overriding a general setting from a platform flag would be a surprise; with that setting at its default the observable
result is identical to the old toggle being on.

Still open from route `0000009b`: the arming-latency range is bounded at the fast end by one sample, and the
"Suppressing stock lane centering" alert has never rendered because the one arming lasted 260 ms.

## The speed knob is the resume button (`00000104--913beabf14`, 2026-10-20)

Byte 10 of 0x10B carries the same codes as `CRUISE_BUTTONS` does on other Hyundais, and 0x04 is the one we had never
seen: the speed knob pushed in. Upstream already documents that value as `Buttons.CANCEL` with the note "on newer
models, this is a pause/resume button", which is exactly how it behaves here.

**It resumes at the stored set speed**, unlike RES+. Same drive, same cancel:

| trigger | set speed before | after | engaged at |
|---|---|---|---|
| RES+ (0x01) at 84.61 s | 30 | **20** | 17.2 mph, the current speed |
| knob (0x04) at 89.74 s | 30 | **30** | 19.3 mph, the stored speed kept |
| knob (0x04) at 106.82 s | 30 | **30** | 9.8 mph, the stored speed kept |

So the knob is the better way back after a brake cancel, and the "RES engages at current speed" behavior documented
above is specific to RES+.

**It used to leave openpilot behind.** Because the code was not decoded, both knob resumes left openpilot in
lateral-only (the light blue border) while the car cruised normally. Two independent guards did it, and both had to be
fixed together:

- `carstate.py` sets `blockPcmEnable = not recent_button_interaction()`, and that helper only counts a decoded RES,
  SET, CANCEL or main press. With the knob undecoded the deque stayed at NONE, so `pcmEnable` never fired on the
  rising edge of `cruiseState.enabled`. The CAN decode of the cruise state itself was always correct: `enabled` went
  true, `available` was true, `speed` read 30.
- the panda's `hyundai_common_cruise_state_check` has the same gate on `hyundai_last_button_interaction`, so
  `controls_allowed` stayed false while `controls_allowed_lateral` stayed true. Fixing only the openpilot side would
  have enabled openpilot against a panda that still withheld controls, and `mismatch_counter` raises
  `controlsMismatch`, an immediate disable, after 2 s.

The consequence was worse than the border color. openpilot read the car as cruising while not enabled, raised
`cruiseMismatch` 6.1 s later, and requested a cancel for the whole window: six 0x10B frames every 0.25 s from 90.12 s
onward, 312 of them blocked by the panda between 90.1 s and 115.3 s. The only reason the driver's cruise survived is
that the panda's cancel gate requires `controls_allowed`, which was false for the same reason. That gate was verified
unchanged since it was added, and it still refuses every 0x10B frame whose byte 10 is not exactly 0x01, or 0x08 with
cruise engaged, and only ever while controls are allowed.

**Fix:** `CANCEL_BTN` at bit 82 in the DBC, decoded to `Buttons.CANCEL` in `carstate.py`, and `HYUNDAI_BTN_CANCEL` from
bit 82 in the panda's 0x10B branch behind the existing alt-wheel-buttons flag. `ENABLE_BUTTONS` already contains
CANCEL, and `allow_button_cancel` is False for Hyundai, so the press clears the enable block without ever raising
`buttonCancel`. The code stays untransmittable by design, since the panda treats it as proof of a user press; there is
a test for that.

## Cruise-main off drops lateral; HDA arms per ACC session (`0000020f--b70c2d26da`, 2026-11-27)

First long drive on sunnypilot `8e4d4e1478` / opendbc `0fe68654`: 167 minutes, 75 miles, all 167 rlogs. **This section
supersedes the "cruise-main off leaves lateral engaged" rows above and the "one pulse per drive" conclusion from
route `0000009b`.**

**Cruise-main off was never safe to keep lateral through.** openpilot's MADS kept lateral engaged on this platform,
but the panda exits lateral on every falling edge of ACC main (`MADS_DISENGAGE_REASON_ACC_MAIN_OFF` in
`safety/sunnypilot/mads.h`, unconditional). The path had not been driven before; on this route it happened on 5 of 5
main-off presses:

| main off | speed | 0x110 frames blocked | first alert | after |
|---|---|---|---|---|
| 2307.37 s | 52 mph | 84 | relay watchdog fault at +0.90 s | 5 s fault latch |
| 2315.83 s | 52 mph | 85 | watchdog at +0.88 s | `controlsMismatchLateral` at +2.07 s |
| 2601.96 s | 12 mph | 85 | watchdog at +0.91 s | driver switched lateral off |
| 2735.80 s | 5 mph | 84 | watchdog at +0.90 s | `controlsMismatchLateral` at +2.12 s |
| 6503.15 s | 58 mph, in a curve | 208 | none until `controlsMismatchLateral` at +2.15 s | wheel unwound -11.9 to -1.7 deg in 0.2 s, driver caught it at 775 torque units |

In the last one the driver's own torque put the watchdog in its override grace, so nothing alerted for 2 s.
**Fix (sunnypilot):** the platform exception in `mads.py` is removed, so cruise-main off raises `lkasDisable` like on
every other car and both sides drop lateral together. The LFA button still toggles lateral without touching cruise,
and a brake cancel still leaves lateral engaged. openpilot's own cancel is a spoofed 0x08, i.e. a main-off, so a
cancel that the panda passes now also drops lateral cleanly instead of producing the same mismatch.

**HDA arms once per ACC session, not once per drive.** The ADRV lit `HDA_ICON` within 0.1 s of 10 of the 14 ACC
engagements (the other four were on roads it does not flag) and never again inside a session, the longest being 22
minutes. Auto-suppress pulsed 0.09-0.11 s after the icon and the icon was dark at 0.24-0.26 s, 9 of 9 with MADS
enabled. The tenth (2318.01 s) came 0.1 s after a mismatch had disabled MADS: no pulse, and the stock lane centering
steered for 4.25 s at up to 0.35 gain until the driver's LFA press took it back. From 3217 s on `LFA_ICON` only reached
state 1 before the pulse and cleared in 0.3 s rather than 1.3 s; the pulse worked there too.

**Knob resume verified, 4 of 4** (3262.18, 4263.45, 6288.25, 8169.73 s): stored set speed kept (25, 75, 75, 70),
openpilot enabled on the frame `cruiseState.enabled` rose, panda `controls_allowed` 0.01-0.07 s later, no
`cruiseMismatch`, no cancel frames.

**Panda blocks, by rejected echo (src 192 + bus):** 564 x 0x110 (546 from the five main-off presses, 18 at the
safety-mode switch and shutdown), 60 x 0x10B (ten cancel bursts at 2313.4-2315.8 s while `controls_allowed` was
false), 4 x 0x362 at startup and shutdown. None from the knob.

Still open from this drive: the relay watchdog's 5 s latch refuses every press inside it; ACC engaging on the main
press while that latch is up leaves the car cruising without openpilot; auto-suppress does not fire when HDA arms
while MADS is disabled.

## Override retune after `0000020f` (2026-11-29)

Driver report: openpilot gives up too easily with a light hand on the wheel in curves, and feels like it could take
sharper curves. Both are the torque-reduction curve, not the angle limits. On route `0000020f` (110 lateral-active
minutes above 11 mph):

| lateral acceleration | time | driver torque p50 / p90 | `steeringPressed` | gain below 0.3 |
|---|---|---|---|---|
| 0-0.5 m/s^2 | 5321 s | 39 / 100 | 5.8 % | 4.7 % |
| 0.5-1.0 | 670 s | 43 / 317 | 16.6 % | 15.5 % |
| 1.0-1.5 | 317 s | 70 / 480 | 33.7 % | 32.5 % |
| 1.5-2.0 | 182 s | 141 / 551 | 48.3 % | 47.3 % |
| above 2.0 | 122 s | 543 / 711 | 76.9 % | 75.0 % |

So in the curves that matter the first fast-handoff tune had openpilot at its 10 % floor most of the time and the
driver steering alone. The angle limits were not in play: the command was within 2 % of the lateral-acceleration
limit 0.6 % of the time, the desired path asked for more than the limit for 0.4 s in the whole drive, and the rate
limit was above 95 % used for 3.1 s (p99 usage 31-58 % by speed band).

**Changed (LX3 only, both behind `CANFD_FAST_OVERRIDE_HANDOFF`):**

| | before | after | stock (other angle cars) |
|---|---|---|---|
| `STEER_THRESHOLD` (`steeringPressed`) | 175 | **200** | 175 |
| bp3, where the gain leaves the shelf (4.5 / 25+ mph) | 180 / 200 | **175 / 225** (never above stock) | 175 / 275 |
| bp4, where it reaches the floor (4.5 / 49+ mph) | 240 / 360 | **290 / 420** | 400 / 700 |
| floor, shelf, ceiling, ramp rates | 0.10, 0.45-0.60, 0.85, -0.014 / +0.004 per frame | unchanged | floor 0.10-0.30 |

Gain at 65 mph, before to after (stock): 225 units 0.52 to 0.60 (0.60); 250: 0.44 to 0.54 (0.60); 300: 0.29 to 0.41
(0.58); 350: 0.13 to 0.28 (0.55); 400: 0.10 to 0.15 (0.51); 450 and up: 0.10 (0.48). To walk it back, restore bp3
180/200 and bp4 240/360 in `compute_torque_reduction_gain` and drop the LX3 line under `STEER_THRESHOLD` in
`values.py`.

**Not changed: the angle limits.** `MAX_LATERAL_ACCEL` is already ISO 11270's 3.0 m/s^2 plus the 0.59 m/s^2
road-bank tolerance, the same constant in `car/lateral.py` and the panda's `safety/lateral.h` for every angle-steering
car, so there is no headroom to give. `MAX_LATERAL_JERK` is 3.0 (+0.59) against ISO's 5.0, but it is that same shared
panda constant and this drive never needed it. `MAX_ANGLE_RATE` (5 deg/frame) only binds below 10 mph and
`STEER_ANGLE_MAX` (360) never binds.

## Port onto upstream's restructured angle steering (merge of `hkg-angle-steering-2025`, 2026-11-29)

Upstream moved on by 304 commits since this branch forked (2026-08-25) and restructured how Hyundai angle steering is
described and how the panda safety code is laid out. The LX3 work was ported onto the new layout, not just merged:

| | before | now |
|---|---|---|
| angle steering | platform flag `HyundaiFlags.CANFD_ANGLE_STEERING`, panda param 1024 | membership in `ANGLE_STEERING_MODEL_BY_CAR` sets `HyundaiFlagsSP.CANFD_ANGLE_STEERING` and panda SP param 128 |
| angle model id (LX3 = 11) | SP safety param bits 4-7 | bits 11-14 |
| `HyundaiFlagsSP.CANFD_ADRV_LATERAL_TAKEOVER` | `2 ** 11` | `2 ** 12` (upstream took 11 for `CCNC`) |
| LX3 panda params | 1200 / SP 946 | 176 / SP 23424 (128 angle, 256 half-rate counters, 512 wheel buttons, model 11 << 11) |
| `CarSpecs` | `mass=` | no mass (upstream removed it; the panda's per-model slip factor is unchanged) |
| safety state | file-scope statics | `safety_setup.hyundai_canfd_alt_wheel_buttons` in `SafetySetup` |
| `CanMsgCheck.counter_step` | `uint8_t` | 8-bit bit-field, same meaning (0 = step of 1) |

Three things that are new behavior rather than relocation:

- upstream now detects the LX3 as a ccNC car (0x161 and 0x162 are on its bus). For ccNC cars with LKA steering and
  alt buttons upstream sends cancel and resume on `CRUISE_BUTTONS_ALT` (0x1AA). That path is switched off for the LX3
  (`ccnc_lka_alt_buttons` excludes `CANFD_ALT_WHEEL_BUTTONS`): those fields are dead on this car and 0x1AA is not in
  its panda TX list. Cancel and resume stay on 0x10B.
- the panda's LX3 RX and TX selection was restructured so every branch is reachable (upstream requires 100 % branch
  coverage). The half-rate-only configuration (no wheel-button flag, never used on a car) now gets upstream's normal
  alt-buttons TX list; the full LX3 configuration is unchanged: 0x110, 0x362, 0x1CF and 0x10B, never 0x1AA.
- the 16-byte checksum XOR in `hyundai_common_canfd_compute_checksum` is its own `if`, for MISRA 15.7.

Verified by replaying route `0000020f` through the code before and after the merge: 20 segments through the car
interface gave identical `carState` (112,589 frames) and identical CAN output (117,771 control frames); 25 segments
through the panda safety code gave identical verdicts on 176,769 transmitted frames and identical `controls_allowed`
and lateral transitions. Safety tests pass with 100 % line and branch coverage, MISRA clean. Not road-tested.
