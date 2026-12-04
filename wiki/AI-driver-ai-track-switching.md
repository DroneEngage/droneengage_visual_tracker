# AI Track, AI Driver and manual track — state matrix and review (DE-0280)

## 1. Purpose

This document describes which controls steer the de_tracker lock. It maps
every control combination to the result. It names the code that makes each
state. It lists the gaps and gives one recommendation.

## 2. The real controls

The operator sees three controls: the tracker button, the AI Driver icon and
the eye icon. The code has five independent state sources:

1. **Eye (AI Track)** — de_perceive detects or pauses. It sends obs (6546)
   and the 1077 status. The control is `perceive.configure {classes}` or
   `perceive.restore`. An empty classes array pauses the report. The thermal
   governor can also hold detection (DE-0278).
2. **Tracker arm** — `m_tracker_status` is not STOPPED. Action 4
   (TRACKING_ENABLE) arms it. Actions 3 (PAUSE) and 2 (STOP) stop it. The
   webclient tracker button sends only ENABLE and PAUSE.
3. **Lock** — `m_lock` in `lock_on.hpp`. Values: `none`, `trk:N`,
   `class:<label>`. ENABLE arms `class:*`. `visual_tracker.lock` sets a
   trk or a class. `visual_tracker.unlock`, STOP and every manual rect
   clear it. PAUSE keeps it.
4. **AI Driver** — `m_ai_priority`. Actions 6/7 or the config key
   `ai_priority` set it. The code reads it in one place only: it becomes
   `drift_correction` inside the lock (`tracker_main.cpp` `currentLockConfig`).
5. **Manual rect** — TRACKING_POINT (a=0), TRACKING_REGION (a=1) or
   `visual_tracker.track`. `startTrackingRect` calls `unlock()` first,
   then seeds the pixel tracker.

## 3. Code map

| Item | File | Place |
|---|---|---|
| Action routing | `tracker_andruav_message_parser.cpp` | switch on `cmd.a`, lines 19–107 |
| Arm + `lockClass("")` | `tracker_main.cpp` | `enableTracking()`, line 614 |
| Manual rect | `tracker_main.cpp` | `startTrackingRect()`, line 580 |
| AI seed | `tracker_main.cpp` | `seedTracker()`, line 604 |
| Lock rules | `lock_on.hpp` | `onObservations()`, line 122 |
| AI Driver → drift_correction | `tracker_main.cpp` | `currentLockConfig()`, line 916 |
| AI Driver toggle (a=6/7) | `tracker_andruav_message_parser.cpp` | lines 99–106 |
| 1044 emit (a=status, c=ai_priority) | `tracker_facade.cpp` | `sendTrackingTargetStatus()`, line 46 |
| 1077 emit | `perceive_facade.cpp` (yolo repo) | `sendTrackingTargetStatus()` |
| Eye control | `perceive_main.cpp` (yolo repo) | `applyPerceiveOverride()`, `setDetectingLocked()`, `onEventCommand()`, `onCapabilityInvoke()` |
| Tracker + AI Driver buttons | `jsc_ctrl_tracker_button.jsx` | `fn_trackerOnOff`, `fn_tracking_ai_driverOnOff` |
| Eye + class list | `jsc_ctrl_tracker_ai_list.jsx` | `fn_trackerAIOnOff`, `fn_perceiveSend` |
| GCS status model | `js_andruavUnit.js` | `C_Tracker.fn_updateTrackerStatus` (1044), `C_TRACKER_AI.fn_updateTrackerStatus` (1077) |

## 4. Re-seed rules of the lock

`lock_on.hpp` `onObservations` returns a seed when one condition is true:

- the lock has no seed yet;
- the locked track was absent and came back;
- the pixel tracker does not hold the target and
  `reseed_cooldown_frames` passed;
- `drift_correction` is on and the pixel centre is more than
  `drift_distance` of the image diagonal from the locked box centre.

`m_lock.mode == NONE` returns false at once, before any other check. No
lock means no AI steer, whatever the other switches do.

## 5. State matrix

Rows 1–8 assume the tracker is armed (status ENABLED, DETECTED or LOST).
Row 9 covers STOPPED.

| # | Eye | AI Driver | Manual rect | Lock after the input | Result |
|---|---|---|---|---|---|
| 1 | off | off | no | `class:*` (ENABLE arms it) | Waits for obs that never come. No track, no error. Dead end. |
| 2 | off | off | yes | `none` | Manual pixel track. The intended manual mode. |
| 3 | off | on | no | `class:*` | Same as 1. AI Driver adds nothing without obs. Dead end. |
| 4 | off | on | yes | `none` | Same as 2. AI Driver has no effect on a manual track. The 1044 `c` flag and the green icon still show on. Dead flag. |
| 5 | on | off | no | `class:*` | AI seeds the first confirmed track. Re-seed on loss or cooldown only. No drift correction. |
| 6 | on | off | yes | `none` | Manual track. The eye sees but never steers. Dead end. |
| 7 | on | on | no | `class:*` | Full AI steer: seed, re-seed on loss, drift correction. The intended AI mode. |
| 8 | on | on | yes | `none` | Same as 6. Eye and driver look on. No AI behaviour. Dead end. |
| 9 | any | any | any | kept or `class:*` | STOPPED. `startTrackingRect`, `seedTracker` and `onObservations` return at once. Every input is a no-op. |

Sequence rules the matrix does not show:

- ENABLE while a manual track runs: `lockClass("")` re-arms the lock. The
  next obs frame can re-seed and take the track over. The manual track is
  lost with no notice.
- A manual rect while an AI lock steers: `unlock()` kills the lock. AI
  steer does not come back alone. The operator must press ENABLE again,
  or a mission must send `lock`.
- PAUSE reports STOPPED but keeps the lock record. STOP clears it. The
  webclient never sends STOP. A pause-enable cycle replaces a `trk:N`
  lock with `class:*`.
- PAUSE keeps the frame thread alive in pass-through: frames still go to
  the output device, the track block is skipped. ENABLE does not resume
  the old track; the tracker waits for obs or a new rect.
- A thermal hold keeps the eye on but stops obs (DE-0278). The result
  equals eye off. The webclient greys the eye icon.

## 6. Gaps

**G1. The name "AI Driver" lies.** It is drift correction inside a held
lock. Alone it does nothing: `lock_on.hpp:124` returns before the drift
check. The 1044 `c` flag says "ai driven" while nothing AI-related runs.
The name is a leftover of commit dfb3451, where AI could take over a
drifting manual track. Commit 82d2b54 removed that path: a manual rect
now clears the lock. The old meaning is gone; the button and the flag
stayed.

**G2. TRACKING_ENABLE arms an AI lock with no operator sign.**
`lockClass("")` at `tracker_main.cpp:620` takes the first confirmed
track of any class. There is no "manual only" arm.

**G3. A manual rect disarms AI with no way back in the UI.** `unlock()`
drops the lock record. No GCS button re-arms only the lock. A toggle of
the tracker button sends PAUSE then ENABLE; that also kills the pixel
session.

**G4. PAUSE and STOP differ with no sign in the UI.** PAUSE keeps the
lock record; STOP clears it. A pause-enable cycle silently changes a
`trk:N` lock to `class:*`.

**G5. The state surface is split three ways.** The eye state comes on
1077. The arm and the `ai_priority` flag come on 1044. The lock itself
lives only in the de.cap state `visual_tracker.lock`. No GCS gadget
shows it. The operator cannot tell rows 1, 3, 5, 6, 7 and 8 apart.

**G6. `visual_tracker.start` and `visual_tracker.stop` are dead against
de_perceive_generic.** They forward 1076. The generic perceive receives
only Sync_EventFire and CAPABILITY_INVOKE (MP-0215 removed the 1076
path). `requestAIClassList` sends 1076 a=CLASS_LIST every 5 s forever.
`m_ai_class_names` stays empty, so `start {class}` refuses with "AI
class list not known yet" and `stop {}` returns `{stopped: true}` and
does nothing. The two actions still work against the legacy
droneengage_yolo_ai module.

**G7. Dead argument.** `startTrackingRect` takes `is_ai_driven` and
drops it (`(void)` at `tracker_main.cpp:586`). The parser passes
`getAiPriority()` at lines 49 and 81; the capability path passes it at
line 1177. `m_is_ai_driven_reinit` now only suppresses a "tracking off"
log line (`tracker.cpp:1007`); only `seedTracker` sets it.

**G8. Dead code.** `shouldContinueTracking()`
(`tracker_main.cpp:865`) has no caller.

## 7. Recommendation

Keep the two buttons: they control different modules. The eye talks to
de_perceive; the tracker and AI Driver buttons talk to de_tracker. Fix
the semantics and the surface:

- **R1. Make AI Driver mean "AI steers".** a=6: arm the tracker when
  stopped, and arm the lock when none is held (the `lockClass("")` that
  ENABLE does today). a=7: `unlock()` and keep the pixel session. Then a
  dead end is not reachable: driver on means a lock exists; eye on plus
  driver on means AI steers; eye on plus driver off means see only.
- **R2. Make TRACKING_ENABLE a manual arm only** — remove the
  `lockClass("")`. "Enable tracking" then means "ready for a rect". This
  changes legacy semantics; the fallback is to keep the auto-lock and
  document it. Option A gives a clean model: tracker button = manual
  mode, AI Driver = AI mode, eye = the sensor.
- **R3. Show the lock.** Carry the lock state in the 1044 payload or
  read `visual_tracker.lock` in the webclient. Rename the UI label for
  the 1044 `c` field: it reports `ai_priority`, not "AI driven".
- **R4. Fix or drop the dead capability path.** Route
  `visual_tracker.start`/`stop` through `perceive.configure`/`restore`,
  or remove the two actions when the perceiver is the generic one. Stop
  `requestAIClassList` once the de.cap advert supplies the classes.
- **R5. Remove the dead `is_ai_driven` argument** and
  `m_is_ai_driven_reinit`, or wire the flag to the log path on purpose.

Smaller change the human can accept instead: keep the semantics, apply
only R3 and R5, and document rows 1, 3, 4, 6 and 8 as intended silent
states.

## 8. Android

`deNative` vendors the same sources. The tracker files are identical to
this checkout (pin `16b52fcd` in `deNative/sources.lock`). The perceive
pin `39b0e718` is older; it misses only the DE-0278 thermal governor.
The same matrix and the same gaps apply to the phone.
