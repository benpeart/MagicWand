# Guided Data Collection — Design

Status: **design agreed 2026-12-10; being built** (the server and the wand link first). This is the plan for the app that collects training and tuning data from family and friends. The rest of the docs describe what exists today.

---

## 1. Goals and Principles

The data trains the spell model and tunes the spell detector (when a cast starts and ends, what counts as holding still, what to ignore). It is expensive to collect: many people, many repetitions, several sessions each. So:

1. **Record everything, label the timeline.** For a whole session the wand streams every IMU reading (100 Hz, `raw_stream`). The app logs every prompt, every wand detection and every answer, each with its time. Training samples, negatives and detector-tuning data are all *extracted* from these recordings later. When the detector, normalizer or model changes, the extraction runs again; nobody casts again.
2. **The person's intent is the label.** What they meant to cast is what the cast is. A computed similarity score is shown as advice and stored, but never overrides their answer.
3. **Never lose effort.** Every event is written to disk the moment it happens. *Stop* is always available. A person resumes where they left off, across as many sessions as they need.
4. **Self-service and fun.** Someone gets each person started, then the app guides them: spoken prompts, big pictures, buttons usable with the non-dominant hand, points and badges.
5. **Same code as the wand.** Features come from the wand's own normalizer built for the PC, and detection from a Python copy of the wand's detector checked against the wand ([Training](training_and_deployment.md#what-a-capture-holds-and-why)).

## 2. Participants

Family and friends of all ages, genders and handedness, wherever the organizer brings the wand.

| Field | Why |
| --- | --- |
| Name | Matches a person across sessions. Returning people pick their name from a list ("I'm new" adds one), so there's no retyping or misspelling. |
| Age group (child, teen, adult, 60+), optional | Kids' and older people's casts differ most (smaller or shakier motion, different stillness). This is the only way to check the detector and model work for everyone, and where more participants are needed. |
| Casting hand | Recorded with every cast, and decides which keys the app uses (§4.3). Spells have the same shape whichever hand casts them. |

Nothing else is collected. Data stays on the organizer's home server. The admin page (§8) deletes a person's data on request.

## 3. Setup

```
 Wand (battery) ── any Wi-Fi ── internet ──► home server (Linux, Docker)
   wss://magicwand.peartcraft.com/wand                ├─ Nginx Proxy Manager: HTTPS (Let's Encrypt), ports 80 and 443
   (device token)                                └─ magicwand container (Python, aiohttp), port 8765
                                                      ├─ /wand   the wand link: stream, captures, commands
 Any browser (phone, tablet, laptop) ── HTTPS ──►     ├─ /       participant app (shared password)
   https://magicwand.peartcraft.com                        ├─ /admin  admin page (admin password)
                                                      └─ data/sessions/... (written as it happens)
```

* **Hosted at home, used anywhere.** The collector runs in a Docker container on the home server, reachable at a subdomain of peartcraft.com (`magicwand.peartcraft.com`). The organizer can take the wand anywhere with internet; participants use any device with a browser. Setup and the server's own files are in [`collector/README.md`](../collector/README.md).
* **One link from the wand.** The wand opens a TLS WebSocket to `/wand` and proves who it is with a device token. Over it the wand sends a hello (firmware, IMU, detector settings), the raw stream (binary, 64-byte records as in `main/raw_stream.h`) and its captures (format-2 JSON). The server sends commands back: chiefly *stream*, a lease the server renews every 10 s that lapses after 30 s, so a wand whose server has gone away goes back to sleeping normally. No MQTT and no local network are needed, so collection works at any location. With no collector URL set, the wand sends captures to the dev PC over TCP as before (`data/wifi_capture_gestures.py`).
* **Wi-Fi away from home.** If the wand can't find its saved network it opens its setup portal (`MagicWand-Setup-XXXX`) when picked up, where the local Wi-Fi can be entered. A phone hotspot avoids that step.
* **Passwords.** Participants sign in with a shared password; the browser stays signed in for 7 days. The admin page has its own password. The wand has its own token. All three live in a `.env` file on the server, never in the repo or `sdkconfig`. Only HTTPS is exposed, and repeated failed sign-ins lock that address out for 15 minutes.
* **Moving data.** The data lives in `~/docker/magicwand/data` on the server. The admin page downloads it as a zip; `rsync` or `scp` also work.
* The wand runs **on battery** during sessions (a cable changes how people hold it) and **streams continuously**, so it never deep-sleeps mid-session. The app shows battery and IMU calibration status and warns below 20 %. Charge between people.
* The wand runs capture-mode firmware (`WAND_CAPTURE_MODE 1`) with `CONFIG_WAND_RAW_STREAM` and `CONFIG_WAND_COLLECTOR`; the collector URL and token are entered in its setup portal.
* **Spells in Home Assistant** (outside data collection): the wand already publishes each recognized spell as an HA `event` whose `event_type` is the spell name. The spell-to-action mapping is done by HA automations.

## 4. The Participant Experience

### 4.1 Session flow
1. **Who are you?** Pick a name or add a new person. First time only: age group and casting hand, then a 1-minute tutorial (how to hold the wand, what the wand's light means, the buttons).
2. **Wand check:** wand connected, battery, calibration. If something's wrong the app says so in plain words and calls for help.
3. **Stillness baseline** (first session): "Hold the wand still, ready to cast", 3 × 5 s.
4. **The curriculum** (§5), continuing where the person left off. Each session is about 15 minutes. The app suggests stopping at about 15 minutes and allows more.
5. **Wrap-up:** points and badges earned, progress toward graduation, three quick questions (which spells were hard, comfortable or awkward), see you next time.

### 4.2 One spell repetition
1. **Get ready:** "Pick up the wand and hold it still." The app watches the wand's detector state in the stream and moves on as soon as the wand is armed (with a timeout, and a hint if it never arms).
2. **Show the spell:** in a guided rep, an animated reference (start dot, the path drawn over ~1.5 s, direction arrows, end marker) plus the spoken spell name. In a from-memory rep, just the name and a small icon.
3. **Cast:** a distinct chime and "Cast *Lumos*!".
4. **Result:** the person's cast is drawn next to the reference, in the same green-to-red style as the capture viewer, with a similarity hint ("very close", "a bit different", "doesn't look like Lumos").
   * The drawing comes from the wand's capture. If the wand didn't detect a cast within ~8 s, the app finds the motion in the stream itself, draws it, and notes "the wand missed this one". That is a labelled detector miss.
5. **Judge:** **Good** (that's what I meant), or, if it wasn't right, whose fault it was. Both mistakes are kept, and the rep doesn't count, so another try follows:
   * **The wand messed up:** it started too early or too late, cut the cast off, or drew something the person didn't do. Labelled `wand_error`, for tuning the detector.
   * **I messed up:** the wrong shape or the wrong spell. Labelled `my_error`, a real but failed attempt at the spell.

### 4.3 Buttons and keys
Every action is a big on-screen button, usable by touch or mouse. Keys are on the side of the keyboard where the free hand is:

| Action | Casting right-handed (left hand free) | Casting left-handed (right hand free) |
| --- | --- | --- |
| Good / Continue | `D` or `Space` | `→` or `Enter` |
| The wand messed up | `A` | `←` |
| I messed up | `S` | `↓` |
| Menu (skip this spell, stop and save, resume) | `Esc` | `Esc` |

### 4.4 Prompts
Prompts are spoken (the browser's speech, with an on/off toggle), with a chime at each step and a distinct "cast now" chime. Pictures are large and words few, so young children can follow without reading.

## 5. Curriculum

Per person, over 2–3 sessions of ~15 minutes (about 40 minutes in all). Blocks are interleaved, so handling tasks fall between spells (more variety, and false triggers in realistic moments). The app tracks counts per person and resumes the next unfinished tasks.

| Block | Per person | What it's for |
| --- | --- | --- |
| Stillness baseline | 3 × 5 s | How still "still" is for this person: arming and end-of-spell thresholds |
| Spells: guided | 3 per spell (24) | Clean, labelled casts |
| Spells: from memory | 7 per spell (56) | Natural casts without a guide to trace |
| Everyday handling | ~20 | Pick up and set down, hand to someone, walk around, put in a pocket or holder, twirl, gesture while talking. The detector must ignore these, and they are negatives. |
| Pointing and aiming | ~8 | "Point the wand at the lamp, the TV, the ceiling": aiming limits, negatives |
| Non-spells | ~15 | Doodles, letters, a figure 8, random swishes. Deliberate motions that aren't spells: the negatives the model (not the detector) must reject. |
| Free play | ~16 | The app names a random spell; no reference shown |
| Back-to-back | ~4 pairs | Two spells with only a brief pause: segmentation |

With ~10 people this gives about 100 casts of each spell. Extra reps or extra participants can be added later.

Detector misses, false triggers and failed attempts are not separate tasks: they are labelled automatically from the timeline.

## 6. Spell References

The 8 spells as published in *A beginner's guide to wand motions* (`docs/A beginner's guide to wand motions 1.png` and `2.png`). The dot marks the start and the arrow the end. Where the guide leaves the direction open, a spell is cast **left to right**. The same shape applies for either hand.

| Spell | Path |
| --- | --- |
| Lumos | Straight up |
| Nox | Straight down |
| Avada Kedavra | Lightning bolt from top to bottom |
| Arresto Momentum | Tall "M", left to right, starting bottom-left |
| Aparecium | Triangle from the top: down-left, across to the right, back up to the top |
| Expecto Patronum | Counter-clockwise circle from the bottom-right, overlapping slightly at the end |
| Wingardium Leviosa | Wave from left to right, ending with a flick **down** |
| Expelliarmus | Right, then down ("┐") |

The reference animations are drawn by our own code from a few points per spell, run through the same 2D normalization as the model input, so the picture matches what the model sees. The guide images are not reused in the app. The definitions carry a version number stored with every cast.

## 7. Gamification

* **House points** for effort, never for answering "Good": a point per completed rep, bonuses for finishing a block and for coming back for the next session. Rewarding "Good" would tempt people to call every cast good and corrupt the labels. There are no speed rewards and no leaderboard, which would push people to rush.
* **Learning a spell:** a few good casts from memory earn that spell's badge with a sound effect and a short animation.
* **Graduation:** a certificate when the curriculum is complete.
* **Later:** once a first model exists, the app shows what the wand thought ("Lumos, 92 %"). People "learn" spells by getting them recognized, then graduate to new spells, which is still data collection.

## 8. Admin Page

For the organizer, at `https://magicwand.peartcraft.com/admin`:
* progress per person (sessions, reps per block, last seen);
* data health per session: lost readings, normalizer mismatches, detector misses and false triggers, battery;
* the wand: connected, battery, firmware, calibration;
* deleting a person's data;
* downloading all data as a zip;
* one-click extraction (§10).

## 9. Session Data

```
sessions/                         # in the server's data volume
  people.json                     # person id -> name, age group, casting hand, progress counts, points
  <person-id>/
    <session-id>/                 # e.g. 20261212-193005
      session.json                # person, app and firmware versions, spell-definition version, wand hello
      stream.bin                  # raw stream records exactly as received (main/raw_stream.h, 64 bytes each)
      stream_index.jsonl          # per received batch: server time, byte offset, last wand time (clock mapping)
      events.jsonl                # one JSON object per line, appended as it happens
      captures/NNNN.json          # format-2 captures from the wand, as received
```

Events carry the server time and, mapped through `stream_index.jsonl`, the wand time. Main types:

| Event | Fields |
| --- | --- |
| `session_start` / `session_end` | reason (completed, stopped, crashed is implied by a missing end) |
| `step` | block, task (e.g. `spell:lumos:guided`, `handling:pickup`, `still`), start and end time |
| `prompt` | text spoken or shown |
| `wand_state` | detector state changes (armed, active, ...), from the stream |
| `capture` | capture file, status, wand time |
| `pc_detection` | the motion the app found when the wand missed it |
| `judgement` | good, wand_error, my_error (or wand_rejected, with its status, when the wand blinks red: too short, too small, or cut off by the time limit); rep number; similarity score |
| `reward` | points, badge |
| `menu` | skip, stop, resume |

Stream and event files are append-only. A crash loses at most the last second.

## 10. Extraction: Recordings to Training and Tuning Data

`tools/extract_sessions.py` (to build) turns sessions into:

1. **Training set:**
   * **Positives:** casts judged *Good* in spell steps, labelled with the spell.
   * **Negatives:** every motion the detector triggers on in handling, pointing, non-spell, still and walk steps (hard negatives), plus the non-spell tasks.
   * **Kept apart:** *I messed up* attempts are labelled as failed attempts at their spell, for measuring how forgiving the model is. They are never trained as negatives, which would teach the model to refuse sloppy but intended casts.
   * **For the detector only:** *The wand messed up* captures mark mistimed detections. The person's real attempt is in the stream around them, so they go to detector tuning (item 2), not to training.

   Cast boundaries come from the wand's capture, or from the Python detector replaying the stream with the current settings. Features come from the PC normalizer. Output: the format `training/training_script.py` reads.
2. **Detector tuning sessions** for `tools/tune_detection.py`: every step with its expected outcome (a spell, or nothing).
3. **A manifest** of which sessions, settings and spell-definition version produced the set, stored with each trained model.

## 11. Building a Good Model

* **Splits by person:** validation never shares people with training, and 2–3 people are held out of training entirely as the final test.
* **Quantization check:** the exported 8-bit model runs on the PC (TensorFlow Lite interpreter) on the test people before it is flashed, with a final check on the wand.
* **False spells per hour**, the number that decides whether the wand is pleasant to live with, measured from handling steps now and from a later *background recording* mode (the wand streams through a normal evening of lying around and being handled). It sets the confidence threshold.
* **Room to change inputs:** the raw readings allow new model inputs (duration, arc length, speed) without recapturing.
* **Final hardware:** a small capture set from the custom PCB confirms the model carries over from the prototype.

## 12. Plan

1. **Server and wand link:** the collector (sign-in, wand link, session files), its Docker setup behind the reverse proxy, and the wand's WebSocket client.
2. **Participant app:** flow, curriculum, references, feedback, keys, speech, points.
3. **Admin page.**
4. **Extraction**, and `tune_detection.py` reading sessions.
5. **Pilot:** the organizer plus one or two others. Tune the detector on the pilot data, update the firmware, fix what the pilot shows.
6. **Open to everyone.**

Small fixes on the way: `tools/coach_detection.py` folds into the app.

## 13. Open Items

* A second saved Wi-Fi network (a phone hotspot) on the wand, so it never needs the portal on the road.
* Background recording mode (§11): after the pilot.
* Model-in-the-loop feedback and learning new spells: after the first model.
