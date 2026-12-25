# Guided Data Collection — Design

Status: **built and deployed; first sessions recorded 2026-12-11.** The server, the wand link, the participant app and the admin page work. Extraction (§10) is still to build. This is the app that collects training and tuning data from family and friends. Its install and day-to-day running are in [collector/README.md](../collector/README.md).

---

## 1. Goals and Principles

The data trains the spell model and tunes the spell detector (when a cast starts and ends, what counts as holding still, what to ignore). It is expensive to collect: many people, many repetitions, several sessions each. So:

1. **Record everything, label the timeline.** For a whole session the wand streams every IMU reading (100 Hz, `CONFIG_WAND_RAW_STREAM`). The app logs every prompt, every wand detection and every answer, each with its time. Training samples, negatives and detector-tuning data are all *extracted* from these recordings later. When the detector, normalizer or model changes, the extraction runs again; nobody casts again.
2. **Ask people what they did; work out what the wand did.** The person's intent is the label, but people can't see whether the wand caught the right motion. So the app compares each capture with every spell and asks the one question the person can answer (§4.3). Answers the drawing contradicts go to a review queue instead of into training.
3. **Never lose effort.** Every event is written to disk the moment it happens. *Stop* is always available. A person resumes where they left off, across as many sessions as they need.
4. **Self-service and fun.** Someone gets each person started, then the app guides them: spoken prompts, big pictures, buttons usable with the non-dominant hand, points and badges.
5. **Same code as the wand.** Features come from the wand's own normalizer built for the PC, and detection from a Python copy of the wand's detector checked against the wand ([Training](training_and_deployment.md#what-a-capture-holds-and-why), [tools/detector.py](../tools/tune_detection.md)).

## 2. Participants

Family and friends of all ages, genders and handedness, wherever the organizer brings the wand.

| Field | Why |
| --- | --- |
| Name | Matches a person across sessions. Returning people pick their name from a list ("I'm new" adds one), so there's no retyping or misspelling. |
| Age group (child, teen, adult, 60+), optional | Kids' and older people's casts differ most (smaller or shakier motion, different stillness). This is the only way to check the detector and model work for everyone, and where more participants are needed. |
| Casting hand | Recorded with every cast, and decides which keys the app uses (§4.4). Spells have the same shape whichever hand casts them. |

Nothing else is collected. Data stays on the organizer's home server. The admin page (§8) deletes a person's data on request.

## 3. Setup

```
 Wand (battery) ── any Wi-Fi ── internet ──► home server (Linux, Docker)
   wss://magicwand.peartcraft.com/wand           ├─ Nginx Proxy Manager: HTTPS (Let's Encrypt), ports 80 and 443
   (device token)                                └─ magicwand container (Python, aiohttp), port 8765
                                                      ├─ /wand   the wand link: stream, captures, commands
 Any browser (phone, tablet, laptop) ── HTTPS ──►     ├─ /       participant app (shared password)
   https://magicwand.peartcraft.com                   ├─ /admin  admin page (admin password)
                                                      ├─ /console organizer's console (shared password)
                                                      └─ data/sessions/... (written as it happens)
```

* **Hosted at home, used anywhere.** The collector runs in a Docker container on the home server, reachable at a subdomain of peartcraft.com (`magicwand.peartcraft.com`). The organizer can take the wand anywhere with internet; participants use any device with a browser. Setup and the server's own files are in [collector/README.md](../collector/README.md); [deploy_collector.ps1](../tools/deploy_collector.md) copies a new version to the server.
* **One link from the wand.** The wand opens a TLS WebSocket to `/wand` and proves who it is with a device token. Over it the wand sends a hello (firmware, IMU, detector settings), the raw stream (binary, 64-byte records as in [main/raw_stream.h](../main/raw_stream.h)) and its captures (format-2 JSON). The server sends commands back: chiefly *stream*, a lease the server renews every 10 s that lapses after 30 s, so a wand whose server has gone away goes back to sleeping normally. No MQTT and no local network are needed, so collection works at any location. With no collector URL set, the wand sends captures to a PC on the same network instead ([capture_server.py](../tools/capture_server.md)).
* **Wi-Fi away from home.** If the wand can't find its saved network it opens its setup portal (`MagicWand-Setup-XXXX`) when picked up, where the local Wi-Fi can be entered. A phone hotspot avoids that step.
* **Passwords.** Participants sign in with a shared password; the browser stays signed in for 7 days. The admin page has its own password. The wand has its own token. All three live in a `.env` file on the server, never in the repo or `sdkconfig`. Only HTTPS is exposed, and repeated failed sign-ins lock that address out for 15 minutes.
* **Moving data.** The data lives in `~/docker/magicwand/data` on the server. The admin page downloads it as a zip; `rsync` or `scp` also work.
* The wand runs **on battery** during sessions (a cable changes how people hold it) and **streams continuously**, so it never deep-sleeps mid-session. The app shows battery and IMU calibration status and warns below 20 %. Charge between people.
* The wand runs capture-mode firmware (`WAND_CAPTURE_MODE 1`) with `CONFIG_WAND_RAW_STREAM` and `CONFIG_WAND_COLLECTOR`; the collector URL and token are entered in its setup portal. Capture builds show the status lights (yellow = wait, green = ready, white = recording), which the tutorial explains.

## 4. The Participant Experience

### 4.1 Session flow
1. **Who are you?** Pick a name or add a new person. First time only: age group and casting hand, then a 1-minute tutorial (how to hold the wand, what the wand's light means, the buttons, undo).
2. **Wand check:** wand connected, battery, calibration. If something's wrong the app says so in plain words and calls for help.
3. **Stillness baseline** (first session): "Hold the wand still, ready to cast", 3 × 5 s.
4. **The curriculum** (§5), continuing where the person left off. Each session is about 15 minutes. The app suggests stopping at about 15 minutes and allows more.
5. **Wrap-up:** points and badges earned, progress toward graduation, three quick questions (which spell was hardest, which felt best, what was awkward), see you next time.

### 4.2 One spell repetition
**The light is the go signal.** The app holds the wand's light yellow from the start of a spell rep until it is listening for the cast, and again while the person answers, so green always means "cast now". People were starting while the spell was still being drawn or read out: the app dropped that cast and took the next movement, usually the wand being lowered, as the cast. Only the light is held. The detector arms, records and captures as usual, so the recordings are the same. The server renews the hold on a 30 s lease, so a lost app or server can't leave the wand yellow. Tasks without a cast don't hold it. A spell cast on yellow doesn't count: the app logs `early_cast`. People often trace the shape while it is shown, so the app only mentions it, as "Good practice! Now the real one", when the asked spell ended within 5 s of the green light.

1. **Get ready:** the spell is shown at once, with the light yellow. The app watches the wand's detector state in the stream and asks for the cast only when the wand is armed. It says nothing about the wand unless it is still not armed after 6 s: people are often still moving it from answering.
2. **Show the spell:** in a guided rep, an animated reference (start dot, the path drawn over ~1.5 s, direction arrows, end marker) plus the spoken spell name and path. In a from-memory rep, just the name. A spell that starts at the bottom of its shape (all but Specialis Revelio, which starts in the centre) adds "Start with the wand pointing forward: that's the bottom of the spell", and the cast prompt repeats it, so nobody lowers the wand first.
3. **Cast:** once the wand is armed, the light turns green, with a distinct chime and "Cast *Alohomora*!". The app then waits up to 20 s for the cast and collects **every** capture until the wand has rested for 1.5 s after the last one (at most 30 s). People often move into position first, and the wand may catch that too. The PC ticks when the wand starts recording and tocks when a capture arrives, so an early trigger is heard at once.
4. **Judge** (§4.3): the capture that best fits is drawn next to the reference, and the app asks one question. Every drawing is labelled, so the heading (the spell asked for) never reads as the name of another spell's drawing.
5. If nothing was caught, or the wand turned everything down (too short, too small, or cut off at 3 s), the app says so in plain words ("That was a bit quick for the wand. Try a bigger, smoother cast.") and the rep is tried again. The miss is logged.

A rep counts only when the answer is "good". Otherwise another try follows, up to a few times, after which the app moves on and comes back to the spell later. After a "moving into position" answer, the next try starts with a tip on where to start the spell.

**Why the start matters (Avada Kedavra, Dec 2026).** The first new participant could rarely cast Avada Kedavra. In their session, of 13 judged casts, 2 were the raise alone and 4 had the raise joined to the bolt; the good ones started pointing roughly forward (10–20° up) and went down to −40° to −50°. Pausing at the top after raising the wand to 66–70° ended the raise as its own capture; and since that is above the aiming cone (65°), the wand didn't arm there, so the bolt itself was missed. Not pausing joined the raise to the bolt. Neither answer on offer fit ("Yes, it came out wrong" / "No, it missed part of it"), so the app now also offers the move into position in cases A and C, and after such an answer coaches people to start where the wand points. And since nobody can comfortably cast down from pointing forward, every spell now starts at the bottom (spell list 3, [spell_detection_design.md §8](spell_detection_design.md#8-spell-vocabulary)).

### 4.3 Judging a cast

The app compares each usable capture with every spell ([spells.js](../collector/static/spells.js) `pathDistance`, the same measure as [spell_vocabulary.py](../tools/spell_vocabulary.md)). Within 0.45 of a spell, a capture "looks like" it. Then it picks one of three cases for spell *X*, the one asked for:

| Case | When | Question | Answers |
| --- | --- | --- | --- |
| **A** | A capture looks most like *X* | "Was that a good *X*?" (with a similarity hint) | Yes, a good *X* · No, I cast it wrong · It caught me moving into position too · Not sure |
| **B** | None looks like *X*, but one looks like spell *Y* | "You were asked for *X*, but that looked like *Y*. What happened?", with *X*, the capture and *Y* drawn side by side, each labelled | I moved into position first · I cast *X* wrong · I cast *Y* by mistake · I cast *X*, the wand got it wrong |
| **C** | None looks like any spell | The capture is replayed at real speed: "That didn't look like *X*. What happened?" | I cast it wrong · I cast it right, the wand missed part of it · I was only moving the wand · Not sure |

In case B no answer is highlighted, because no answer is the usual one. Back-to-back pairs (§5) show each spell next to what the wand saw of it (all four in a row on a wide screen, the spells above their casts on a narrow one), and ask "Were those the two spells you meant?": both good, I messed one up, the wand got one wrong, or not sure.

Each answer has one use:

| Answer (`value`) | Data use |
| --- | --- |
| `good` | Training example of the spell |
| `my_error` (cast it wrong, e.g. drawn the wrong way round) | Kept apart: a failed attempt at the spell, for testing how forgiving the model is |
| `positioning` | "Not a spell" example (the capture was the move into position) |
| `with_positioning` (caught the move into position too) | Detector tuning only: the capture holds the spell with the move into position joined to it |
| `wrong_spell` | Training example of *Y* (`cast_spell`); the rep doesn't count |
| `wand_error` (the wand got it wrong, missed part of it) | Detector tuning only |
| `unsure`, or flagged `review` | Review queue: not used until the organizer checks it |
| `wand_rejected` (the wand turned it down) | Detector tuning only |

The other captures of the same cast (`others`) are positioning moves by default, so they become "not a spell" examples. If one of them looks like a spell, the judgement is flagged for review.

**Review.** An answer is flagged `review` when it is "Not sure", or when the drawing contradicts it:
- case B answered "the wand got it wrong";
- case A answered "I cast it wrong" for a capture within 0.2 of the spell;
- a "good" pair whose drawings don't look like the spells;
- another capture of the cast looks like a spell.

The admin page counts the flagged judgements per session (`to_review`).

**Undo.** After each answer, "Saved ✓ Undo" shows for 2.5 s. Undo logs `judgement_undo`, which cancels that judgement, and asks again. The keyboard shortcuts make mistaps easy, so undo has its own keys.

### 4.4 Buttons and keys
Every action is a big on-screen button, usable by touch or mouse. Keys go by the button's position and sit on the side of the keyboard where the free hand is. The first button, the usual answer, has the easiest key.

| Button | Casting right-handed (left hand free) | Casting left-handed (right hand free) |
| --- | --- | --- |
| First (e.g. Yes, a good *X* / Continue) | `D` or `Space` | `→` or `Enter` |
| Second | `S` | `↓` |
| Third | `A` | `←` |
| Fourth | `W` | `↑` |
| Undo | `U` or `Backspace` | `U` or `Backspace` |
| Menu (skip this spell, stop and save, resume) | `Esc` | `Esc` |

### 4.5 Prompts
Prompts are spoken (the browser's speech, with an on/off toggle), with a chime at each step and a distinct "cast now" chime. Pictures are large and words few, so young children can follow without reading.

## 5. Curriculum

Per person, over 2–3 sessions of ~15 minutes (about 40 minutes in all). Blocks are interleaved, so handling tasks fall between spells (more variety, and false triggers in realistic moments). The app tracks counts per person and resumes the next unfinished tasks. The tasks are in [curriculum.js](../collector/static/curriculum.js).

| Block | Per person | What it's for |
| --- | --- | --- |
| Stillness baseline | 3 × 5 s | How still "still" is for this person: arming and end-of-spell thresholds |
| Spells: guided | 3 per spell (18) | Clean, labelled casts |
| Spells: from memory | 7 per spell (42) | Natural casts without a guide to trace |
| Everyday handling | 20 | Put down and pick up, pass between hands, walk, pocket, twirl, wave it while talking, look at it, scratch. The detector must ignore these, and they are negatives. |
| Pointing and aiming | 8 | "Point the wand at the lamp, the ceiling, the floor": aiming limits, negatives |
| Not a spell | 15 | Doodles, the letters A and Z, a heart, a figure 8, a house, an X, swishes and pokes. Deliberate motions that aren't spells: the negatives the model (not the detector) must reject. None may look like a spell: a zigzag, an S, a spiral, a square, a tick, a wave or an M each came within 0.45 of one of the six spells, so they were left out. |
| Free play | 2 per spell (12) | The app names a random spell; no reference shown |
| Back-to-back | 4 pairs | Two spells with only a brief pause: segmentation |

With ~10 people this gives about 100 casts of each spell. Extra reps or extra participants can be added later.

Detector misses, false triggers, positioning moves and failed attempts are not separate tasks: they are labelled from the timeline and the answers.

## 6. Spell References

The six spells, chosen for how well the wand can tell them apart ([spell_detection_design.md §8](spell_detection_design.md#8-spell-vocabulary)), from *A beginner's guide to wand motions* (`docs/A beginner's guide to wand motions 1.png` and `2.png`). Every spell starts where the wand points when it's ready and goes up or around from there; three shapes were changed for that (spell list 3). The dot marks the start and the arrow the end. Where the guide leaves the direction open, the list sets it. The same shape applies for either hand.

| Spell | Path |
| --- | --- |
| Expecto Patronum | Counter-clockwise circle from the bottom right, overlapping a little at the end |
| Avada Kedavra | Lightning bolt from bottom to top, with **wide** zigzags |
| Arresto Momentum | Tall "M", left to right, starting bottom left |
| Alohomora | Tall oval, clockwise, twice round: from the bottom, up the left side, like turning a key |
| Petrificus Totalus | From the bottom left: straight across to the right, then a long diagonal up and back to the left |
| Specialis Revelio | Spiral from the centre outward, clockwise, two turns |

The one list is [collector/static/spells.json](../collector/static/spells.json): each spell's name, path and points, and the class order. The firmware's `GestureType` ([main/data_types.h](../main/data_types.h)), the training script ([training/spells.py](../training/spells.py)) and a host test all check against it. Spells recorded earlier and since retired (Lumos, Nox, Expelliarmus, Wingardium Leviosa) are listed there too; their casts are used as "not a spell" examples.

The reference animations are drawn by our own code from the points, run through the same 2D normalization as the model input, so the picture matches what the model sees. The guide images are not reused in the app. The list carries a version number stored with every session.

## 7. Gamification

* **House points** (stars) for effort, never for answering "Good": a point per answered attempt, bonuses for finishing a spell or a block and for coming back for the next session. Rewarding "Good" would tempt people to call every cast good and corrupt the labels, so the praise is the same for every answer too. There are no speed rewards and no leaderboard, which would push people to rush.
* **Seeing the stars arrive** ([rewards.js](../collector/static/rewards.js)). The first new participant didn't notice they were earning stars, so each star now pops up big ("+1 star" with a word of praise), flies to the total in the top bar with a sparkle chime, and the total counts up, glows and sparkles as each lands. Bonuses (5 or more) send a stream of stars with a fanfare. The total is a large gold counter. With reduced motion set in the system, only the pop-up and the glow show.
* **Learning a spell:** a few good casts from memory earn that spell's badge with a sound effect and a short animation.
* **Graduation:** a certificate when the curriculum is complete.
* **Later:** once a first model exists, the app shows what the wand thought ("Alohomora, 92 %"). People "learn" spells by getting them recognized, then graduate to new spells, which is still data collection.

## 8. Admin Page

For the organizer, at `https://magicwand.peartcraft.com/admin`:
* each person: casting hand, age group, points, sessions, captures, lost readings, judgements to review;
* live sessions: lost readings, judgements to review, browsers connected;
* the wand: connected, battery, firmware, calibration, and a warning when it is short of internal RAM;
* deleting a person's data;
* downloading all data as a zip.

**Low memory.** The wand reports its free internal RAM and the lowest since it started (`ram_free`, `ram_min`). Below 15 KB (`LOW_RAM_BYTES` in [hub.py](../collector/hub.py)) its network link starts failing, so spells don't arrive. The admin page, the console and the participant app all warn, and the session logs `wand_low_ram` once per connection. Firmware 2.4.7 fixed the cause found so far ([Hardware Design §7](hardware_design.md#7-wi-fi-only-power-management), *Internal RAM*).

**Console** (`/console`, the participant password): the organizer's bare session screen, from before the participant app. Pick a person, start a session, watch the wand's state and captures live, and mark the recording (`note` events). Useful for testing the wand or recording something outside the curriculum.

## 9. Session Data

```
sessions/                         # in the server's data volume
  people.json                     # person id -> name, age group, casting hand, progress counts, points
  <person-id>/
    <session-id>/                 # e.g. 20261212-193005
      session.json                # person, app and firmware versions, spell-list version, wand hello, health
      stream.bin                  # raw stream records exactly as received (main/raw_stream.h, 64 bytes each)
      stream_index.jsonl          # per received batch: server time, byte offset, last wand time (clock mapping)
      events.jsonl                # one JSON object per line, appended as it happens
      captures/NNNN.json          # format-2 captures from the wand, as received
unassigned/<device-id>/<date>/    # captures that arrived with no session running
power_log.csv                     # the wand's battery records (power-log container, tools/power_log.md)
boot_profile.jsonl                # every boot and wake timing record (tools/boot_timing.md)
```

Events carry the server time; `stream_index.jsonl` maps it to the wand's time. Main types:

| Event | Fields |
| --- | --- |
| `session_start` / `session_end` | reason (completed, stopped; a crash is implied by a missing end); at the end, `health`: readings, lost readings, readings dropped by the wand, captures, wand disconnects, `to_review` |
| `step` | `phase` (`start`, `cast`, `do`, `hold`, `end`), `task` (e.g. `spell:alohomora:guided`, `free:avada_kedavra`, `handling:pickup_setdown`, `still`, `pair`), `attempt`, and at the end `result` |
| `prompt` | text spoken or shown |
| `wand_state` | detector state changes (armed, active, ...), from the stream |
| `capture` | capture file, status, wand time |
| `pc_detection` | a cast with no capture, or a pair with fewer than two |
| `light_hold` | the wand's light held yellow (`on`) or let go (§4.2) |
| `early_cast` | captures that arrived before the cast was asked for: `task`, `attempt`, `captures`, `spell_like` (one looks like the spell asked for) |
| `judgement` | `value` (§4.3), `task`, `attempt`, `case` (A, B, C), `similarity` (distance to the spell asked for), `nearest` (spell and distance), `cast_spell` (for `wrong_spell`), `capture`, `others` (the cast's other captures, each with its nearest spell), `rejected` (captures the wand turned down), `review`. Pairs have `spells` and `captures` instead. `wand_rejected` has the wand's `status` |
| `judgement_undo` | `task`, `attempt`: cancels the judgement before it |
| `answer` | the wrap-up questions |
| `reward` | points, badge |
| `menu` | skip, stop, resume |
| `note` | a mark the organizer made on the console (§8) |
| `wand_connected` / `wand_disconnected` / `wand_hello` | the wand's link during the session; the hello holds firmware, IMU and detector settings |
| `wand_stream` | streaming turned `on` or off, and readings `dropped` by the wand |
| `wand_low_ram` | `ram_free`, `ram_min` (§8) |
| `browser_left` / `browser_resumed` | the app's page closed or came back; the session carries on |

Stream and event files are append-only. A crash loses at most the last second.

## 10. Extraction: Recordings to Training and Tuning Data

`tools/extract_sessions.py` (to build) turns sessions into:

1. **Training set:**
   * **Positives:** captures judged `good` in spell steps, labelled with the spell, and `wrong_spell` captures, labelled with the spell actually cast.
   * **Negatives:** every capture in handling, pointing, not-a-spell and stillness steps; `positioning` captures and the other captures of a cast (`others`); casts of retired spells; and casts of a reshaped spell recorded under an older spell list (`retired.reshaped` in spells.json, against the session's `app.spells` version: Avada Kedavra, Alohomora and Petrificus Totalus before list 3).
   * **Kept apart:** `my_error` attempts are labelled as failed attempts at their spell, for measuring how forgiving the model is. They are never trained as negatives, which would teach the model to refuse sloppy but intended casts.
   * **For the detector only:** `wand_error`, `with_positioning` and `wand_rejected` captures mark mistimed detections. The person's real attempt is in the stream around them, so they go to detector tuning (item 2), not to training.
   * **Left out until reviewed:** judgements flagged `review`, and any judgement followed by `judgement_undo`.

   Cast boundaries come from the wand's capture, or from the Python detector replaying the stream with the current settings. Features come from the PC normalizer. Output: the format [training_script.py](../training/training_script.py) reads.
2. **Detector tuning:** [tune_detection.py](../tools/tune_detection.md) already reads the session folders directly. It builds its windows from the `step` events: every cast should be caught whole, and handling and stillness should fire nothing.
3. **A manifest** of which sessions, settings and spell-list version produced the set, stored with each trained model.

## 11. Building a Good Model

* **Splits by person:** validation never shares people with training, and 2–3 people are held out of training entirely as the final test.
* **Quantization check:** the exported 8-bit model runs on the PC (TensorFlow Lite interpreter) on the test people before it is flashed, with a final check on the wand.
* **False spells per hour** is the number that decides whether the wand is pleasant to live with. Measure it from handling steps now, and from a later *background recording* mode, in which the wand streams through a normal evening of lying around and being handled. It sets the confidence threshold.
* **Room to change inputs:** the raw readings allow new model inputs (duration, arc length, speed) without recapturing.
* **Final hardware:** a small capture set from the custom PCB confirms the model carries over from the prototype.

## 12. Plan

1. ~~Server and wand link~~ (done).
2. ~~Participant app~~ (done), with the judging in §4.3.
3. ~~Admin page~~ (done).
4. **Extraction** (§10). `tune_detection.py` already reads sessions.
5. **Pilot:** the organizer plus one or two others cast the six spells (§12.1). Rerun [spell_vocabulary.py](../tools/spell_vocabulary.md) and [tune_detection.py](../tools/tune_detection.md) on the pilot data, update the firmware, and fix what the pilot shows.
6. **Open to everyone.**

### 12.1 Running the Pilot

The pilot checks the six spells, the app and the detector's positioning-move rules (firmware 2.4.8; [spell_detection_design.md §7](spell_detection_design.md#7-positioning-moves)) on a few people before everyone records.

**Before:**
1. Deploy the collector: `.\tools\deploy_collector.ps1 -Restart` ([page](../tools/deploy_collector.md)).
2. Build the capture firmware (`WAND_CAPTURE_MODE 1`, the default in the repository) and put it on the wand, over USB or with [upload_firmware.ps1](../tools/upload_firmware.md).
3. On the admin page, check that the wand connects with firmware **2.4.9** or later (older firmware ignores the light hold, §4.2), a calibrated IMU, a charged battery and no low-memory warning. Calibrate it if needed ([Setup](setup_and_configuration.md)).
4. Run a short session yourself, and check that the light stays yellow while a spell is shown, turns green with "Cast!" (only with the wand pointing forward), and that a caught cast shows the green flash.

**During:** the organizer does the whole curriculum (2–3 sessions, so every spell is learned and cast from memory); the others do at least one session each, ideally one left-handed. Watch for:
* people waiting at yellow after a spell because the wand ended up pointing outside the cone (say so if the app's wording doesn't);
* the move to a spell's starting point being caught instead of the spell. Every spell now starts at the bottom (spell list 3), so this should be rare; Specialis Revelio, which starts in the centre, is the one to watch;
* Avada Kedavra, now drawn upward, being confused with handling: recorded non-spell motions came within 0.37 of it, inside the 0.45 match limit ([spell_detection_design.md §8](spell_detection_design.md#8-spell-vocabulary));
* spells people find hard to remember or to draw.

**After:**
1. Copy the sessions to the PC ([collector/README.md](../collector/README.md)): `scp -r <server>:docker/magicwand/data/sessions data/` (into `data/sessions/`, which git ignores).
2. Check that the Python detector still matches the wand, now with the rules on: `python tools/detector.py data/sessions/*/*` should report about 100 % for every session. Anything less means `gesture_task.cpp` and `tools/detector.py` differ; fix that first.
3. Clear the review queue on the admin page (`to_review`).
4. Tune: `python tools/tune_detection.py data/sessions/*/*` for the thresholds and `STILL_MS`, and `--search rules` for the aiming cone and ready limits. Change the firmware only where the pilot gives a clear answer.
5. Screen the spells against what was recorded: `python tools/spell_vocabulary.py data/sessions/*/*`. A spell with several handling motions or positioning moves close to it (Arresto Momentum is the likeliest) is the one to replace.

## 13. Open Items

* A second saved Wi-Fi network (a phone hotspot) on the wand, so it never needs the portal on the road.
* Background recording mode (§11): after the pilot.
* Model-in-the-loop feedback and learning new spells: after the first model.
