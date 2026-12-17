# Spell Detection — Design Note

Status: **2026-12-16.** The decisions here are in the code: a detector that proposes captures, six spells chosen to be told apart and, since spell list 3, all started from where the wand points (§8), and film-style feedback (§9). Rules 1 and 2 for positioning moves (§7) are built; rules 3 and 4 and the multi-proposal classifier in §6 are not, and **no classifier has been trained yet**. Revisit once the classifier is trained and the offline evaluation (§10) exists.

Contents:
1. [The Question](#1-the-question)
2. [Answer](#2-answer)
3. [What Other Systems Do](#3-what-other-systems-do)
4. [Evidence From the First Participant Sessions](#4-evidence-from-the-first-participant-sessions)
5. [Pros and Cons](#5-pros-and-cons)
6. [Recommendation: A Staged Hybrid](#6-recommendation-a-staged-hybrid)
7. [Positioning Moves](#7-positioning-moves)
8. [Spell Vocabulary](#8-spell-vocabulary)
9. [Feedback: What a Cast Looks and Feels Like](#9-feedback-what-a-cast-looks-and-feels-like)
10. [Deciding by Measurement](#10-deciding-by-measurement)
11. [Other Findings From the Same Sessions](#11-other-findings-from-the-same-sessions)
12. [References](#12-references)

---

## 1. The Question

The wand finds spells in three steps:

1. **Detector** ([gesture_task.cpp](../main/gesture_task.cpp), replayed in Python by [tools/detector.py](../tools/detector.py)). It watches a smoothed motion energy, `|linear accel| / 2 m/s² + |rotation rate| / 1.5 rad/s`. A spell starts when the energy rises above 1.0, if the motion began with the wand inside the aiming cone (pitch −45° to +65°), and ends after 180 ms (`STILL_MS`) below 0.45 or below 15 % of the spell's peak energy, whichever is higher (`STOP_REL`), or at 3 s. The wand arms only when held still inside the cone (§7).
2. **Normalizer** ([gesture_normalize.cpp](../main/gesture_normalize.cpp)). It turns the segment into a 64-point tip path that ignores speed, size, position, roll and yaw, and rejects paths shorter than 0.35 rad (`arc_too_small`).
3. **Classifier** ([training_script.py](../training/training_script.py), [inference_task.cpp](../main/inference_task.cpp)). A ~4.5k-parameter INT8 network names one of the six spells or class 0 ("not a spell"), and rejects it below 0.85 confidence or a 0.30 margin.

Speech assistants solve a similar problem differently. A wake-word model listens to the continuous audio and fires on "Hey Google", with no separate start/stop step. Would a model that watches the continuous motion stream find spells better, within the wand's power, memory and processing limits? (An earlier version of the same question, start/stop detection versus overlapping windows on a ring buffer, is in `docs/🪄 Magic Wand Maker Project.docx`.)

## 2. Answer

Keep start/stop detection as a cheap first stage, and put the learning into deciding "is this a spell, and which one?".

- **Power, memory and processing don't decide it.** The ESP32-S3 can run either design (§5).
- **Data does.** A continuous model can't use the normalizer, so it has to learn to ignore speed, size and angle from examples. It also needs hours of recorded everyday handling to learn what isn't a spell. The current design needs 30–50 casts per spell plus `negative` captures, and the data-collection app already records both.
- **Rejecting handling motion is the biggest problem.** In the first real sessions it mattered more than finding spell boundaries (§4). A continuous model makes it harder, because it has to reject at every moment instead of once per candidate.
- **Much of what the detector catches by mistake is positioning moves:** getting the wand into position before a spell and bringing it back after one. A few general rules and a vocabulary without straight strokes deal with them (§7, §8).
- **The detector's other weak spots can be fixed in stages** without giving up the normalizer (§6). They are wind-ups, pauses inside a spell and back-to-back spells.

## 3. What Other Systems Do

### 3.1 Wake words

Wake-word systems aren't one model listening to everything. They are cascades: a cheap, always-on stage picks moments worth a closer look, and a better model makes the call.

- **Apple "Hey Siri":** a small network (5 layers of 32 units) runs continuously on a low-power processor. When it fires, a larger one (5 layers of 192 units) re-scores that stretch of audio on the main processor.
- **microWakeWord**, the on-device wake word for the ESP32-S3 in ESPHome:
  - Streaming depthwise convolutions, based on Google's `kws_streaming` library, run every 30 ms on the newest audio.
  - A detection needs the probability to stay above a cutoff (0.97 in the ESPHome example) over several windows (5).
  - An optional voice-activity model gates it to cut false accepts.
  - Positives are synthetic speech (Piper TTS); negatives come from prepared background-audio datasets.
  - The example model needs a ~23 KB tensor arena.

Continuous detection works for speech because of two things the wand doesn't have:

1. **Plenty of negative data.** Hours of everyday audio exist, and false triggers are measured against it as false accepts per hour. Nothing comparable exists for everyday wand handling; it would have to be recorded.
2. **A fixed target.** A wake word is the same sounds at roughly the same speed. Spells vary in speed, size and angle, and today the normalizer removes that variation. A continuous model can't use the normalizer, because most of what it computes needs the finished spell: the mean aim direction, the total path length and the overall size.

### 3.2 Gesture spotting

- **Duo Streamers** (`docs/Duo Streamers … 2502.12297v2.pdf`) is a cascade too: a hand-written motion check, then a tiny detector, then a recognizer.
  - Without the detector, its false-positive rate reached 0.99.
  - With the detector, accuracy is modest: about 70% of gestures detected, with false-positive rates of 0.30–0.68. The authors say precise gesture boundaries still need work.
  - Its models have 0.4–1.8M parameters, roughly 90–400× the planned classifier.
  - It was tested on camera skeleton data, not an IMU. As of December 2026 the code is promised but not released.
- **Classic IMU gesture spotting** (Junker et al., 2008) uses the same two stages as this design: pick candidate segments from natural breaks in the motion, then classify them.
- **Ward, Lukowicz and Tröster (2005)** name the core difficulty. In continuous spotting, the "nothing happening" class makes up most of the signal and is hard to model.
- **Sign-language recognition** calls the moves between signs *movement epenthesis*. Models for each pair of signs grow with the square of the vocabulary, so the field handles the moves generally (Yang, Sarkar and Loeding, 2010). Gesture interfaces call the wider issue the *Midas touch* problem: every motion can look like a command.
- **TensorFlow's magic-wand example tried both designs.**
  - The original ran a 20 KB CNN over the live 25 Hz accelerometer stream. It averaged the last 5 predictions against a 0.8 threshold, and had a "no gesture" class.
  - The later version splits strokes "by times when the wand is kept still. These pauses act like spaces between words." It draws each stroke as an image, and suggests about ten recordings to train each new gesture. That is this design.
  - Neither page says why the approach changed.
- **`docs/Comparison of candidate on device gesture models.docx`** reaches the same recommendation: a cheap motion gate plus a small classifier.

## 4. Evidence From the First Participant Sessions

Two sessions were recorded with the participant app on 2026-12-11: `20261211-033841` and `20261211-034927`.
- One adult participant, still learning the app.
- Firmware 2.3.9, with the detector settings in §1.
- The spell list of the time, including Lumos, Nox, Expelliarmus and Wingardium Leviosa. §8 explains why it changed; those casts are now kept as "not a spell" examples.
- 94 captures and 48 judgements (44 single casts, 4 back-to-back pairs).

This is one person, so treat the results as direction, not proof. §4.5 explains how the numbers were made.

### 4.1 Over a third of captures were handling motion

Of the 94 captures, 52 were casts the participant judged and 6 were real casts the app never got a judgement for (§4.5). **The other 36 (38%) were handling motion.** The normalizer accepted 34 of the 36, so the classifier would have had to reject them.

| What the participant was doing | Captures |
| --- | --- |
| Moving the wand during a spell's demo | 11 |
| Picking the wand up | 8 |
| Handling tasks: put down and pick up, scratch, pocket, look | 7 |
| Moving it after a cast, e.g. lowering it after Lumos | 6 |
| Answering questions, the figure-8 decoy, adjusting the grip | 4 |

### 4.2 Simple rules don't separate them

A stricter aiming rule was tested: start only if the wand was resting inside the cone, rather than swinging into it. It would remove 7 of the 36. It would also block 3 of the 58 real casts, all Nox started from 74–79° pitch. It is now rule 2 in §7. Most handling motion looks like the start of a spell to any simple threshold, so telling the two apart has to be learned, or designed out (§7, §8).

### 4.3 Single casts: boundaries were rarely the problem

13 single casts were not judged good. In every one, the capture held the whole motion. Only 3 were boundary failures:

| Cause | Casts |
| --- | --- |
| Boundary failure (below) | 3 |
| Weak or small motion: paths of 0.47 and 0.77 rad and one under 0.35, against 1.1–1.7 for good Expelliarmus casts | 3 |
| Path a normal length, but the shape off | 1 |
| A positioning move caught instead of the spell (a lowering before Lumos, a raise before Nox); see §7 | 2 |
| Clean capture; the participant chose "redo" or "I messed up" | 4 |

The three boundary failures:
- **A slow lead-in merged with the spell.** A 1-second raise before a Lumos stroke became part of the capture.
- **A pause under 250 ms inside a spell.** A first motion, a pause and then the real Nox stroke became one capture.
- **An early trigger.** A small twitch started a capture, which ended at a 300 ms pause and was rejected as `arc_too_small`. The real Expelliarmus followed 0.2 s later as a separate capture, which the app ignored because it had already moved on. This is the "triggers too early and misses the real attempt" problem noticed in testing. The app now collects every capture after "Cast!" (§4.6).

Better boundaries would fix those three, but not the other ten.

### 4.4 Back-to-back casting failed

All 4 attempts at Lumos then Wingardium Leviosa failed: 1 judged "the wand messed up", 3 "I messed up". On the first try, the pause at the top of Lumos was under 250 ms, so Lumos ran into the next motion. The wand made three captures for two spells, and the last one hit the 3 s limit.

### 4.5 Method

**Data.** Session folders on the server are `data/sessions/<person>/<session>/`. Each holds:
- `events.jsonl`, the app's timeline;
- `captures/NNNN.json`;
- `stream.bin`, in 64-byte records using the `RECORD` layout in [tools/detector.py](../tools/detector.py), including the wand's smoothed energy and detector state.

**Definitions:**
- **Judged:** a `judgement` event names the capture (`capture`, or `captures` for pairs).
- **Unjudged captures** were sorted by the app step and prompt on screen when they arrived. Six were counted as real casts:
  - one 0.2 s after a rejected early trigger;
  - two cast just before a session ended;
  - one left unjudged when the page was hidden and resumed;
  - one retry before judging;
  - the third capture of a back-to-back attempt.
- **Path length:** `total_arc_rad` in the capture.
- **Boundaries:** checked by plotting the recorded energy and state around each capture. A capture "held the whole motion" when the energy was below the stop threshold both before the trigger and after the end.
- **Swung into the cone:** some reading in the 0.5 s before the first `ACTIVE` reading had a pitch outside −45° to +65°.

The analysis scripts were one-offs and are not in the repo. [tune_detection.py](../tools/tune_detection.md) now reads the same sessions for the detector settings, and the offline evaluation in §10 should replace the rest.

### 4.6 Judging: ask what people did, not whose fault it was

8 of the 52 judged captures didn't match what the data showed. Four were positioning moves the wand caught instead of the spell; the participant marked two of them "good", which teaches the model that an upward stroke is Nox. Three were weak Expelliarmus casts, captured whole but peaking at 1.5–1.9 energy against 4.6–6.6 for good ones. The old question, "did it work?", has two readings: "did you cast it right?" and "did the wand catch it right?". People answer the first honestly; nobody can see the second.

So the app now asks what the person did, and works out what the wand did itself ([data_collection.md §4.3](data_collection.md#43-judging-a-cast)):
1. It collects every capture after "Cast!" until the wand has rested for 1.5 s, with a click on the PC when recording starts and stops.
2. It compares each capture with every spell and asks one question, depending on whether the cast matches the spell asked for, another spell matches better ("That looked like Alohomora. What happened?"), or nothing matches.
3. Each answer maps to one use of the data, and doubtful answers go to a review queue on the admin page. A short undo window covers mistaps.

## 5. Pros and Cons

| | Detector + normalizer + classifier (current) | Continuous streaming model |
| --- | --- | --- |
| **Data needed** | 30–50 casts per spell plus `negative` captures; the app already collects both | Spells at every speed and size, plus hours of everyday handling, recorded and labelled |
| **Speed, size and angle variation** | Removed by the normalizer, by design | Learned from data and augmentation, so it needs a bigger model and more data |
| **Rejecting non-spells** | A few hundred decisions an hour. Every rejected capture is training data in exactly the form the classifier sees | 100,000+ decisions an hour (one every 20–30 ms), so the error per decision must be tiny. That's why wake-word work counts false accepts per hour |
| **Pauses, wind-ups, back-to-back spells** | The weak spot (§4.3, §4.4) | A strength, if trained on examples of them |
| **Delay** | Spell reported about 180 ms after the wand stops (§7) | Can fire before the wand stops, but often has to wait anyway: the first part of a spell can look like a whole other motion |
| **Compute** | ~35,000 multiply-adds per candidate, about 1 ms or less | A streaming model only processes the newest step, so even 30–50 runs a second take a few percent of one core |
| **Power** | Negligible next to Wi-Fi in the ~51 mA awake drain | Also negligible. The CPU is already awake at 100 Hz for the detector, and the BNO085 gates deep sleep either way |
| **Memory** | ~4.5k parameters, 36 KB tensor arena | A wake-word-sized model fits (microWakeWord's example needs a ~23 KB arena); weights stay in flash, and the board has PSRAM |
| **Debugging and tuning** | Each capture has a status, a picture and a judgement | A probability curve and thresholds; hard to see why it fired |
| **Fit with existing tools** | The app, [tune_detection.py](../tools/tune_detection.md) and the capture format all work in segments | Each spell's start and end must be marked in the stream. Judged captures are a starting point, but misses and merged spells need hand-marking |

## 6. Recommendation: A Staged Hybrid

1. **Train the classifier with a strong `negative` class.** [Training](training_and_deployment.md) plans one with 2–3× as many samples as any spell. The sessions show where to get them: the app records handling captures, positioning moves and its "not a spell" shapes, and casts of retired spells count too. Label them by the app step on screen, then check them by eye, because some demo-time captures may be practice casts. This deals with the biggest problem in §4.
2. **Treat the detector's cut as a proposal.** Let the classifier score a few versions of each capture and keep the most confident, or reject them all:
   - the capture as cut;
   - with the lead-in trimmed;
   - merged with the next motion, after a pause shorter than about 0.5 s;
   - for a long capture, split at its quietest point.

   This targets the boundary failures in §4.3 and §4.4. Each extra try should cost a few milliseconds (an estimate until a trained model's run time is logged). The only added wait is the merge check: up to ½ s, and only after an uncertain capture that would otherwise fizzle. Cutting `STILL_MS` (§7) saves more than that.
3. **If that isn't enough, add a tiny learned "is a spell in progress?" model.** It would run only while the detector sees motion. That is the Hey Siri / Duo Streamers pattern at wand scale, and the normalizer and classifier still make the final call.
4. **Go fully continuous only once hours of everyday handling are recorded.** For example, add a background mode in which the wand streams while people play normally.

The detector's settings (thresholds, `STILL_MS`) stay tunable from the data with [tune_detection.py](../tools/tune_detection.md) throughout.

## 7. Positioning Moves

The wand records the moves people make to get it into position before a spell and to bring it back after one. Nothing tells them apart from spells, and straight-stroke spells such as Lumos and Nox have exactly their shape: the sessions had 14 positioning moves shaped like Lumos or Nox (8 lowerings after Lumos, 6 raises before Nox), against 15 good Lumos and Nox casts. Retiring those spells (§8) removes the worst overlap. These rules, none of which names a spell, deal with the rest.

1. **Arm only when ready** (built). The wand arms only once it's held still inside the aiming cone, and the IMU classes it as in hand: after a pickup, and after a spell. A spell that ends outside the cone (a Lumos-like stroke to 70°) leaves the wand waiting, yellow with the status lights on, until it is brought back, so lowering it is just the way back.
2. **Check the aiming cone where the motion began** (built). The cone used to be checked when the energy crossed 1.0, which is mid-swing, so lowering the wand from 70° passed the check on its way through 64°. Now it is checked at the last still reading before the motion.
3. **Spells are crisp.** Every good cast peaked above 3.5 energy, and most positioning moves stayed below 2.7. One fixed floor is too blunt (one probable real Nox peaked at 2.8), so let the classifier see speed, which the normalizer throws away today, and learn how crisp each spell must be.
4. **A capture followed within ½ s by a spell is a positioning move.** This needs the detector to hold a result briefly, so use it only if rules 1–3 aren't enough.

Replayed over the two sessions of §4 with [tune_detection.py](../tools/tune_detection.md) (a positioning move is a detection during a cast that isn't the capture the person judged, or one between tasks):

| Detector | Casts caught | False spells while handling | Positioning moves (during a cast + between tasks) |
| :--- | :---: | :---: | :---: |
| Before rules 1 and 2 | 49 of 56 | 8 | 34 (15 + 19) |
| **Rules 1 and 2, ready = the aiming cone (−45° to +65°): built** | 48 of 56 | 6 | 27 (10 + 17) |
| Rules 1 and 2, ready = −15° to +55° (the search's best on these sessions) | 42 of 56 | 3 | 13 (5 + 8) |

The one cast the built rules lose is a Nox started from 74°, above the cone. The narrower ready band removes far more, but it loses casts that started high or low straight after a spell or a raise, mostly Nox started from 56–58°. The six spells start at the top (Avada Kedavra, Alohomora, Petrificus Totalus) or the bottom (Expecto Patronum, Arresto Momentum) of their shapes, so a narrow band could block them the same way. The pilot therefore uses the cone as the ready band, and its sessions decide how far to narrow it (`tune_detection.py --search rules`; the limits are `READY_PITCH_MIN_DEG` and `READY_PITCH_MAX_DEG` in `gesture_task.cpp`).

**After a wake from deep sleep.** The IMU's gravity estimate restarts at every wake. When the wake was a pickup, it takes 2.5–3.5 s to catch up, and meanwhile the linear acceleration reads 1–4 m/s² with the hand still, while the rotation is right ([Hardware Design §7, *Wake to armed*](hardware_design.md#tier-2-lying-still-anywhere--wake-on-motion-deep-sleep)). That alone is an energy of 0.5–2: enough to keep the wand from arming (below 0.45) and, once armed, to start a false spell (above 1.0). Since 2.4.6, after a wake by motion the detector judges motion by the rotation part of the energy alone until the linear-acceleration part has stayed below 0.45 for 180 ms, which happens 2.5–3.5 s after the wake; then it uses the whole energy again. Other boots are unchanged, and the recorded sessions (the wand doesn't sleep while streaming) replay as before.

Arming on rotation alone **at all times** was also tried on the recorded sessions (`tune_detection.py --set arm_gyro=1`). A typical pickup armed in 1.0 s instead of 2.4 s, because the hand moving the wand into position without turning it no longer counts, and casts caught stayed at 79 of 87. But false spells rose from 12 to 14, both from picking the wand up and setting it down. It stays a candidate for the pilot data to decide.

**Tuning from the data.** The longest pause inside any of the 29 good casts in the first sessions was 130 ms. Up to firmware 2.4.0 the wand waited for 250 ms below a fixed energy of 0.45, which came to a median of 280 ms after the motion stopped.

The first session with the six spells showed a second problem. Avada Kedavra is fast (peak energy 5–8), and the slow return afterwards stays at 0.5–1.6, above 0.45. Two of its casts ran into the 3 s limit and were thrown away, and a raise before the Z often merged into the cast. Firmware 2.4.1 therefore ends a spell when the energy stays below 15 % of the spell's peak (or 0.45, if higher) for 180 ms. Replayed on that session (30 casts), counting a cast as whole when its capture holds the whole fast part:

| `STOP_REL` | `STILL_MS` | Whole / cut off at 3 s / split in two | Median time after the fast part |
| :---: | :---: | :---: | :---: |
| 0 (2.4.0) | 250 | 28 / 2 / 0 | 430 ms |
| 0.15 | 250 | 30 / 0 / 0 | 245 ms |
| **0.15 (2.4.1)** | **180** | **29 / 0 / 1** | **180 ms** |
| 0.15 | 150 | 28 / 0 / 2 | 150 ms |

The one split at 180 ms is a very hard Avada Kedavra (peak 15.6) whose last 50 ms became a separate capture. The first sessions catch 40 of 42 casts whole at every one of these settings. [tune_detection.py](../tools/tune_detection.md) searches these settings against the collector's sessions; change them again once more people have recorded.

**Voice** is the films' own answer ("Lumos" and "Nox" sound nothing alike), and Espressif's ESP-SR runs offline voice commands on the S3. It needs a microphone, more power and much more work, so it stays in reserve.

## 8. Spell Vocabulary

The spells were chosen for how well the wand can tell them apart, from each other and from handling. They come from the two pages of `docs/A beginner's guide to wand motions*.png`. The rules:

- **No straight strokes,** and no shape that is half a straight stroke: they look like positioning moves.
- **No spell that is another spell reversed, mirrored or a piece of it.**
- **At most one spell from each family** of shapes (circles, triangles, waves, arches).
- **Start where the wand points when it's ready, and go up or around from there, never down first** (spell list 3, Dec 2026). Held pointing forward, you can't comfortably cast down, so people raised the wand to the top of a spell first, and the wand recorded the raise. In the first new participant's session, 6 of 13 Avada Kedavra casts went wrong that way: paused at the top, the raise was caught on its own, and the wand wouldn't arm up there (66–70°, above the 65° aiming cone), so the bolt was missed; not paused, the raise joined the bolt. Telling the raise apart from a spell's first stroke is out of reach for the detector, so the spells were changed instead. A spell that starts at the bottom must not begin with a straight upward stroke, which is exactly what a raise looks like. Ending high is fine: the wand doesn't arm above the cone, so bringing it back down isn't caught.

| Spell | Shape | Closest recorded non-spell motion | Most like |
| :--- | :--- | ---: | :--- |
| Expecto Patronum | Counter-clockwise circle from the bottom | 0.21 | Specialis Revelio mirrored, 0.61 |
| Avada Kedavra | Lightning bolt drawn **upward**, with **wide** zigzags | 0.37 | Petrificus Totalus, 0.55 |
| Arresto Momentum | Tall M from the bottom left | 0.21 | Alohomora, 0.57 |
| Alohomora | Tall oval from the bottom, clockwise, twice round (the guide's Reparo, reversed) | 0.44 | Specialis Revelio looks like its first ⅔, 0.40 |
| Petrificus Totalus | Across to the right, then a long diagonal up and back to the left (the guide's Stupefy, reversed and mirrored) | 0.32 | Avada Kedavra, 0.55 |
| Specialis Revelio | Spiral outward from the centre, clockwise | 0.57 | Looks like the first ⅔ of Alohomora, 0.40 |

The distances come from [spell_vocabulary.py](../tools/spell_vocabulary.md) run on the sessions recorded up to Dec 2026 (183 motions that weren't casts of the spell). 0 is the same path. The new shapes were chosen by screening every guide shape forwards, reversed, mirrored, and reversed and mirrored, keeping those that dip no more than 15 % of their height below their start and don't begin with a straight upward stroke, then taking the set furthest apart: its closest pair is 0.50, against 0.51 for the spells it replaced. Good casts sat 0.02–0.56 from their own spell, so two shapes closer than about 0.4 risk being confused. The list itself, with each shape's points and the class order, is [collector/static/spells.json](../collector/static/spells.json); the firmware, training and tests all check against it.

**What to watch:**
- **Arresto Momentum** had 3 recorded handling motions within 0.3, the nearest at 0.21. It is the first spell to replace if it misfires.
- **Avada Kedavra** must be drawn wide, as in the guide's own picture. Drawn upward, none of the recorded motions comes within 0.3, but 19 come within 0.45: watch it for false spells.
- **Alohomora and Specialis Revelio** both turn clockwise (0.40 as a piece). Watch their confusion once real casts exist.
- **Specialis Revelio** breaks the start-at-the-bottom rule a little: it starts in the centre, so its outer turn dips about half its height below the start. It is kept because it is the most distinct shape there is.
- **Rough shapes:** the guide shapes were transcribed by eye, and real casts land further from clean drawings than the drawings suggest. Before family and friends record, run a short pilot (each spell about five times, by two or three people) and rerun the screen.
- **Retired:** Lumos and Nox (straight strokes), Wingardium Leviosa (real casts landed 0.21 from Arresto Momentum), and Expelliarmus (it looked like the end of the old Alohomora). Their recorded casts are kept as "not a spell" examples. Some spells with a great Home Assistant fit, such as Silencio for mute or Ascendio for blinds, failed the straight-stroke rule.

Six spells are a start. Add more only once these work well, and screen any new shape with the same tool first; [tools/spell_candidates.json](../tools/spell_candidates.json) holds 25 more guide shapes.

**Home Assistant.** A spell acts on the house, not the wand, and the wand can't know the house's state. So automations should set a state ("lights off", "music paused") rather than toggle one; then a repeated or doubtful cast does no harm. Keep costly actions, such as unlocking or disarming, behind a condition. Examples are in [training_and_deployment.md](training_and_deployment.md#c3-example-home-assistant-automations).

## 9. Feedback: What a Cast Looks and Feels Like

Feedback follows the films. A cast has three outcomes:

| The wand decides | You see and feel |
| :--- | :--- |
| A spell it recognizes | That spell's effect |
| A deliberate cast it can't read (the best guess is a spell, but not surely enough) | A fizzle: dim sparks at the tip and a weak sputter |
| Anything else: positioning moves, handling, "not a spell" | Nothing |

This fits the sessions: too-short and too-small captures were only 4 of 94, so most captures the classifier can't read should be real casts done wrong. Handling and positioning moves must land in class 0, which shows nothing. How often they fizzle instead is one of the numbers to measure (§10).

- **Effects leave the wand.** The spell acts on the house, so each effect runs from the hand to the tip and ends there. Each spell has its own light and vibration; the table is in [hardware_design.md §6.1](hardware_design.md#61-effects-and-signals-everyday-use).
- **The wand is dark otherwise.** Status colors break the illusion, so they show only in capture builds and with `WAND_STATUS_LIGHTS`, for data collection and debugging. The low-battery blink stays.
- **"Couldn't reach the house"** has its own signal, two slow blue blinks after the effect, so a spell that played but changed nothing isn't a mystery.
- **The detector pauses while an effect plays.** The motor shakes the IMU, and nobody casts mid-spell in the films either.
- **Haptics need a real driver.** A coin motor smears crisp effects, so the custom PCB uses an LRA and a DRV2605L ([hardware_design.md §6.3](hardware_design.md#63-haptics-why-a-drv2605l-and-an-lra-on-the-custom-pcb)).
- **Sound is optional:** a phone-style microspeaker with an I2S amplifier, or the house's own speakers through Home Assistant ([hardware_design.md §6.4](hardware_design.md#64-sound-optional-speaker)). Make or license the sounds; don't take them from the films.

The firmware is [main/spell_feedback.cpp](../main/spell_feedback.cpp). The options are `WAND_FIZZLE` and `WAND_STATUS_LIGHTS`, under **Magic Wand Feedback** in `menuconfig`.

## 10. Deciding by Measurement

Build an offline evaluation that replays recorded sessions through each option: today's detector, the rules in §7, the proposals in §6, and a continuous model once one exists. Report the same numbers for each:

- spells caught, per spell;
- wrong spell reported;
- false spells per hour of handling;
- delay from the end of the motion to the result.

The app saves the full 100 Hz stream with its timeline, so every option can be compared on the same recordings without collecting again. [tune_detection.py](../tools/tune_detection.md) already does this for the detector settings. The one number the current sessions can't give is false spells per hour of normal play, because they are mostly casting. That needs the background mode.

## 11. Other Findings From the Same Sessions

- **Mislabels.** Two captures judged "good" Nox were really the raise before Nox (first session, captures 0029 and 0034, distance 1.7 from Nox). Mislabels teach the classifier the wrong thing. The app's new questions (§4.6) catch this case: when another spell matches much better, it asks what happened.
- **Wi-Fi.** The second session lost 778 readings and the wand dropped off Wi-Fi 4 times. One cast was missed because of it.

## 12. References

- Apple Machine Learning Research, "Hey Siri: An On-device DNN-powered Voice Trigger for Apple's Personal Assistant" (2017): https://machinelearning.apple.com/research/hey-siri
- microWakeWord: https://github.com/OHF-Voice/micro-wake-word
- ESPHome `micro_wake_word` component: https://esphome.io/components/micro_wake_word/
- Home Assistant, "On device wake word on ESP32-S3 is here" (2024): https://www.home-assistant.io/blog/2024/02/21/voice-chapter-6/
- Rybakov et al., "Streaming keyword spotting on mobile devices", Interspeech 2020: https://arxiv.org/abs/2005.06720
- Zhu et al., "Duo Streamers: A Streaming Gesture Recognition Framework" (2025): https://arxiv.org/abs/2502.12297 (copy in `docs/`)
- Junker, Amft, Lukowicz and Tröster, "Gesture spotting with body-worn inertial sensors to detect user activities", *Pattern Recognition* 41(6), 2008: https://doi.org/10.1016/j.patcog.2007.11.016
- Ward, Lukowicz and Tröster, "Gesture spotting using wrist worn microphone and 3-axis accelerometer", sOc-EUSAI 2005: https://eprints.lancs.ac.uk/id/eprint/42397/1/WLT05eusai.pdf
- Yang, Sarkar and Loeding, "Handling movement epenthesis and hand segmentation ambiguities in continuous sign language recognition using nested dynamic programming", *IEEE TPAMI* 32(3), 2010; Yang's dissertation: https://digitalcommons.usf.edu/etd/574
- Jacob, "The use of eye movements in human-computer interaction techniques: what you look at is what you get", *ACM TOIS* 9(2), 1991 (the Midas touch problem)
- Espressif ESP-SR speech commands on the ESP32-S3: https://docs.espressif.com/projects/esp-sr/en/latest/esp32s3/speech_command_recognition/README.html
- TensorFlow Lite Micro magic wand, original: https://github.com/tensorflow/tensorflow/tree/v2.4.0/tensorflow/lite/micro/examples/magic_wand
- TensorFlow Lite Micro magic wand, later version: https://github.com/tensorflow/tflite-micro-arduino-examples/tree/main/examples/magic_wand and https://petewarden.github.io/magic_wand/
