// The curriculum (docs/data_collection.md §5): what each person does over
// 2-3 sessions, and which task comes next. Progress is a count per task id,
// saved with the person, so a new session continues where the last stopped.

export const CURRICULUM_VERSION = 1;
export const GUIDED_REPS = 3;
export const MEMORY_REPS = 7;
export const FREE_REPS = 2; // per spell
export const PAIRS = 4;
export const STILL_REPS = 3;
export const BADGE_AFTER = 3; // good from-memory casts that earn a spell's badge
const OTHER_EVERY = 3; // an everyday/pointing/doodle task after this many spell tasks

export const HANDLING = [
  { id: "pickup_setdown", n: 4, icon: "🤲", text: "Put the wand down on the table, then pick it up again." },
  { id: "hand_over", n: 2, icon: "🔁", text: "Pass the wand to your other hand, then back again." },
  { id: "walk", n: 3, icon: "🚶", text: "Walk across the room and back, holding the wand." },
  { id: "pocket", n: 2, icon: "👖", text: "Put the wand in a pocket or a bag, then take it out again." },
  { id: "twirl", n: 2, icon: "🌀", text: "Twirl the wand in your fingers." },
  { id: "talk", n: 3, icon: "🗣️", text: "Tell a short story out loud, waving the wand as you talk." },
  { id: "look", n: 2, icon: "🔍", text: "Look at the wand closely, turning it in your hand." },
  { id: "scratch", n: 2, icon: "💁", text: "Scratch your head or push your hair back, still holding the wand." },
];

export const POINTING = [
  { id: "lamp", n: 1, icon: "💡", text: "Point the wand at a lamp, and hold it there for a moment." },
  { id: "screen", n: 1, icon: "📺", text: "Point the wand at this screen." },
  { id: "ceiling", n: 1, icon: "⬆️", text: "Point the wand at the ceiling." },
  { id: "floor", n: 1, icon: "⬇️", text: "Point the wand at the floor." },
  { id: "door", n: 1, icon: "🚪", text: "Point the wand at a door." },
  { id: "window", n: 1, icon: "🪟", text: "Point the wand at a window." },
  { id: "person", n: 1, icon: "🧑", text: "Point the wand at someone in the room (or a chair)." },
  { id: "feet", n: 1, icon: "🦶", text: "Point the wand at your feet." },
];

// Shapes that are not spells. None may look like a spell, or the person would
// be teaching the wand that the spell isn't one: a zigzag or an S looks like
// Avada Kedavra, a spiral or a square like Specialis Revelio, a tick or a wave
// like Petrificus Totalus, an M (an initial) like Arresto Momentum. These are
// all at least 0.6 from every spell (spells.js pathDistance); the figure 8 is 0.5.
export const NONSPELL = [
  { id: "doodle", n: 3, icon: "〰️", text: "Draw a squiggly doodle in the air." },
  { id: "letter_a", n: 1, icon: "🅰️", text: "Write the letter A in the air." },
  { id: "letter_z", n: 1, icon: "💤", text: "Write the letter Z in the air." },
  { id: "heart", n: 1, icon: "❤️", text: "Draw a heart in the air." },
  { id: "figure8", n: 2, icon: "♾️", text: "Draw a figure 8 in the air." },
  { id: "house", n: 1, icon: "🏠", text: "Draw a house in the air: a square with a pointed roof." },
  { id: "cross", n: 1, icon: "❌", text: "Draw a big X in the air." },
  { id: "swish", n: 3, icon: "💨", text: "Swish the wand any way you like." },
  { id: "poke", n: 2, icon: "👉", text: "Poke the air in front of you, twice." },
];

const OTHER = { handling: HANDLING, pointing: POINTING, nonspell: NONSPELL };

export const guided = (s) => `spell:${s}:guided`;
export const memory = (s) => `spell:${s}:memory`;
export const free = (s) => `free:${s}`;

// Every task id with its target count.
export function targets(spellOrder) {
  const t = { still: STILL_REPS, pair: PAIRS };
  for (const s of spellOrder) {
    t[guided(s)] = GUIDED_REPS;
    t[memory(s)] = MEMORY_REPS;
    t[free(s)] = FREE_REPS;
  }
  for (const [block, list] of Object.entries(OTHER)) for (const x of list) t[`${block}:${x.id}`] = x.n;
  return t;
}

export function emptyProgress() {
  return { v: CURRICULUM_VERSION, counts: {}, badges: [], sessions: 0, graduated: false };
}

export function fraction(progress, spellOrder) {
  const t = targets(spellOrder);
  let done = 0, total = 0;
  for (const [id, n] of Object.entries(t)) {
    total += n;
    done += Math.min(n, progress.counts[id] || 0);
  }
  return done / total;
}

function pickRandom(list) {
  return list[Math.floor(Math.random() * list.length)];
}

// Describes a task id for the app: {id, block, kind, spell?, item?}
export function describe(id) {
  if (id === "still") return { id, block: "still", kind: "still" };
  if (id === "pair") return { id, block: "pair", kind: "pair" };
  const [block, a, b] = id.split(":");
  if (block === "spell") return { id, block: `spell_${b}`, kind: b, spell: a };
  if (block === "free") return { id, block: "free", kind: "free", spell: a };
  return { id, block, kind: "other", item: OTHER[block].find((x) => x.id === a) };
}

// Chooses the next task. `session` is this session's scratch state
// ({sinceOther, lastSpell, skipped: Set}). Returns a task id, or null when the
// curriculum is complete.
export function nextTask(progress, spellOrder, session) {
  const t = targets(spellOrder);
  const left = (id) => (session.skipped.has(id) ? 0 : t[id] - (progress.counts[id] || 0));
  if (left("still") > 0) return "still";

  // A spell being learned keeps going until its guided reps are done.
  const learning = spellOrder.find((s) => (progress.counts[guided(s)] || 0) > 0 && left(guided(s)) > 0);
  if (learning) return guided(learning);

  const others = Object.entries(OTHER).flatMap(([block, list]) =>
    list.map((x) => `${block}:${x.id}`).filter((id) => left(id) > 0));
  const pickOther = () => {
    // The block with the most left, then a random task in it
    const byBlock = {};
    for (const id of others) (byBlock[id.split(":")[0]] ||= []).push(id);
    const block = Object.keys(byBlock).sort((a, b) =>
      byBlock[b].reduce((n, id) => n + left(id), 0) - byBlock[a].reduce((n, id) => n + left(id), 0))[0];
    session.sinceOther = 0;
    return pickRandom(byBlock[block]);
  };
  if (session.sinceOther >= OTHER_EVERY && others.length) return pickOther();

  const learned = spellOrder.filter((s) => left(guided(s)) <= 0);
  const fresh = spellOrder.find((s) => (progress.counts[guided(s)] || 0) === 0 && left(guided(s)) > 0);
  // A new spell once every learned spell has had a few from-memory casts
  if (fresh && learned.every((s) => (progress.counts[memory(s)] || 0) >= 3 || left(memory(s)) <= 0)) {
    session.sinceOther++;
    return guided(fresh);
  }
  const mem = learned.filter((s) => left(memory(s)) > 0);
  const freeLeft = learned.length === spellOrder.length ? spellOrder.filter((s) => left(free(s)) > 0) : [];
  const pairOk = learned.length >= 4 && left("pair") > 0;

  let pick = null;
  if (pairOk && Math.random() < 0.12) pick = "pair";
  else if (freeLeft.length && (!mem.length || Math.random() < 0.3)) pick = free(pickRandom(freeLeft));
  else if (mem.length) {
    // The learned spell with the fewest casts from memory, not the same as last time
    const pool = mem.length > 1 ? mem.filter((s) => s !== session.lastSpell) : mem;
    const fewest = Math.min(...pool.map((s) => progress.counts[memory(s)] || 0));
    pick = memory(pickRandom(pool.filter((s) => (progress.counts[memory(s)] || 0) === fewest)));
  } else if (fresh) pick = guided(fresh);
  else if (pairOk) pick = "pair";

  if (pick) {
    session.sinceOther++;
    return pick;
  }
  return others.length ? pickOther() : null;
}
