/** Best result per mission, kept in the browser: { [missionId]: { score, stars } }. */
const KEY = 'drone_sim_missions';

let records = {};
try {
  records = JSON.parse(localStorage.getItem(KEY)) ?? {};
} catch {
  // private mode or damaged data: start empty
}

export const bestOf = (id) => records[id] ?? null;

/** @returns {boolean} true when this beats an earlier result */
export function saveResult(id, score, stars) {
  const old = records[id];
  if (old && old.score <= score) return false;
  records[id] = { score, stars };
  try {
    localStorage.setItem(KEY, JSON.stringify(records));
  } catch {
    // the record still counts until the page is closed
  }
  return Boolean(old);
}
