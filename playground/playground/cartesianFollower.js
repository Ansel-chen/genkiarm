// Keep only the latest drag target; do not build a motion backlog.
export function createCartesianFollower({ send, intervalMs = 100, onResult = () => {}, onError = () => {} }) {
  let latest = null, pending = false, timer = null, lastSent = 0, generation = 0;
  function schedule() {
    if (pending || timer || !latest) return;
    timer = setTimeout(flush, Math.max(0, intervalMs - (Date.now() - lastSent)));
  }
  async function flush() {
    timer = null; if (pending || !latest) return;
    const target = latest; latest = null; pending = true; lastSent = Date.now(); const token = generation;
    try { const result = await send(target); if (token === generation) onResult(result); }
    catch (error) { if (token === generation && !error.cancelled) onError(error); }
    finally { pending = false; schedule(); }
  }
  return {
    submit(xyz) {
      if (!Array.isArray(xyz) || xyz.length !== 3 || xyz.some(v => !Number.isFinite(v))) throw new Error('拖动目标无效');
      latest = [...xyz]; schedule();
    },
    cancel() { generation++; latest = null; if (timer) clearTimeout(timer); timer = null; },
  };
}
