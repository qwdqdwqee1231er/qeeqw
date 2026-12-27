// Сохранение в IndexedDB. Если браузер её не даёт (приватный режим, встроенная страница), игра живёт на копии в памяти и честно об этом говорит
const mem = new Map(); let db = null; export let persistent = false;
const open = () => new Promise(ok => { try { const r = indexedDB.open('paradox45', 1); r.onupgradeneeded = () => r.result.createObjectStore('kv'); r.onsuccess = () => ok(r.result); r.onerror = r.onblocked = () => ok(null); setTimeout(() => ok(null), 2500); } catch { ok(null); } });
export async function init() { db = await open(); persistent = !!db; return persistent; }
export const get = k => new Promise(ok => { if (!db) return ok(mem.get(k)); try { const r = db.transaction('kv').objectStore('kv').get(k); r.onsuccess = () => ok(r.result); r.onerror = () => ok(mem.get(k)); } catch { ok(mem.get(k)); } });
export const set = (k, v) => new Promise(ok => { v = JSON.parse(JSON.stringify(v)); mem.set(k, v); if (!db) return ok(false); try { const t = db.transaction('kv', 'readwrite'); t.objectStore('kv').put(v, k); t.oncomplete = () => ok(true); t.onerror = t.onabort = () => ok(false); } catch { ok(false); } });
