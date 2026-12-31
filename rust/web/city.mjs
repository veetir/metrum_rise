// SPDX-License-Identifier: GPL-3.0-or-later
/** The module in Node, for the checks and timings: a city loaded, stepped, read and saved. */
import { readFile } from 'node:fs/promises';

// `State` in src/lib.rs: the head, then for cars and for people a count and `MOST` of 29 bytes each.
const HEAD = 32, MOVERS = 4 + 4096 * 29;
/** `Kind` in game/src/nodes/sim/headless/pieces.rs. */
const KINDS = ['land', 'names', 'buildings', 'roads', 'ground', 'yards', 'plants', 'things', 'parked', 'plots', 'shape', 'roadside', 'worked', 'felled', 'deposits'];
const text = (bytes) => new TextDecoder().decode(bytes);

/** An address above 2 GB leaves the module as a negative number. */
const place = (at) => at >>> 0;

export async function open(module, save, packs) {
  let why = '';
  const { instance: { exports: m } } = await WebAssembly.instantiate(await readFile(module), {
    page: { say: (at, len) => { why = text(new Uint8Array(m.memory.buffer, place(at), len)); } },
  });
  const calling = (call) => {
    try { return call(); } catch (error) { throw new Error(why || String(error), { cause: error }); }
  };
  const give = async (path) => {
    const bytes = await readFile(path);
    const at = place(m.room(bytes.length));
    new Uint8Array(m.memory.buffer, at, bytes.length).set(bytes);
    return [at, bytes.length];
  };
  const rooms = [...await give(save), ...await give(packs)];
  const start = performance.now();
  if (!calling(() => m.load(...rooms))) throw new Error(why);
  const loadMs = performance.now() - start;
  return {
    loadMs,
    speed: (times) => m.speed(times),
    look: (eye) => m.look(...eye),
    step: (frames) => calling(() => m.step(frames)),
    megabytes: () => m.memory.buffer.byteLength / 2 ** 20,
    state() {
      const at = place(m.state()), view = new DataView(m.memory.buffer);
      const u32 = (offset) => view.getUint32(at + offset, true);
      const mean = (axis) => {
        let sum = 0;
        for (let i = 0; i < u32(HEAD); i++) sum += view.getFloat32(at + HEAD + 4 + i * 12 + axis * 4, true);
        return sum / Math.max(u32(HEAD), 1);
      };
      return {
        /** The middle of the cars. */ middle: () => [mean(0), mean(1), mean(2)],
        minute: view.getFloat64(at, true), money: view.getFloat64(at + 8, true),
        day: u32(16), residents: u32(20), buildings: u32(24), cars: u32(HEAD), people: u32(HEAD + MOVERS),
      };
    },
    /** The next new or changed piece of the city, or none; its words stand until the next call. */
    piece() {
      const at = place(calling(() => m.piece()));
      if (!at) return undefined;
      const [kind, x, z, count, words] = new Int32Array(m.memory.buffer, at, 5);
      return { kind: KINDS[kind], x, z, words: new Uint32Array(m.memory.buffer, place(words), count) };
    },
    /** A question or an order, `[name, argument...]`, answered. */
    ask(...question) {
      const bytes = new TextEncoder().encode(JSON.stringify(question));
      const at = place(m.room(bytes.length));
      new Uint8Array(m.memory.buffer, at, bytes.length).set(bytes);
      const len = calling(() => m.ask(at, bytes.length));
      if (!len) throw new Error(why || `no answer to ${question[0]}`);
      return JSON.parse(text(new Uint8Array(m.memory.buffer, place(m.answer()), len)));
    },
    save() {
      const len = calling(() => m.save());
      if (!len) throw new Error(why);
      return new Uint8Array(m.memory.buffer, place(m.saved()), len);
    },
  };
}
