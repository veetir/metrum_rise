// SPDX-License-Identifier: GPL-3.0-or-later
/**
 * `node web.mjs build`: the module and the native tool.
 * `node web.mjs check PACKS SAVE...`: the same hours natively and as WebAssembly, the whole city compared.
 * `node web.mjs orders PACKS SAVE ORDERS.json`: the same orders, `[[frame, question], ...]`, both ways, compared.
 * `node web.mjs time PACKS SAVE...`: load, minute times and memory.
 * `node web.mjs put DIR PACKS SAVE`: the three files a page loads.
 * SAVE is a game save (a copy) or its `.tables`; PACKS is `metrum-web packs`' text (README.md).
 */
import { execFile, execFileSync } from 'node:child_process';
import { copyFileSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { basename, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { promisify } from 'node:util';
import { open } from './city.mjs';

const here = fileURLToPath(new URL('.', import.meta.url));
const target = join(here, 'target');
const module = join(target, 'wasm32-unknown-unknown/release/metrum_rise_web.wasm');
const tool = join(target, 'release/metrum-web');
const work = join(target, 'cities');
const HOUR = 60 * 60; // frames at 1x

const cargo = (...args) => execFileSync('nice', ['-n', '15', 'cargo', 'build', '--offline', '--release', ...args], {
  cwd: here, stdio: 'inherit', env: { CARGO_BUILD_JOBS: '4', ...process.env },
});
const run = promisify(execFile);

/** Hours of a city at a speed: slow frames are drawn ones, fast ones reach the daily close. */
const DAYS = [{ speed: 1, frames: HOUR / 2 }, { speed: 32, frames: 26 * HOUR / 32 }];

async function check(packs, save, file) {
  const orders = file ? JSON.parse(readFileSync(file, 'utf8')) : [], name = basename(save, '.sqlite'), at = (end) => join(work, `${name}.${end}`);
  await run(tool, ['tables', save, at('tables')]);
  for (const { speed, frames } of file ? [{ speed: 1, frames: orders.at(-1)[0] + 1800 }] : DAYS) {
    const wasm = async () => {
      const city = await open(module, at('tables'), packs);
      city.speed(speed);
      let done = 0;
      for (const [frame, question] of orders) { city.step(frame - done); done = frame; city.ask(...question); }
      // Only here are the pieces read, so that reading them can be seen to change nothing.
      for (let left = frames - done; left > 0; left -= 600) {
        while (city.piece());
        city.step(Math.min(left, 600));
      }
      const { day, minute, residents, money } = city.state();
      writeFileSync(at('wasm.tables'), city.save());
      return `day ${day} minute ${minute.toFixed(1)}, ${residents} residents, money ${money}`;
    };
    // The native run goes on in its own process meanwhile.
    const native = run(tool, ['run', save, packs, `${speed}`, `${frames}`, at('native.tables'), ...file ? [file] : []]);
    const end = await wasm();
    await native;
    const same = await run(tool, ['compare', at('native.tables'), at('wasm.tables')]).catch((error) => error);
    if (same.stderr) process.exitCode = 1;
    console.log(`${name} at ${speed}x, ${frames} frames to ${end}: ${(same.stderr || same.stdout).trim().replaceAll('\\n', '\n  ')}`);
  }
}

const median = (times) => times.toSorted((a, b) => a - b)[times.length >> 1];

async function time(packs, save) {
  const name = basename(save, '.sqlite');
  let tables = save;
  if (save.endsWith('.sqlite')) await run(tool, ['tables', save, tables = join(work, `${name}.tables`)]);
  const city = await open(module, tables, packs);
  const { residents, buildings, middle } = city.state(), [x, y, z] = middle();
  city.look([x, y + 350, z]);
  console.log(`${name}: ${residents} residents, ${buildings} buildings, loaded in ${city.loadMs.toFixed(0)} ms, ${city.megabytes().toFixed(0)} MiB`);
  const kinds = new Map();
  for (;;) {
    const start = performance.now(), piece = city.piece(), took = performance.now() - start;
    if (!piece) break;
    const of = kinds.get(piece.kind) ?? { times: [], words: 0 };
    of.times.push(took);
    of.words += piece.words.length;
    kinds.set(piece.kind, of);
  }
  for (const [kind, { times, words }] of kinds) console.log(`  ${kind}: ${times.length} pieces, ${(words / 2 ** 18).toFixed(1)} MiB, median ${median(times).toFixed(1)} ms, worst ${Math.max(...times).toFixed(1)}, all ${(times.reduce((a, b) => a + b, 0) / 1000).toFixed(1)} s`);
  const most = { cars: 0, people: 0 };
  // Seen from 350 m over the middle of the traffic, read every other frame as the page does.
  // At 1x eight seconds of the player's time, at 32x a whole day with its close, then slower until it keeps up.
  for (const [speed, count] of [[1, 480], [32, 2700], [16, 900], [8, 900], [4, 900]]) {
    city.speed(speed);
    const frames = [], minutes = [], end = performance.now() + 60_000;
    let minute = 0, crossed = city.state().minute;
    while (frames.length < count && performance.now() < end) {
      const start = performance.now();
      city.step(1);
      const now = frames.length % 2 ? city.state() : undefined, took = performance.now() - start;
      frames.push(took);
      minute += took;
      if (!now) continue;
      for (const who in most) most[who] = Math.max(most[who], now[who]);
      const passed = (now.minute - crossed + 1440) % 1440;
      if (passed >= 1) {
        minutes.push(minute / passed);
        [minute, crossed] = [0, now.minute];
      }
    }
    const share = frames.reduce((a, b) => a + b, 0) / (frames.length * 1000 / 60);
    const ms = (value) => value.toFixed(value < 10 ? 2 : 0), late = frames.filter((took) => took > 1000 / 60).length;
    console.log(`  ${speed}x, ${frames.length} frames: a minute ${ms(median(minutes))} ms, worst ${ms(Math.max(...minutes))}; a frame ${ms(median(frames))} ms, worst ${ms(Math.max(...frames))}, ${late} over 16.7; the thread is busy ${(share * 100).toFixed(1)}%`);
    if (speed > 1 && share < 1) break;
  }
  console.log(`  at most ${most.cars} cars and ${most.people} people in view, ${city.megabytes().toFixed(0)} MiB`);
}

const [command, packs, ...saves] = process.argv.slice(2);
mkdirSync(work, { recursive: true });
if (command === 'build') {
  cargo('--target', 'wasm32-unknown-unknown');
  cargo('-p', 'metrum_rise_web_tool');
} else if ((command === 'check' || command === 'time') && saves.length) {
  for (const save of saves) await (command === 'check' ? check : time)(packs, save);
} else if (command === 'orders' && saves.length === 2) {
  await check(packs, ...saves);
} else if (command === 'put' && saves.length === 2) {
  const [text, save] = saves;
  mkdirSync(packs, { recursive: true });
  copyFileSync(module, join(packs, 'metrum.wasm'));
  copyFileSync(text, join(packs, 'packs.json'));
  await run(tool, ['tables', save, join(packs, 'city.tables')]);
} else {
  console.error('node web.mjs build | check PACKS SAVE... | orders PACKS SAVE ORDERS | time PACKS SAVE... | put DIR PACKS SAVE');
  process.exitCode = 2;
}
