// SPDX-License-Identifier: GPL-3.0-or-later
/**
 * `node wide.mjs`: fails on every place of the game's code that puts 64 bits into a `usize`,
 * which WebAssembly has only 32 of, unless `wide.txt` says why that place may.
 * A line of `wide.txt` is the file, the line of code as it stands, and the reason, tabs between.
 */
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const here = fileURLToPath(new URL('.', import.meta.url));
// The game's packages are not of this workspace, and `cargo clippy` would pass them by.
const { stdout, stderr, status } = spawnSync('nice', ['-n', '15', 'cargo', 'check', '--offline', '--release',
  '--target', 'wasm32-unknown-unknown', '--target-dir', 'target/wide', '--message-format=json'],
{ cwd: here, encoding: 'utf8', maxBuffer: 2 ** 30, env: { CARGO_BUILD_JOBS: '4', ...process.env,
  RUSTC_WRAPPER: 'clippy-driver', CLIPPY_ARGS: '-Aclippy::all__CLIPPY_HACKERY__-Wclippy::cast_possible_truncation__CLIPPY_HACKERY__' } });
if (status !== 0) {
  for (const line of stdout.split('\n').filter(Boolean)) if (JSON.parse(line).message?.level === 'error') console.log(JSON.parse(line).message.rendered);
  throw new Error(stderr.slice(-300));
}

const found = new Map();
for (const line of stdout.split('\n').filter(Boolean)) {
  const { message } = JSON.parse(line);
  if (message?.code?.code !== 'clippy::cast_possible_truncation' || !/`[iu](64|128)` to `[iu]size`/.test(message.message)) continue;
  const at = message.spans.find((span) => span.is_primary);
  const file = at.file_name.replace(/^.*\/rust\//, '').replace(/^\.\.\//, '');
  found.set(`${file}\t${at.text.map(({ text }) => text.trim()).join(' ')}`, `${file}:${at.line_start}`);
}
const listed = new Set(readFileSync(new URL('wide.txt', import.meta.url), 'utf8').split('\n')
  .filter((line) => line && !line.startsWith('#')).map((line) => line.split('\t').slice(0, 2).join('\t')));
if (found.size === 0) throw new Error('the check saw no cast at all: it no longer works');
let wrong = 0;
for (const [place, line] of found) if (!listed.has(place)) { wrong++; console.log(`not in wide.txt: ${line}\t${place.split('\t')[1]}`); }
for (const place of listed) if (!found.has(place)) { wrong++; console.log(`no longer there, take it out of wide.txt: ${place}`); }
console.log(`${found.size} casts of 64 bits to usize, ${wrong} wrong`);
process.exitCode = wrong ? 1 : 0;
