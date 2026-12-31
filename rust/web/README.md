# The simulation for the browser

The game's own simulation as one WebAssembly file. No rule of the game is written twice: this
folder only builds it, feeds it and reads it. It is a workspace of its own: a build of the game
compiles nothing of it, and only `tables` is named in the game's `Cargo.lock`.

| Folder | What it is |
|---|---|
| `src` | the exports (below) over `City` in `../game/src/nodes/sim/headless.rs` |
| `tables` | stands in for `rusqlite`, which WebAssembly has no SQLite for: the tables of a save in memory, asked with the same statements |
| `tool` | `metrum-web`, native: turns saves and packs into what the module loads, runs a city as the module does, compares two |
| `godot-bindings` | godot-rust's own package, 0.4.5, changed in one place: it takes the header for 32 bits that the package brings along when the target is WebAssembly. Nothing of Godot is ever called |

## Commands

Needs Rust with the browser's target (`rustup target add wasm32-unknown-unknown`) and Node.

```
node web.mjs build                    the module and the native tool
node web.mjs check PACKS SAVE...      the same hours natively and as WebAssembly, every cell of the city compared
node web.mjs orders PACKS SAVE ORDERS a list of [frame, question] asked natively and as WebAssembly, compared
node web.mjs time PACKS SAVE...       load, a minute at 1x and a whole day at 32x, memory
node web.mjs put DIR PACKS SAVE       the three files a page loads
node wide.mjs                         fails where 64 bits are put into a usize
target/release/metrum-web packs OUT.json PACK...
target/release/metrum-web sites FOLDER PACK...   the building site of every building, for the page to draw
target/release/metrum-web tables SAVE OUT.tables a save or a map as the module loads it
target/release/metrum-web world MAP OUT          a new game on a map: OUT.sqlite, and OUT.f32 with every plant, six numbers each
```

A `PACK` is a folder with a `pack.toml`, or `stock:REPO` for the game's benchmark cities. `PACKS`
is the text written by `packs`. A `SAVE` is a copy, never the player's own.

## Exports

`room(bytes)` gives the page a place to write a file to; `load(save, bytes, packs, bytes)` takes
two of them. `check(save, bytes)` says whether `load` would take a save, and the city that runs goes
on. `speed(times)` sets the clock's speed, 0 pauses, `step(frames)` runs frames, sixty
to a second. `look(x, y, z)` says where the camera is: from then on only those within the game's draw
distance of it are read, since reading everyone costs a big city as much as its simulation. `state()` points at one block with the clock, the counts and everyone who is out
(`State` in `src/lib.rs`); it is always the same block, filled anew by each call. `piece()`
points at the next piece of the city that has changed, nearest to the camera first, or is null:
its kind, square and words (`../game/src/nodes/sim/headless/pieces.rs`). `ask(question, bytes)`
answers a JSON list, a name and what goes with it, with JSON at `answer()`
(`headless/answers.rs` names the questions). Those that change the city are asked the same way:
`road_*`, `zone_*`, `building_*`, `area_*` (a farm's or mine's own land), `land_*`, `plant_*`, `hedge_*` and `type_*` are the hands of the
game's tools, `undo_action` and `redo_action` its history, and `player_here` tells the traffic where
the player's vehicles are, eight numbers each, until it is asked again with others or none. `save()` writes
the city at `saved()`. The module asks for one import, `page.say(text, bytes)`: why a load
failed, or a panic's words. After a panic the module must be thrown away.

## What differs from the game

- One thread: rayon runs everything on the thread that asks. Results do not depend on the number
  of threads.
- Sines, powers and the like: the game takes the operating system's for plain numbers, WebAssembly
  the `libm` crate's, and the last bits may differ (`SIM-03`). `metrum-web` takes `libm`'s too, so
  that `check` compares everything else exactly.
- The length of two numbers (`hypot`) is `src/hypot.rs`, in both: the crate's is many times slower
  here and was nine tenths of a load.
- `usize` has 32 bits. Ids and seeds of 64 bits are `u64` or a `Handle`. `wide.txt` lists every
  place that still turns 64 bits into a `usize`, and why it may; a new place fails `wide.mjs`.
- The clock for measuring stands still: only logs read it.
