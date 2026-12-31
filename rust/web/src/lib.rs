// SPDX-License-Identifier: GPL-3.0-or-later

//! The game's simulation for the browser: a city loaded from tables, stepped, read and saved
//! through a handful of plain exports (README.md lists them). One city a module, one thread.

mod hypot;

use metrum_rise::nodes::sim::headless::{City, Movers, Piece, Weather};
use metrum_rise_tables::{Database, put, take};
use std::cell::RefCell;
use std::path::Path;

const SAVE: &str = "city";

#[link(wasm_import_module = "page")]
unsafe extern "C" {
    // Hands the page a message: why a load failed, or a panic's last words.
    fn say(text: *const u8, len: usize);
}

/// What the page reads, as it lies in memory (`src/sim/state.ts` there).
#[repr(C)]
#[derive(Default)]
pub struct State {
    minute: f64,
    money: f64,
    day: u32,
    residents: u32,
    buildings: u32,
    weather: Weather,
    cars: Movers,
    people: Movers,
}

/// A piece of the city as the page reads it.
#[repr(C)]
pub struct Found {
    kind: u32,
    x: i32,
    z: i32,
    /// Words of four bytes at `words`; 0 when the piece is gone.
    count: usize,
    words: *const u32,
}

#[derive(Default)]
struct Web {
    city: Option<City>,
    state: Box<State>,
    saved: Vec<u8>,
    answer: String,
    piece: Option<(Piece, Found)>,
}

thread_local! {
    static WEB: RefCell<Web> = RefCell::default();
}

fn tell(text: &str) {
    // SAFETY: the page only reads `len` bytes at `text` during the call.
    unsafe { say(text.as_ptr(), text.len()) }
}

impl Web {
    fn read(&mut self) {
        let Some(city) = &mut self.city else {
            return;
        };
        let state = &mut *self.state;
        city.read_movers(&mut state.cars, &mut state.people);
        (state.day, state.minute) = city.clock();
        let (residents, buildings, money) = city.counts();
        (state.residents, state.buildings) = (residents as u32, buildings as u32);
        state.money = money;
        state.weather = city.weather();
    }

    fn load(&mut self, save: Box<[u8]>, packs: &[u8]) -> Result<(), String> {
        // The old city goes first: two would need twice the memory.
        self.city = None;
        let path = Path::new(SAVE);
        put(path, Database::from_bytes(&save).map_err(|e| e.to_string())?);
        drop(save);
        let packs = std::str::from_utf8(packs).map_err(|e| e.to_string())?;
        let city = City::load(path, packs);
        take(path);
        self.city = Some(city?);
        Ok(())
    }

    fn save(&mut self) -> Result<(), String> {
        let path = Path::new(SAVE);
        self.city.as_mut().ok_or("no city")?.save(path)?;
        self.saved = take(path).ok_or("nothing was saved")?.to_bytes();
        Ok(())
    }
}

// Whether it went well; if not, the page is told why.
fn done(result: Result<(), String>) -> bool {
    result.map_err(|why| tell(&why)).is_ok()
}

/// Room for `len` bytes that the page fills and gives to [`load`].
#[unsafe(no_mangle)]
pub extern "C" fn room(len: usize) -> *mut u8 {
    Box::into_raw(vec![0u8; len].into_boxed_slice()).cast()
}

/// Loads the city of a save's tables and its packs' text, both in [`room`]s, which it frees.
///
/// # Safety
/// Each pointer and length must be those of a [`room`] not given before.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn load(save: *mut u8, save_len: usize, packs: *mut u8, packs_len: usize) -> bool {
    std::panic::set_hook(Box::new(|panic| tell(&panic.to_string())));
    // SAFETY: the caller's promise: `room` made these boxes with these lengths.
    let [save, packs] = [(save, save_len), (packs, packs_len)]
        .map(|(at, len)| unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(at, len)) });
    WEB.with_borrow_mut(|web| done(web.load(save, &packs)))
}

/// Whether the save's tables, in a [`room`], which it frees, are of a city [`load`] takes; if not,
/// the page is told why. The city that runs goes on.
///
/// # Safety
/// The pointer and length must be those of a [`room`] not given before.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn check(save: *mut u8, len: usize) -> bool {
    // SAFETY: the caller's promise, as in `load`.
    let save = unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(save, len)) };
    let path = Path::new(SAVE);
    done(Database::from_bytes(&save).map_err(|e| e.to_string()).and_then(|tables| {
        put(path, tables);
        let checked = City::check(path);
        take(path);
        checked
    }))
}

/// How many times faster than 1x the clock runs; 0 pauses.
#[unsafe(no_mangle)]
pub extern "C" fn speed(times: f32) {
    WEB.with_borrow_mut(|web| {
        if let Some(city) = &mut web.city {
            city.set_speed(times);
        }
    });
}

/// Where the camera is: only those the game draws from there are read from now on.
#[unsafe(no_mangle)]
pub extern "C" fn look(x: f32, y: f32, z: f32) {
    WEB.with_borrow_mut(|web| {
        if let Some(city) = &mut web.city {
            city.look([x, y, z]);
        }
    });
}

/// Runs `frames` frames, sixty to a second of the player's time.
#[unsafe(no_mangle)]
pub extern "C" fn step(frames: u32) {
    WEB.with_borrow_mut(|web| {
        if let Some(city) = &mut web.city {
            (0..frames).for_each(|_| city.step());
        }
    });
}

/// The state now, always at the same place. It stands until the next call.
#[unsafe(no_mangle)]
pub extern "C" fn state() -> *const State {
    WEB.with_borrow_mut(|web| {
        web.read();
        &raw const *web.state
    })
}

/// The next piece of the city that is new or changed, the nearest to the camera first, or null.
/// It stands until the next call.
#[unsafe(no_mangle)]
pub extern "C" fn piece() -> *const Found {
    WEB.with_borrow_mut(|web| {
        web.piece = None;
        web.piece = web.city.as_mut().and_then(City::piece).map(|piece| {
            let (count, words) = (piece.words.len(), piece.words.as_ptr());
            let found = Found { kind: piece.kind as u32, x: piece.x, z: piece.z, count, words };
            (piece, found)
        });
        web.piece.as_ref().map_or(std::ptr::null(), |(_, found)| &raw const *found)
    })
}

/// Answers a question ([`City::ask`]) in a [`room`], which it frees. The answer lies at
/// [`answer`] with this length; 0 when there is none, and the page is told why.
///
/// # Safety
/// The pointer and length must be those of a [`room`] not given before.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ask(question: *mut u8, len: usize) -> usize {
    // SAFETY: the caller's promise, as in `load`.
    let question = unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(question, len)) };
    WEB.with_borrow_mut(|web| {
        let answer = (web.city.as_mut().ok_or("no city".to_owned()))
            .and_then(|city| city.ask(&String::from_utf8_lossy(&question)));
        web.answer = answer.unwrap_or_else(|why| {
            tell(&why);
            String::new()
        });
        web.answer.len()
    })
}

/// Where the last [`ask`]'s answer lies, until the next.
#[unsafe(no_mangle)]
pub extern "C" fn answer() -> *const u8 {
    WEB.with_borrow(|web| web.answer.as_ptr())
}

/// Saves the city as tables, at [`saved`] with this length; 0 when it could not.
#[unsafe(no_mangle)]
pub extern "C" fn save() -> usize {
    WEB.with_borrow_mut(|web| if done(web.save()) { web.saved.len() } else { 0 })
}

/// Where the last [`save`] lies, until the next.
#[unsafe(no_mangle)]
pub extern "C" fn saved() -> *const u8 {
    WEB.with_borrow(|web| web.saved.as_ptr())
}
