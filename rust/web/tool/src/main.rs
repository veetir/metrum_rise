// SPDX-License-Identifier: GPL-3.0-or-later

//! `metrum-web`: turns saves and packs into what the web version loads, runs a city natively as
//! the web version does, and compares two saves cell by cell (README.md).

mod math;

use metrum_rise::nodes::sim::headless::{City, pack_assets, site_plans};
use metrum_rise_tables::{Connection as Tables, Database, Value, take};
use rusqlite::types::ValueRef;
use rusqlite::{Connection, OpenFlags};
use std::error::Error;
use std::path::Path;
use std::time::Instant;

type Outcome<T> = Result<T, Box<dyn Error>>;

const USAGE: &str = "metrum-web tables SAVE.sqlite OUT.tables
metrum-web world WORLD.sqlite OUT           (a new game on a map: OUT.sqlite, and OUT.f32 with its plants)
metrum-web packs OUT.json PACK...           (folders, or stock:REPO)
metrum-web sites OUT_FOLDER PACK...         (the building sites of the packs' buildings)
metrum-web run SAVE.sqlite PACKS.json SPEED FRAMES OUT.tables|OUT.sqlite [ORDERS.json]   ([[frame, question], ...])
metrum-web compare A.tables B.tables";

fn main() -> Outcome<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    match args[..] {
        ["tables", save, out] => std::fs::write(out, read_sqlite(Path::new(save))?.to_bytes())?,
        ["world", world, out] => {
            let mut city = City::load(Path::new(world), "[]")?;
            city.save(Path::new(&format!("{out}.sqlite")))?;
            let plants: Vec<u8> = city.plants().iter().flat_map(|v| v.to_le_bytes()).collect();
            std::fs::write(format!("{out}.f32"), plants)?;
        }
        ["packs", out, ref packs @ ..] if !packs.is_empty() => {
            let packs: Vec<String> = packs.iter().map(|&pack| pack.to_owned()).collect();
            let (text, warnings) = pack_assets(&packs, &std::env::current_dir()?)?;
            warnings.iter().for_each(|warning| eprintln!("{warning}"));
            std::fs::write(out, text)?;
        }
        ["sites", out, ref packs @ ..] if !packs.is_empty() => {
            let packs: Vec<String> = packs.iter().map(|&pack| pack.to_owned()).collect();
            for (asset, about, boxes) in site_plans(&packs, &std::env::current_dir()?)? {
                // The description, padded to whole words, then its boxes.
                let about = format!("{about:<wide$}", wide = about.len().next_multiple_of(4));
                let mut file = (about.len() as u32).to_le_bytes().to_vec();
                file.extend(about.bytes());
                file.extend(boxes.iter().flat_map(|v| v.to_le_bytes()));
                let name = asset.rsplit('.').next().unwrap_or(&asset);
                std::fs::write(Path::new(out).join(format!("{name}.bin")), file)?;
            }
        }
        ["run", save, packs, speed, frames, out, ref orders @ ..] if orders.len() < 2 => {
            run(save, packs, speed.parse()?, frames.parse()?, out, orders.first().copied())?
        }
        ["compare", a, b] => {
            let read = |path: &str| -> Outcome<_> { Ok(Database::from_bytes(&std::fs::read(path)?)?) };
            let differences = compare(&read(a)?, &read(b)?);
            if !differences.is_empty() {
                return Err(format!("the cities differ:\n{}", differences.join("\n")).into());
            }
            println!("the same in every cell");
        }
        _ => return Err(USAGE.into()),
    }
    Ok(())
}

// With `orders`, the frame each is given before and the question as the page asks it, prints the answers.
fn run(save: &str, packs: &str, speed: f32, frames: u32, out: &str, orders: Option<&str>) -> Outcome<()> {
    let orders: Vec<(u32, serde_json::Value)> = match orders {
        Some(path) => serde_json::from_str(&std::fs::read_to_string(path)?)?,
        None => Vec::new(),
    };
    let start = Instant::now();
    let mut city = City::load(Path::new(save), &std::fs::read_to_string(packs)?)?;
    println!("loaded in {:.0} ms", start.elapsed().as_secs_f64() * 1000.0);
    city.set_speed(speed);
    let start = Instant::now();
    let mut orders = orders.iter().peekable();
    for frame in 0..frames {
        while let Some((_, order)) = orders.next_if(|(at, _)| *at <= frame) {
            println!("{}", city.ask(&order.to_string())?);
        }
        city.step();
    }
    println!("{frames} frames in {:.0} ms", start.elapsed().as_secs_f64() * 1000.0);
    let (day, minute) = city.clock();
    let (residents, buildings, money) = city.counts();
    println!("day {day} minute {minute:.1}: {residents} residents, {buildings} buildings, money {money}");
    let sqlite = Path::new(out).with_extension("sqlite");
    city.save(&sqlite)?;
    if sqlite == Path::new(out) {
        return Ok(());
    }
    std::fs::write(out, read_sqlite(&sqlite)?.to_bytes())?;
    Ok(std::fs::remove_file(sqlite)?)
}

// A save's tables, each with its rows in the order SQLite keeps them.
fn read_sqlite(path: &Path) -> Outcome<Database> {
    let sqlite = Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY)?;
    let schema: Vec<String> = sqlite
        .prepare("SELECT sql FROM sqlite_master WHERE type = 'table' AND name NOT LIKE 'sqlite_%' ORDER BY rowid")?
        .query_map([], |row| row.get(0))?
        .collect::<Result<_, _>>()?;
    let tables = Tables::open_in_memory()?;
    tables.execute_batch(&schema.join(";\n"))?;
    tables.publish(path);
    let mut database = take(path).ok_or("the tables are still open")?;
    for table in &mut database.tables {
        let mut statement = sqlite.prepare(&format!("SELECT * FROM {}", table.name))?;
        let mut rows = statement.query([])?;
        while let Some(row) = rows.next()? {
            for (at, column) in table.columns.iter_mut().enumerate() {
                column.push(match row.get_ref(at)? {
                    ValueRef::Null => Value::Null,
                    ValueRef::Integer(whole) => Value::Integer(whole),
                    ValueRef::Real(real) => Value::Real(real),
                    ValueRef::Text(text) => Value::Text(std::str::from_utf8(text)?.to_owned()),
                    ValueRef::Blob(bytes) => Value::Blob(bytes.to_vec()),
                });
            }
            table.rows += 1;
        }
    }
    Ok(database)
}

// Every column that differs: how many of its cells, and the first of them.
fn compare(a: &Database, b: &Database) -> Vec<String> {
    let names = |city: &Database| -> Vec<String> { city.tables.iter().map(|t| t.name.clone()).collect() };
    if names(a) != names(b) {
        return vec![format!("tables: {:?} and {:?}", names(a), names(b))];
    }
    let mut out = Vec::new();
    for (a, b) in a.tables.iter().zip(&b.tables) {
        if a.rows != b.rows || a.columns.len() != b.columns.len() {
            out.push(format!("{}: {} rows and {}", a.name, a.rows, b.rows));
            continue;
        }
        for (left, right) in a.columns.iter().zip(&b.columns) {
            let mut wrong = (0..a.rows).filter(|&row| left.get(row) != right.get(row));
            if let Some(row) = wrong.next() {
                let [left_cell, right_cell] = [left, right].map(|side| format!("{:?}", side.get(row)));
                let same = left_cell.bytes().zip(right_cell.bytes()).take_while(|(a, b)| a == b).count();
                let part = |cell: &str| -> String {
                    cell.chars().skip(same.saturating_sub(60)).take(120).collect()
                };
                out.push(format!(
                    "{}.{}: {} cells, first in row {row}: {} and {}",
                    a.name,
                    left.name,
                    wrong.count() + 1,
                    part(&left_cell),
                    part(&right_cell),
                ));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_changed_cell_is_found_by_name() {
        let city = |money: f64| {
            let tables = Tables::open_in_memory().unwrap();
            tables.execute_batch("CREATE TABLE people(id INTEGER NOT NULL, money REAL NOT NULL);").unwrap();
            for (id, money) in [(1i64, 5.0), (2, money)] {
                tables.execute("INSERT INTO people VALUES (?1, ?2)", metrum_rise_tables::params![id, money]).unwrap();
            }
            tables.publish(Path::new("test"));
            take(Path::new("test")).unwrap()
        };
        assert!(compare(&city(0.1), &city(0.1)).is_empty());
        let found = compare(&city(0.1), &city(0.1 + f64::EPSILON));
        assert_eq!(found.len(), 1);
        assert!(found[0].starts_with("people.money: 1 cells, first in row 1"), "{found:?}");
    }
}
