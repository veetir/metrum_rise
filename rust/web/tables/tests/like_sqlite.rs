// SPDX-License-Identifier: GPL-3.0-or-later

//! The same statements given to SQLite and to the tables answer the same.

use metrum_rise_tables::{Connection, Database, OpenFlags, take};
use std::path::Path;

const SCHEMA: &str = "
CREATE TABLE people(id INTEGER PRIMARY KEY, name TEXT NOT NULL, money REAL NOT NULL, home INTEGER,
                    notes BLOB, one INTEGER NOT NULL DEFAULT 1 CHECK(one IN (0, 1)));
-- A note between two tables.
CREATE TABLE lots(x INTEGER NOT NULL, z INTEGER NOT NULL, PRIMARY KEY(x, z));";

type Person = (i64, String, f64, Option<i64>, Option<Vec<u8>>);

// The statements of one engine, `rusqlite` or this crate, and all their answers.
macro_rules! answers {
    ($sql:ident) => {{
        use $sql::{Connection, OptionalExtension, params};
        let mut conn = Connection::open_in_memory().unwrap();
        conn.execute_batch(SCHEMA).unwrap();
        let tx = conn.transaction().unwrap();
        {
            let mut add = tx
                .prepare("INSERT INTO people(money, id, name, home, notes, one) VALUES (?3, ?1, ?2, ?4, ?5, 1)")
                .unwrap();
            for (id, name, money, home, notes) in [
                (1i64, "Åke", 2.0f32, Some(7i64), None),
                (4, "Aki", 0.1, Some(-1), Some(Vec::new())),
                (2, "Bo", -0.0, None, Some(vec![0u8, 255])),
            ] {
                add.execute(params![id, name, money, home, notes]).unwrap();
            }
            // A whole number in a REAL column, as the save code writes some.
            add.execute(params![9u32, String::from("Cy"), 3i64, None::<i64>, None::<Vec<u8>>]).unwrap();
            assert!(add.execute(params![10, "No", f64::NAN, 1, None::<Vec<u8>>]).is_err());
        }
        tx.execute("INSERT INTO lots VALUES (?2, ?1)", [5i64, 2]).unwrap();
        tx.execute("INSERT INTO lots VALUES (?2, ?1)", [3i64, 2]).unwrap();
        tx.execute("INSERT INTO lots VALUES (1, 8)", []).unwrap();
        tx.commit().unwrap();
        let people = |sql: &str, home: i64| -> Vec<Person> {
            let mut query = conn.prepare(sql).unwrap();
            let params: &[&dyn $sql::ToSql] = if sql.contains('?') { params![home] } else { params![] };
            query
                .query_map(params, |r| Ok((r.get(0)?, r.get(1)?, r.get(2)?, r.get(3)?, r.get(4)?)))
                .unwrap()
                .collect::<Result<_, _>>()
                .unwrap()
        };
        let columns = "SELECT id, name, money, home, notes FROM people";
        let lots: Vec<(i64, u16)> = conn
            .prepare("SELECT x, z FROM lots ORDER BY x, z ASC")
            .unwrap()
            .query_map([], |r| Ok((r.get(0)?, r.get(1)?)))
            .unwrap()
            .collect::<Result<_, _>>()
            .unwrap();
        let count: i64 = conn.query_row("SELECT COUNT(*) FROM people WHERE home != -1", [], |r| r.get(0)).unwrap();
        let there = |name: &str| {
            let sql = format!("SELECT 1 FROM sqlite_master WHERE type = 'table' AND name = '{name}'");
            conn.query_row(&sql, [], |_| Ok(())).optional().unwrap().is_some()
        };
        let small: Result<u8, _> = conn.query_row("SELECT home FROM people WHERE id = 4", [], |r| r.get(0));
        let star = conn.prepare("SELECT * FROM people").unwrap();
        (
            people(columns, 0),
            people(&format!("{columns} ORDER BY name"), 0),
            people(&format!("{columns} WHERE home = ?1 ORDER BY rowid LIMIT 1"), 7),
            lots,
            (count, there("lots"), there("none"), small.is_err()),
            (star.column_index("home").ok(), star.column_index("house").ok()),
            conn.prepare("SELECT house FROM people").is_err(),
        )
    }};
}

#[test]
fn the_tables_answer_as_sqlite_does() {
    let ours = answers!(metrum_rise_tables);
    let theirs = answers!(rusqlite);
    assert_eq!(ours, theirs);
    // Debug tells -0.0 from 0.0, which `==` does not.
    assert_eq!(format!("{ours:?}"), format!("{theirs:?}"));
    assert_eq!(ours.0.len(), 4);
}

#[test]
fn the_file_form_comes_back_and_a_cut_one_is_refused() {
    let conn = Connection::open_in_memory().unwrap();
    conn.execute_batch(SCHEMA).unwrap();
    conn.execute("INSERT INTO people VALUES (1, 'a', 0.5, NULL, ?1, 0)", [vec![1u8, 2]]).unwrap();
    let path = Path::new("a city");
    conn.publish(path);
    assert!(Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY).is_ok());
    let saved = take(path).unwrap();
    assert!(Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY).is_err());
    let bytes = saved.to_bytes();
    assert_eq!(Database::from_bytes(&bytes).unwrap(), saved);
    for len in 0..bytes.len() {
        assert!(Database::from_bytes(&bytes[..len]).is_err(), "{len}");
    }
}
