// SPDX-License-Identifier: GPL-3.0-or-later

//! The tables themselves, and their file form (`.tables`).
//!
//! A column keeps whole numbers or floats packed as long as every cell is one, else any values:
//! a city's hundred thousand people are then a few tens of megabytes. The file is the columns
//! in order, little-endian, so the same tables are always the same bytes.

use crate::{Error, Result, Value, failed};
use std::cmp::Ordering;

const MAGIC: &[u8; 8] = b"MRTABLE1";

/// What a column is declared to hold; SQLite turns numbers into its kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Affinity {
    /// `INTEGER`.
    Integer,
    /// `REAL`.
    Real,
    /// `TEXT`.
    Text,
    /// `BLOB`: every value as it is.
    Blob,
}

#[derive(Debug, Clone, PartialEq)]
enum Cells {
    Integers(Vec<i64>),
    Reals(Vec<f64>),
    Any(Vec<Value>),
}

/// A column.
#[derive(Debug, Clone, PartialEq)]
pub struct Column {
    /// Its name.
    pub name: String,
    pub(crate) affinity: Affinity,
    // `NOT NULL`.
    pub(crate) required: bool,
    // `INTEGER PRIMARY KEY`: SQLite keeps the rows in its order.
    pub(crate) key: bool,
    cells: Cells,
}

impl Column {
    /// An empty column.
    pub fn new(name: String, affinity: Affinity, required: bool) -> Self {
        let cells = match affinity {
            Affinity::Integer => Cells::Integers(Vec::new()),
            Affinity::Real => Cells::Reals(Vec::new()),
            Affinity::Text | Affinity::Blob => Cells::Any(Vec::new()),
        };
        Self { name, affinity, required, key: false, cells }
    }

    /// Adds a cell, a number turned into the column's kind as SQLite does.
    pub fn push(&mut self, value: Value) {
        let value = match (self.affinity, value) {
            (Affinity::Real, Value::Integer(whole)) => Value::Real(whole as f64),
            (Affinity::Integer, Value::Real(real)) if whole(real).is_some() => {
                Value::Integer(real as i64)
            }
            // SQLite stores a REAL that is whole as an integer, which has no -0.0.
            (Affinity::Real, Value::Real(0.0)) => Value::Real(0.0),
            (_, value) => value,
        };
        match (&mut self.cells, value) {
            (Cells::Integers(cells), Value::Integer(value)) => cells.push(value),
            (Cells::Reals(cells), Value::Real(value)) => cells.push(value),
            (Cells::Any(cells), value) => cells.push(value),
            (_, value) => {
                let mut any: Vec<Value> = (0..self.len()).map(|row| self.get(row)).collect();
                any.push(value);
                self.cells = Cells::Any(any);
            }
        }
    }

    fn len(&self) -> usize {
        match &self.cells {
            Cells::Integers(cells) => cells.len(),
            Cells::Reals(cells) => cells.len(),
            Cells::Any(cells) => cells.len(),
        }
    }

    /// The cell of `row`.
    pub fn get(&self, row: usize) -> Value {
        match &self.cells {
            Cells::Integers(cells) => Value::Integer(cells[row]),
            Cells::Reals(cells) => Value::Real(cells[row]),
            Cells::Any(cells) => cells[row].clone(),
        }
    }

    fn pick(&mut self, rows: &[usize]) {
        fn picked<T: Clone>(cells: &mut Vec<T>, rows: &[usize]) {
            *cells = rows.iter().map(|&row| cells[row].clone()).collect();
        }
        match &mut self.cells {
            Cells::Integers(cells) => picked(cells, rows),
            Cells::Reals(cells) => picked(cells, rows),
            Cells::Any(cells) => picked(cells, rows),
        }
    }

    /// SQLite's order of two cells: nothing, numbers, text, bytes.
    pub(crate) fn compare(&self, a: usize, b: usize) -> Ordering {
        match &self.cells {
            Cells::Integers(cells) => cells[a].cmp(&cells[b]),
            Cells::Reals(cells) => cells[a].total_cmp(&cells[b]),
            Cells::Any(cells) => order(&cells[a], &cells[b]),
        }
    }
}

// The whole number `real` is, if it is one that converts without loss.
fn whole(real: f64) -> Option<i64> {
    let whole = real as i64;
    (whole as f64 == real && whole > i64::MIN && whole < i64::MAX).then_some(whole)
}

fn order(a: &Value, b: &Value) -> Ordering {
    let rank = |value: &Value| match value {
        Value::Null => 0,
        Value::Integer(_) | Value::Real(_) => 1,
        Value::Text(_) => 2,
        Value::Blob(_) => 3,
    };
    match (a, b) {
        (Value::Integer(a), Value::Integer(b)) => a.cmp(b),
        (Value::Real(a), Value::Real(b)) => a.total_cmp(b),
        (Value::Integer(a), Value::Real(b)) => (*a as f64).total_cmp(b),
        (Value::Real(a), Value::Integer(b)) => a.total_cmp(&(*b as f64)),
        (Value::Text(a), Value::Text(b)) => a.cmp(b),
        (Value::Blob(a), Value::Blob(b)) => a.cmp(b),
        _ => rank(a).cmp(&rank(b)),
    }
}

/// A table.
#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    /// Its name.
    pub name: String,
    /// Its columns.
    pub columns: Vec<Column>,
    /// How many rows it has.
    pub rows: usize,
}

impl Table {
    // Puts the rows where SQLite has them.
    pub(crate) fn order(&mut self) {
        let Some(key) = self.columns.iter().position(|column| column.key) else {
            return;
        };
        let mut rows: Vec<usize> = (0..self.rows).collect();
        rows.sort_by(|&a, &b| self.columns[key].compare(a, b));
        if !rows.is_sorted() {
            for column in &mut self.columns {
                column.pick(&rows);
            }
        }
    }

    pub(crate) fn column(&self, name: &str) -> Result<usize> {
        match self.columns.iter().position(|column| column.name == name) {
            Some(at) => Ok(at),
            None => failed(format!("no such column: {}.{name}", self.name)),
        }
    }
}

/// A whole save.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Database {
    /// Its tables, in the order they were made.
    pub tables: Vec<Table>,
}

impl Database {
    /// The file form.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut out = MAGIC.to_vec();
        count(&mut out, self.tables.len());
        for table in &self.tables {
            text(&mut out, &table.name);
            count(&mut out, table.rows);
            count(&mut out, table.columns.len());
            for column in &table.columns {
                text(&mut out, &column.name);
                out.push(column.affinity as u8);
                out.push(u8::from(column.required) | u8::from(column.key) << 1);
                match &column.cells {
                    Cells::Integers(cells) => {
                        out.push(0);
                        out.extend(cells.iter().flat_map(|cell| cell.to_le_bytes()));
                    }
                    Cells::Reals(cells) => {
                        out.push(1);
                        out.extend(cells.iter().flat_map(|cell| cell.to_le_bytes()));
                    }
                    Cells::Any(cells) => {
                        out.push(2);
                        cells.iter().for_each(|cell| any(&mut out, cell));
                    }
                }
            }
        }
        out
    }

    /// Reads the file form.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut from = Input(bytes);
        if from.take(MAGIC.len())? != MAGIC {
            return failed("not a tables file");
        }
        let mut tables = Vec::new();
        for _ in 0..from.count()? {
            let name = from.text()?;
            let rows = from.count()?;
            let mut columns = Vec::new();
            for _ in 0..from.count()? {
                let name = from.text()?;
                let affinity = match from.byte()? {
                    0 => Affinity::Integer,
                    1 => Affinity::Real,
                    2 => Affinity::Text,
                    3 => Affinity::Blob,
                    other => return failed(format!("column kind {other}")),
                };
                let marks = from.byte()?;
                let (required, key) = (marks & 1 != 0, marks & 2 != 0);
                let cells = match from.byte()? {
                    0 => Cells::Integers(from.eights(rows)?.map(i64::from_le_bytes).collect()),
                    1 => Cells::Reals(from.eights(rows)?.map(f64::from_le_bytes).collect()),
                    2 => Cells::Any((0..rows).map(|_| from.any()).collect::<Result<_>>()?),
                    other => return failed(format!("cell kind {other}")),
                };
                columns.push(Column { name, affinity, required, key, cells });
            }
            tables.push(Table { name, columns, rows });
        }
        if from.0.is_empty() { Ok(Self { tables }) } else { failed("bytes after the last table") }
    }
}

fn count(out: &mut Vec<u8>, count: usize) {
    out.extend((count as u64).to_le_bytes());
}

fn text(out: &mut Vec<u8>, text: &str) {
    count(out, text.len());
    out.extend(text.as_bytes());
}

fn any(out: &mut Vec<u8>, value: &Value) {
    match value {
        Value::Null => out.push(0),
        Value::Integer(value) => {
            out.push(1);
            out.extend(value.to_le_bytes());
        }
        Value::Real(value) => {
            out.push(2);
            out.extend(value.to_le_bytes());
        }
        Value::Text(value) => {
            out.push(3);
            text(out, value);
        }
        Value::Blob(value) => {
            out.push(4);
            count(out, value.len());
            out.extend(value);
        }
    }
}

struct Input<'a>(&'a [u8]);

impl<'a> Input<'a> {
    fn take(&mut self, len: usize) -> Result<&'a [u8]> {
        let Some((taken, rest)) = self.0.split_at_checked(len) else {
            return failed("the tables file ends too early");
        };
        self.0 = rest;
        Ok(taken)
    }

    fn byte(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }

    fn eight(&mut self) -> Result<[u8; 8]> {
        Ok(self.take(8)?.try_into().expect("eight bytes"))
    }

    fn eights(&mut self, count: usize) -> Result<impl Iterator<Item = [u8; 8]> + use<'a>> {
        let bytes = self.take(count.saturating_mul(8))?;
        Ok(bytes.chunks_exact(8).map(|eight| eight.try_into().expect("eight bytes")))
    }

    fn count(&mut self) -> Result<usize> {
        usize::try_from(u64::from_le_bytes(self.eight()?))
            .map_err(|_| Error::Failed("a count too large for this machine".into()))
    }

    fn text(&mut self) -> Result<String> {
        let len = self.count()?;
        let bytes = self.take(len)?.to_vec();
        String::from_utf8(bytes).map_err(|_| Error::Failed("a text is not UTF-8".into()))
    }

    fn any(&mut self) -> Result<Value> {
        Ok(match self.byte()? {
            0 => Value::Null,
            1 => Value::Integer(i64::from_le_bytes(self.eight()?)),
            2 => Value::Real(f64::from_le_bytes(self.eight()?)),
            3 => Value::Text(self.text()?),
            4 => {
                let len = self.count()?;
                Value::Blob(self.take(len)?.to_vec())
            }
            other => return failed(format!("value kind {other}")),
        })
    }
}
