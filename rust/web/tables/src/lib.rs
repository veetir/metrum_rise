// SPDX-License-Identifier: GPL-3.0-or-later

//! Saves as tables in memory, for WebAssembly, which has no SQLite.
//!
//! The part of `rusqlite` that the game's save and world files use, under the same names, so
//! that their code is the same on both. A statement outside that part is an error, never a
//! guess. Differences from SQLite: `CHECK` and key uniqueness are not checked, and a "file" is a
//! [`Database`] kept under its path by [`put`] until [`take`].

mod sql;
mod store;
mod value;

pub use store::{Affinity, Column, Database, Table};
pub use value::{FromSql, ToSql, Value};

use sql::{Expr, Pick, Statement as Parsed};
use std::cell::RefCell;
use std::collections::HashMap;
use std::ops::Deref;
use std::path::{Path, PathBuf};
use std::rc::Rc;

/// Why a statement failed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// A query that needs a row found none.
    QueryReturnedNoRows,
    /// A value does not fit the type asked for: column and what it held.
    InvalidColumnType(usize, String),
    /// Anything else, in words.
    Failed(String),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::QueryReturnedNoRows => write!(f, "Query returned no rows"),
            Self::InvalidColumnType(at, held) => write!(f, "Invalid column type at {at}: {held}"),
            Self::Failed(why) => write!(f, "{why}"),
        }
    }
}

impl std::error::Error for Error {}

/// The result of every call.
pub type Result<T, E = Error> = std::result::Result<T, E>;

pub(crate) fn failed<T>(why: impl Into<String>) -> Result<T> {
    Err(Error::Failed(why.into()))
}

/// How a file is opened; reading is the only way here.
#[derive(Debug, Clone, Copy)]
pub struct OpenFlags;

impl OpenFlags {
    /// Read only.
    pub const SQLITE_OPEN_READ_ONLY: Self = Self;
}

type Shared = Rc<RefCell<Database>>;

thread_local! {
    static FILES: RefCell<HashMap<PathBuf, Shared>> = RefCell::new(HashMap::new());
}

/// Keeps `database` under `path`, replacing what was there.
pub fn put(path: &Path, database: Database) {
    FILES.with_borrow_mut(|files| files.insert(path.to_owned(), Rc::new(RefCell::new(database))));
}

/// Takes the database kept under `path` out again. No connection to it may be open.
pub fn take(path: &Path) -> Option<Database> {
    let shared = FILES.with_borrow_mut(|files| files.remove(path))?;
    Rc::into_inner(shared).map(RefCell::into_inner)
}

/// An open database.
#[derive(Debug)]
pub struct Connection(Shared);

impl Connection {
    /// Opens the database [`put`] under `path`.
    pub fn open_with_flags(path: impl AsRef<Path>, _: OpenFlags) -> Result<Self> {
        let path = path.as_ref();
        match FILES.with_borrow(|files| files.get(path).cloned()) {
            Some(shared) => Ok(Self(shared)),
            None => failed(format!("unable to open database file: {}", path.display())),
        }
    }

    /// An empty database.
    pub fn open_in_memory() -> Result<Self> {
        Ok(Self(Shared::default()))
    }

    /// Ends the connection, its database now kept under `path`.
    pub fn publish(self, path: &Path) {
        FILES.with_borrow_mut(|files| files.insert(path.to_owned(), self.0));
    }

    /// Runs `CREATE TABLE` statements.
    pub fn execute_batch(&self, sql: &str) -> Result<()> {
        for statement in sql::parse(sql)? {
            let Parsed::Create(table) = statement else {
                return failed(format!("only CREATE TABLE in a batch: {sql}"));
            };
            self.0.borrow_mut().tables.push(table);
        }
        Ok(())
    }

    /// Prepares one statement.
    pub fn prepare(&self, sql: &str) -> Result<Statement<'_>> {
        let parsed = sql::parse(sql)?;
        let [_] = parsed[..] else {
            return failed(format!("one statement: {sql}"));
        };
        let database = self.0.borrow();
        let parsed = parsed.into_iter().next().expect("one");
        let plan = Plan::new(&database, parsed).map_err(|e| Error::Failed(format!("{e}: {sql}")))?;
        Ok(Statement { connection: self, plan })
    }

    /// Prepares and runs one `INSERT`.
    pub fn execute(&self, sql: &str, params: impl Params) -> Result<usize> {
        self.prepare(sql)?.execute(params)
    }

    /// The first row of a query through `read`.
    pub fn query_row<T, P: Params, F>(&self, sql: &str, params: P, read: F) -> Result<T>
    where
        F: FnOnce(&Row<'_>) -> Result<T>,
    {
        let mut statement = self.prepare(sql)?;
        let mut rows = statement.query(params)?;
        rows.next()?.map_or(Err(Error::QueryReturnedNoRows), read)
    }

    /// Begins a transaction: here only a name for the connection, since an unfinished database
    /// is never [published](Self::publish).
    pub fn transaction(&mut self) -> Result<Transaction<'_>> {
        Ok(Transaction(self))
    }
}

/// A connection being written.
#[derive(Debug)]
pub struct Transaction<'a>(&'a Connection);

impl Transaction<'_> {
    /// Ends the writing.
    pub fn commit(self) -> Result<()> {
        self.0.0.borrow_mut().tables.iter_mut().for_each(Table::order);
        Ok(())
    }
}

impl Deref for Transaction<'_> {
    type Target = Connection;

    fn deref(&self) -> &Connection {
        self.0
    }
}

// A parsed statement with its table and columns found.
#[derive(Debug)]
enum Plan {
    // A value per table column.
    Insert { table: usize, values: Vec<Expr> },
    Select(Select),
}

#[derive(Debug)]
struct Select {
    table: usize,
    picks: Vec<Picked>,
    names: Vec<String>,
    // Column, equal or not, value.
    wanted: Vec<(usize, bool, Expr)>,
    order: Vec<usize>,
    limit: usize,
}

#[derive(Debug, Clone, Copy)]
enum Picked {
    Column(usize),
    Int(i64),
    Count,
}

impl Plan {
    fn new(database: &Database, parsed: Parsed) -> Result<Self> {
        let find = |name: &str| match database.tables.iter().position(|t| t.name == name) {
            Some(at) => Ok((at, &database.tables[at])),
            None => failed(format!("no such table: {name}")),
        };
        match parsed {
            Parsed::Create(_) => failed("CREATE TABLE runs in a batch"),
            Parsed::Insert { table, columns, values } => {
                let (at, table) = find(&table)?;
                let columns = match columns {
                    Some(names) => names.iter().map(|n| table.column(n)).collect::<Result<Vec<_>>>()?,
                    None => (0..table.columns.len()).collect(),
                };
                if columns.len() != values.len() {
                    return failed("as many values as columns");
                }
                let mut all = vec![Expr::Null; table.columns.len()];
                for (column, value) in columns.into_iter().zip(values) {
                    all[column] = value;
                }
                Ok(Self::Insert { table: at, values: all })
            }
            Parsed::Select { picks, table, wanted, order, limit } => {
                let (at, table) = if table == "sqlite_master" {
                    return Self::master(database, &picks, &wanted);
                } else {
                    find(&table)?
                };
                let mut picked = Vec::new();
                let mut names = Vec::new();
                for pick in picks {
                    match pick {
                        Pick::All => {
                            picked.extend((0..table.columns.len()).map(Picked::Column));
                            names.extend(table.columns.iter().map(|c| c.name.clone()));
                            continue;
                        }
                        Pick::Column(name) => {
                            picked.push(Picked::Column(table.column(&name)?));
                            names.push(name);
                            continue;
                        }
                        Pick::Int(value) => picked.push(Picked::Int(value)),
                        Pick::Count => picked.push(Picked::Count),
                    }
                    names.push(String::new());
                }
                if picked.len() > 1 && picked.iter().any(|p| matches!(p, Picked::Count)) {
                    return failed("COUNT(*) stands alone");
                }
                let wanted = (wanted.into_iter())
                    .map(|(name, equal, value)| Ok((table.column(&name)?, equal, value)))
                    .collect::<Result<_>>()?;
                // Rows keep the order they were written in, which is the rowid's.
                let order = (order.iter().filter(|name| *name != "rowid"))
                    .map(|name| table.column(name))
                    .collect::<Result<_>>()?;
                Ok(Self::Select(Select { table: at, picks: picked, names, wanted, order, limit }))
            }
        }
    }

    // The one question asked of `sqlite_master`: whether a table is there.
    fn master(database: &Database, picks: &[Pick], wanted: &[(String, bool, Expr)]) -> Result<Self> {
        let [Pick::Int(one)] = picks else {
            return failed("only whether a table is there");
        };
        let [(kind, true, Expr::Text(table)), (key, true, Expr::Text(name))] = wanted else {
            return failed("only whether a table is there");
        };
        if (kind.as_str(), table.as_str(), key.as_str()) != ("type", "table", "name") {
            return failed("only whether a table is there");
        }
        let there = database.tables.iter().any(|t| t.name == *name);
        Ok(Self::Select(Select {
            table: usize::MAX,
            picks: vec![Picked::Int(*one)],
            names: vec![String::new()],
            wanted: Vec::new(),
            order: Vec::new(),
            limit: usize::from(there),
        }))
    }
}

/// A prepared statement.
#[derive(Debug)]
pub struct Statement<'c> {
    connection: &'c Connection,
    plan: Plan,
}

impl Statement<'_> {
    /// Runs an `INSERT`: one row.
    pub fn execute(&mut self, params: impl Params) -> Result<usize> {
        let Plan::Insert { table, values } = &self.plan else {
            return failed("only an INSERT is executed");
        };
        let params = params.values()?;
        let mut database = self.connection.0.borrow_mut();
        let table = &mut database.tables[*table];
        // Checked first, so that a refused row leaves no half of itself.
        for (column, value) in table.columns.iter().zip(values) {
            if column.required && *value.of(&params)? == Value::Null {
                return failed(format!("NOT NULL constraint failed: {}.{}", table.name, column.name));
            }
        }
        for (column, value) in table.columns.iter_mut().zip(values) {
            column.push(value.of(&params)?.into_owned());
        }
        table.rows += 1;
        Ok(1)
    }

    /// Runs a query.
    pub fn query(&mut self, params: impl Params) -> Result<Rows<'_>> {
        let Plan::Select(select) = &self.plan else {
            return failed("only a SELECT is queried");
        };
        let params = params.values()?;
        let database = self.connection.0.borrow();
        let mut found = Vec::new();
        if let Some(table) = database.tables.get(select.table) {
            let wanted = (select.wanted.iter())
                .map(|(column, equal, value)| Ok((&table.columns[*column], *equal, value.of(&params)?)))
                .collect::<Result<Vec<_>>>()?;
            found.extend((0..table.rows).filter(|&row| {
                wanted.iter().all(|(column, equal, value)| {
                    // Nothing is neither equal nor unequal to anything.
                    let cell = column.get(row);
                    cell != Value::Null && (cell == **value) == *equal
                })
            }));
            // Stable, and one pass over rows already in order, as saves write them.
            found.sort_by(|&a, &b| {
                (select.order.iter())
                    .map(|&column| table.columns[column].compare(a, b))
                    .find(|order| order.is_ne())
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
            if let [Picked::Count] = select.picks[..] {
                let count = found.len() as i64;
                return Ok(Rows::new(self.connection, 0, vec![0], vec![Picked::Int(count)]));
            }
        } else {
            found.push(0);
        }
        found.truncate(select.limit);
        Ok(Rows::new(self.connection, select.table, found, select.picks.clone()))
    }

    /// Runs a query, each row through `read`.
    pub fn query_map<T, F>(&mut self, params: impl Params, read: F) -> Result<MappedRows<'_, F>>
    where
        F: FnMut(&Row<'_>) -> Result<T>,
    {
        Ok(MappedRows { rows: self.query(params)?, read })
    }

    /// The place of a named column in the answer.
    pub fn column_index(&self, name: &str) -> Result<usize> {
        let names: &[String] = match &self.plan {
            Plan::Select(select) => &select.names,
            Plan::Insert { .. } => &[],
        };
        names.iter().position(|n| n == name).map_or_else(|| failed(format!("no column {name}")), Ok)
    }
}

/// A query's rows.
#[derive(Debug)]
pub struct Rows<'s> {
    found: std::vec::IntoIter<usize>,
    row: Row<'s>,
}

impl<'s> Rows<'s> {
    fn new(connection: &'s Connection, table: usize, found: Vec<usize>, picks: Vec<Picked>) -> Self {
        Self { found: found.into_iter(), row: Row { connection, table, picks, at: 0 } }
    }

    /// The next row.
    #[allow(clippy::should_implement_trait, reason = "rusqlite's name")]
    pub fn next(&mut self) -> Result<Option<&Row<'s>>> {
        Ok(self.found.next().map(|at| {
            self.row.at = at;
            &self.row
        }))
    }
}

/// A query's rows, each read by a function.
#[derive(Debug)]
pub struct MappedRows<'s, F> {
    rows: Rows<'s>,
    read: F,
}

impl<T, F: FnMut(&Row<'_>) -> Result<T>> Iterator for MappedRows<'_, F> {
    type Item = Result<T>;

    fn next(&mut self) -> Option<Self::Item> {
        self.rows.next().transpose().map(|row| row.and_then(&mut self.read))
    }
}

/// One row of an answer.
#[derive(Debug)]
pub struct Row<'s> {
    connection: &'s Connection,
    table: usize,
    picks: Vec<Picked>,
    at: usize,
}

impl Row<'_> {
    /// The value in place `at`.
    pub fn get<I: TryInto<usize>, T: FromSql>(&self, at: I) -> Result<T> {
        let at = at.try_into().unwrap_or(usize::MAX);
        let value = match self.picks.get(at) {
            Some(Picked::Column(column)) => {
                self.connection.0.borrow().tables[self.table].columns[*column].get(self.at)
            }
            Some(Picked::Int(value)) => Value::Integer(*value),
            Some(Picked::Count) | None => return failed(format!("no column {at} in the answer")),
        };
        T::from_sql(value).map_err(|held| Error::InvalidColumnType(at, held))
    }
}

/// `None` for a query that found no row.
pub trait OptionalExtension<T> {
    /// [`Error::QueryReturnedNoRows`] as `None`.
    fn optional(self) -> Result<Option<T>>;
}

impl<T> OptionalExtension<T> for Result<T> {
    fn optional(self) -> Result<Option<T>> {
        match self {
            Ok(value) => Ok(Some(value)),
            Err(Error::QueryReturnedNoRows) => Ok(None),
            Err(error) => Err(error),
        }
    }
}

/// A statement's parameters, `?1` first.
pub trait Params {
    /// Them as values.
    fn values(self) -> Result<Vec<Value>>;
}

impl Params for [&dyn ToSql; 0] {
    fn values(self) -> Result<Vec<Value>> {
        Ok(Vec::new())
    }
}

impl Params for &[&dyn ToSql] {
    fn values(self) -> Result<Vec<Value>> {
        self.iter().map(|value| value.to_sql()).collect()
    }
}

macro_rules! array_params {
    ($($n:literal)*) => {$(
        impl<T: ToSql> Params for [T; $n] {
            fn values(self) -> Result<Vec<Value>> {
                self.iter().map(ToSql::to_sql).collect()
            }
        }
    )*};
}
array_params!(1 2 3 4 5 6 7 8);

/// Parameters of several types.
#[macro_export]
macro_rules! params {
    ($($value:expr),* $(,)?) => {
        &[$(&$value as &dyn $crate::ToSql),*] as &[&dyn $crate::ToSql]
    };
}
