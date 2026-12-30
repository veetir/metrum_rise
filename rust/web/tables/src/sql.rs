// SPDX-License-Identifier: GPL-3.0-or-later

//! The few statement shapes the save code writes, read into plain data.

use crate::store::{Affinity, Column, Table};
use crate::{Error, Result, Value, failed};
use std::str::FromStr;

#[derive(Debug)]
pub(crate) enum Statement {
    Create(Table),
    Insert { table: String, columns: Option<Vec<String>>, values: Vec<Expr> },
    Select {
        picks: Vec<Pick>,
        table: String,
        // Column, equal or not, value; all must hold.
        wanted: Vec<(String, bool, Expr)>,
        order: Vec<String>,
        limit: usize,
    },
}

#[derive(Debug)]
pub(crate) enum Pick {
    All,
    Count,
    Column(String),
    Int(i64),
}

/// A literal or a parameter.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Expr {
    Null,
    Value(Value),
    Text(String),
    // `?1` is 0.
    Param(usize),
}

impl Expr {
    pub(crate) fn of<'a>(&'a self, params: &'a [Value]) -> Result<std::borrow::Cow<'a, Value>> {
        use std::borrow::Cow::{Borrowed, Owned};
        Ok(match self {
            Self::Null => Owned(Value::Null),
            Self::Value(value) => Borrowed(value),
            Self::Text(text) => Owned(Value::Text(text.clone())),
            Self::Param(at) => match params.get(*at) {
                Some(value) => Borrowed(value),
                None => return failed(format!("no parameter ?{}", at + 1)),
            },
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Word(String),
    Number(String),
    Text(String),
    Param(usize),
    Sign(char),
    // `!=`
    Unequal,
}

fn tokens(sql: &str) -> Result<Vec<Token>> {
    let mut out = Vec::new();
    let mut rest = sql.trim_start();
    while let Some(first) = rest.chars().next() {
        let run = |from: usize, keep: fn(char) -> bool| {
            rest[from..].find(|c| !keep(c)).map_or(rest.len(), |end| from + end)
        };
        let end = match first {
            '-' if rest.starts_with("--") => run(0, |c| c != '\n'),
            c if c.is_ascii_alphabetic() || c == '_' => {
                let end = run(0, |c| c.is_ascii_alphanumeric() || c == '_');
                out.push(Token::Word(rest[..end].to_owned()));
                end
            }
            c if c.is_ascii_digit() || c == '-' => {
                let end = run(1, |c| c.is_ascii_digit() || c == '.');
                out.push(Token::Number(rest[..end].to_owned()));
                end
            }
            '\'' => {
                let end = run(1, |c| c != '\'') + 1;
                let Some(text) = rest.get(1..end - 1).filter(|_| end <= rest.len()) else {
                    return failed("a text without its end");
                };
                out.push(Token::Text(text.to_owned()));
                end
            }
            '?' => {
                let end = run(1, |c| c.is_ascii_digit());
                match rest[1..end].parse::<usize>() {
                    Ok(at) if at > 0 => out.push(Token::Param(at - 1)),
                    _ => return failed("a parameter needs its number"),
                }
                end
            }
            '!' if rest.starts_with("!=") => {
                out.push(Token::Unequal);
                2
            }
            '(' | ')' | ',' | ';' | '*' | '=' => {
                out.push(Token::Sign(first));
                1
            }
            other => return failed(format!("unexpected '{other}'")),
        };
        rest = rest[end..].trim_start();
    }
    Ok(out)
}

struct Reader(std::iter::Peekable<std::vec::IntoIter<Token>>);

impl Reader {
    // Whether `word` (a keyword) or a sign comes next; if so it is taken.
    fn takes(&mut self, word: &str) -> bool {
        let next = |token: &Token| match token {
            Token::Word(found) => found.eq_ignore_ascii_case(word),
            Token::Sign(found) => word.len() == 1 && word.starts_with(*found),
            _ => false,
        };
        self.0.next_if(next).is_some()
    }

    fn need(&mut self, word: &str) -> Result<()> {
        if self.takes(word) { Ok(()) } else { failed(format!("expected {word}, found {:?}", self.0.peek())) }
    }

    fn name(&mut self) -> Result<String> {
        match self.0.next() {
            Some(Token::Word(name)) => Ok(name),
            other => failed(format!("expected a name, found {other:?}")),
        }
    }

    fn list<T>(&mut self, mut one: impl FnMut(&mut Self) -> Result<T>) -> Result<Vec<T>> {
        let mut out = vec![one(self)?];
        while self.takes(",") {
            out.push(one(self)?);
        }
        Ok(out)
    }

    fn expr(&mut self) -> Result<Expr> {
        Ok(match self.0.next() {
            Some(Token::Param(at)) => Expr::Param(at),
            Some(Token::Text(text)) => Expr::Text(text),
            Some(Token::Number(number)) if number.contains('.') => {
                Expr::Value(Value::Real(parsed(&number)?))
            }
            Some(Token::Number(number)) => Expr::Value(Value::Integer(parsed(&number)?)),
            Some(Token::Word(word)) if word.eq_ignore_ascii_case("NULL") => Expr::Null,
            other => return failed(format!("expected a value, found {other:?}")),
        })
    }

    // Passes everything up to the end of a column or table constraint; the brackets of a
    // `CHECK` or key list are skipped whole. Whether it said `NOT NULL`, and `PRIMARY KEY`.
    fn constraint(&mut self) -> (bool, bool) {
        let mut depth = 0;
        let (mut required, mut key) = (false, false);
        while let Some(token) = self.0.next_if(|t| depth > 0 || !matches!(t, Token::Sign(',' | ')'))) {
            match token {
                Token::Sign('(') => depth += 1,
                Token::Sign(')') => depth -= 1,
                Token::Word(word) if depth == 0 => {
                    required |= word.eq_ignore_ascii_case("NOT");
                    key |= word.eq_ignore_ascii_case("PRIMARY");
                }
                _ => {}
            }
        }
        (required, key)
    }

    fn create(&mut self) -> Result<Statement> {
        self.need("TABLE")?;
        let name = self.name()?;
        self.need("(")?;
        let mut columns = Vec::new();
        loop {
            let column = self.name()?;
            if ["PRIMARY", "CHECK", "UNIQUE"].contains(&column.as_str()) {
                self.constraint();
            } else {
                let affinity = match self.name()?.to_ascii_uppercase().as_str() {
                    "INTEGER" => Affinity::Integer,
                    "REAL" => Affinity::Real,
                    "TEXT" => Affinity::Text,
                    "BLOB" => Affinity::Blob,
                    other => return failed(format!("column type {other}")),
                };
                let (required, primary) = self.constraint();
                let mut column = Column::new(column, affinity, required);
                column.key = primary && affinity == Affinity::Integer;
                columns.push(column);
            }
            if !self.takes(",") {
                break;
            }
        }
        self.need(")")?;
        Ok(Statement::Create(Table { name, columns, rows: 0 }))
    }

    fn insert(&mut self) -> Result<Statement> {
        self.need("INTO")?;
        let table = self.name()?;
        let columns = if self.takes("(") {
            let names = self.list(Self::name)?;
            self.need(")")?;
            Some(names)
        } else {
            None
        };
        self.need("VALUES")?;
        self.need("(")?;
        let values = self.list(Self::expr)?;
        self.need(")")?;
        Ok(Statement::Insert { table, columns, values })
    }

    fn pick(&mut self) -> Result<Pick> {
        if self.takes("*") {
            return Ok(Pick::All);
        }
        if let Some(Token::Number(number)) = self.0.next_if(|t| matches!(t, Token::Number(_))) {
            return Ok(Pick::Int(parsed(&number)?));
        }
        let name = self.name()?;
        if name.eq_ignore_ascii_case("COUNT") {
            for sign in ["(", "*", ")"] {
                self.need(sign)?;
            }
            return Ok(Pick::Count);
        }
        Ok(Pick::Column(name))
    }

    fn select(&mut self) -> Result<Statement> {
        let picks = self.list(Self::pick)?;
        self.need("FROM")?;
        let table = self.name()?;
        let mut wanted = Vec::new();
        if self.takes("WHERE") {
            loop {
                let column = self.name()?;
                let equal = self.0.next_if_eq(&Token::Unequal).is_none();
                if equal {
                    self.need("=")?;
                }
                wanted.push((column, equal, self.expr()?));
                if !self.takes("AND") {
                    break;
                }
            }
        }
        let mut order = Vec::new();
        if self.takes("ORDER") {
            self.need("BY")?;
            order = self.list(|reader| {
                let name = reader.name()?;
                reader.takes("ASC");
                Ok(name)
            })?;
        }
        let mut limit = usize::MAX;
        if self.takes("LIMIT") {
            let Some(Token::Number(number)) = self.0.next() else {
                return failed("LIMIT needs a number");
            };
            limit = parsed(&number)?;
        }
        Ok(Statement::Select { picks, table, wanted, order, limit })
    }
}

fn parsed<T: FromStr>(number: &str) -> Result<T> {
    number.parse().map_err(|_| Error::Failed(format!("'{number}' is not a number")))
}

/// The statements of `sql`, each ended by `;` or the end.
pub(crate) fn parse(sql: &str) -> Result<Vec<Statement>> {
    let wrong = |e: Error| Error::Failed(format!("{e}: {}", sql.get(..300).unwrap_or(sql)));
    let mut reader = Reader(tokens(sql).map_err(wrong)?.into_iter().peekable());
    let mut out = Vec::new();
    while reader.0.peek().is_some() {
        let verb = reader.name()?.to_ascii_uppercase();
        let statement = match verb.as_str() {
            "CREATE" => reader.create(),
            "INSERT" => reader.insert(),
            "SELECT" => reader.select(),
            other => failed(format!("no {other} here")),
        };
        out.push(statement.map_err(wrong)?);
        if reader.0.peek().is_some() {
            reader.need(";").map_err(wrong)?;
        }
    }
    Ok(out)
}
