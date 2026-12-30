// SPDX-License-Identifier: GPL-3.0-or-later

//! What a cell holds, and the Rust types that go in and come out, by `rusqlite`'s rules.

use crate::{Result, failed};

/// A cell.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Value {
    /// Nothing.
    #[default]
    Null,
    /// A whole number.
    Integer(i64),
    /// A float, never a NaN.
    Real(f64),
    /// Text.
    Text(String),
    /// Bytes.
    Blob(Vec<u8>),
}

/// A type that can be a parameter.
pub trait ToSql {
    /// It as a cell.
    fn to_sql(&self) -> Result<Value>;
}

/// A type a cell can be read as.
pub trait FromSql: Sized {
    /// The cell as it, or in words what the cell held.
    fn from_sql(value: Value) -> Result<Self, String>;
}

fn unfit<T>(value: &Value) -> Result<T, String> {
    Err(match value {
        Value::Null => "Null".into(),
        Value::Integer(value) => format!("Integer {value}"),
        Value::Real(value) => format!("Real {value}"),
        Value::Text(_) => "Text".into(),
        Value::Blob(_) => "Blob".into(),
    })
}

macro_rules! whole {
    ($($t:ty)*) => {$(
        impl ToSql for $t {
            fn to_sql(&self) -> Result<Value> {
                match i64::try_from(*self) {
                    Ok(value) => Ok(Value::Integer(value)),
                    Err(_) => failed(format!("{self} does not fit 64 signed bits")),
                }
            }
        }
        impl FromSql for $t {
            fn from_sql(value: Value) -> Result<Self, String> {
                match value {
                    Value::Integer(whole) => whole.try_into().or_else(|_| unfit(&value)),
                    _ => unfit(&value),
                }
            }
        }
    )*};
}
whole!(i8 i16 i32 i64 isize u8 u16 u32 u64 usize);

impl ToSql for bool {
    fn to_sql(&self) -> Result<Value> {
        Ok(Value::Integer(i64::from(*self)))
    }
}

impl FromSql for bool {
    fn from_sql(value: Value) -> Result<Self, String> {
        i64::from_sql(value).map(|value| value != 0)
    }
}

impl ToSql for f64 {
    // SQLite stores a NaN as NULL.
    fn to_sql(&self) -> Result<Value> {
        Ok(if self.is_nan() { Value::Null } else { Value::Real(*self) })
    }
}

impl FromSql for f64 {
    fn from_sql(value: Value) -> Result<Self, String> {
        match value {
            Value::Real(value) => Ok(value),
            Value::Integer(value) => Ok(value as f64),
            _ => unfit(&value),
        }
    }
}

impl ToSql for f32 {
    fn to_sql(&self) -> Result<Value> {
        f64::from(*self).to_sql()
    }
}

impl FromSql for f32 {
    fn from_sql(value: Value) -> Result<Self, String> {
        f64::from_sql(value).map(|value| value as f32)
    }
}

impl ToSql for str {
    fn to_sql(&self) -> Result<Value> {
        Ok(Value::Text(self.to_owned()))
    }
}

impl ToSql for String {
    fn to_sql(&self) -> Result<Value> {
        self.as_str().to_sql()
    }
}

impl FromSql for String {
    fn from_sql(value: Value) -> Result<Self, String> {
        match value {
            Value::Text(text) => Ok(text),
            _ => unfit(&value),
        }
    }
}

impl ToSql for [u8] {
    fn to_sql(&self) -> Result<Value> {
        Ok(Value::Blob(self.to_vec()))
    }
}

impl ToSql for Vec<u8> {
    fn to_sql(&self) -> Result<Value> {
        self.as_slice().to_sql()
    }
}

impl FromSql for Vec<u8> {
    fn from_sql(value: Value) -> Result<Self, String> {
        match value {
            Value::Blob(bytes) => Ok(bytes),
            _ => unfit(&value),
        }
    }
}

impl<T: ToSql> ToSql for Option<T> {
    fn to_sql(&self) -> Result<Value> {
        self.as_ref().map_or(Ok(Value::Null), ToSql::to_sql)
    }
}

impl<T: FromSql> FromSql for Option<T> {
    fn from_sql(value: Value) -> Result<Self, String> {
        if value == Value::Null { Ok(None) } else { T::from_sql(value).map(Some) }
    }
}

impl<T: ToSql + ?Sized> ToSql for &T {
    fn to_sql(&self) -> Result<Value> {
        (**self).to_sql()
    }
}
