//! LinuxCNC expression and O-word condition reader for probing tests (#2682, #4521).
//! Supports `#n`, `#[expr]`, `#<named>`, `[ ]`, `ABS[ ]`, `+ - * /`,
//! comparisons (`EQ NE GT LT GE LE`), and logical `AND` / `OR`.
//!
//! Provenance: public LinuxCNC G-code reference (expressions, named
//! parameters `#<_task>`, binary operators); our own test code.

/// One block, upper-cased with whitespace removed.
pub struct Cursor {
    b: Vec<u8>,
    i: usize,
}

/// Variable store for numbered and named LinuxCNC parameters.
pub trait Vars {
    fn read(&self, n: u32) -> Result<f64, String>;
    fn read_named(&self, name: &str) -> Result<f64, String>;
}

const EQ_TOL: f64 = 1e-6;

impl Cursor {
    pub fn new(text: &str) -> Self {
        let b = text.bytes().filter(|c| !c.is_ascii_whitespace()).map(|c| c.to_ascii_uppercase()).collect();
        Self { b, i: 0 }
    }

    pub fn done(&self) -> bool {
        self.i >= self.b.len()
    }

    pub fn peek(&self) -> Option<u8> {
        self.b.get(self.i).copied()
    }

    pub fn peek_kw(&self, k: &str) -> bool {
        self.b.get(self.i..).is_some_and(|r| r.starts_with(k.as_bytes()))
    }

    pub fn rest(&self) -> String {
        String::from_utf8_lossy(self.b.get(self.i..).unwrap_or(&[])).into_owned()
    }

    pub fn kw(&mut self, k: &str) -> bool {
        let hit = self.peek_kw(k);
        if hit {
            self.i += k.len();
        }
        hit
    }

    pub fn want(&mut self, k: &str) -> Result<(), String> {
        if self.kw(k) {
            Ok(())
        } else {
            Err(format!("expected {k} at {:?}", self.rest()))
        }
    }

    pub fn num(&mut self) -> Result<f64, String> {
        let start = self.i;
        while self.peek().is_some_and(|c| c.is_ascii_digit() || c == b'.') {
            self.i += 1;
        }
        let s = String::from_utf8_lossy(self.b.get(start..self.i).unwrap_or(&[])).into_owned();
        s.parse::<f64>().map_err(|_| format!("expected a number at {:?}", self.rest()))
    }

    pub fn u32_digits(&mut self) -> Result<u32, String> {
        let start = self.i;
        while self.peek().is_some_and(|c| c.is_ascii_digit()) {
            self.i += 1;
        }
        let s = String::from_utf8_lossy(self.b.get(start..self.i).unwrap_or(&[])).into_owned();
        s.parse::<u32>().map_err(|_| format!("expected integer at {:?}", self.rest()))
    }

    pub fn letter(&mut self) -> Option<char> {
        let c = self.peek().filter(u8::is_ascii_uppercase)?;
        self.i += 1;
        Some(c as char)
    }

    pub fn var_no(&mut self, v: &dyn Vars) -> Result<u32, String> {
        let n = if self.peek() == Some(b'[') { self.primary(v)? } else { self.num()? };
        if n < 0.0 || n.fract() != 0.0 || n > 99_999.0 {
            return Err(format!("#{n} is not a variable number"));
        }
        Ok(n as u32)
    }

    fn named_param(&mut self) -> Result<String, String> {
        self.want("<")?;
        let start = self.i;
        while self.peek().is_some_and(|c| c != b'>') {
            self.i += 1;
        }
        let s = String::from_utf8_lossy(self.b.get(start..self.i).unwrap_or(&[])).into_owned();
        self.want(">")?;
        if s.is_empty() {
            return Err("empty named parameter #<>".into());
        }
        Ok(s)
    }

    pub fn expr(&mut self, v: &dyn Vars) -> Result<f64, String> {
        let mut a = self.term(v)?;
        loop {
            if self.kw("+") {
                a += self.term(v)?;
            } else if self.kw("-") {
                a -= self.term(v)?;
            } else {
                return Ok(a);
            }
        }
    }

    fn term(&mut self, v: &dyn Vars) -> Result<f64, String> {
        let mut a = self.unary(v)?;
        loop {
            if self.kw("*") {
                a *= self.unary(v)?;
            } else if self.kw("/") {
                let d = self.unary(v)?;
                if d == 0.0 {
                    return Err("division by zero".into());
                }
                a /= d;
            } else {
                return Ok(a);
            }
        }
    }

    pub fn unary(&mut self, v: &dyn Vars) -> Result<f64, String> {
        if self.kw("-") {
            return Ok(-self.unary(v)?);
        }
        if self.kw("+") {
            return self.unary(v);
        }
        self.primary(v)
    }

    fn primary(&mut self, v: &dyn Vars) -> Result<f64, String> {
        if self.kw("[") {
            let a = self.expr(v)?;
            self.want("]")?;
            return Ok(a);
        }
        if self.kw("ABS[") {
            let a = self.expr(v)?;
            self.want("]")?;
            return Ok(a.abs());
        }
        if self.kw("#") {
            if self.peek() == Some(b'<') {
                let name = self.named_param()?;
                return v.read_named(&name);
            }
            let n = self.var_no(v)?;
            return v.read(n);
        }
        self.num()
    }

    /// Logical `AND` / `OR` evaluated left-to-right at equal precedence inside `o<n> if [...]`.
    pub fn cond(&mut self, v: &dyn Vars) -> Result<bool, String> {
        let mut a = self.cond_atom(v)?;
        loop {
            if self.kw("AND") {
                let b = self.cond_atom(v)?;
                a = a && b;
            } else if self.kw("OR") {
                let b = self.cond_atom(v)?;
                a = a || b;
            } else {
                return Ok(a);
            }
        }
    }

    fn cond_atom(&mut self, v: &dyn Vars) -> Result<bool, String> {
        let saved = self.i;
        if self.kw("[") {
            if let Ok(inner) = self.cond(v)
                && self.want("]").is_ok()
                && (self.done() || self.peek_kw("AND") || self.peek_kw("OR") || self.peek() == Some(b']'))
            {
                return Ok(inner);
            }
            self.i = saved;
        }
        let a = self.expr(v)?;
        for (op, f) in [
            ("EQ", (|a, b| (a - b).abs() <= EQ_TOL) as fn(f64, f64) -> bool),
            ("NE", |a, b| (a - b).abs() > EQ_TOL),
            ("GT", |a, b| a > b),
            ("LT", |a, b| a < b),
            ("GE", |a, b| a >= b - EQ_TOL),
            ("LE", |a, b| a <= b + EQ_TOL),
        ] {
            if self.kw(op) {
                let b = self.expr(v)?;
                return Ok(f(a, b));
            }
        }
        if self.done() || self.peek_kw("AND") || self.peek_kw("OR") || self.peek() == Some(b']') {
            return Ok(a.abs() > EQ_TOL);
        }
        Err(format!("expected a comparison at {:?}", self.rest()))
    }
}
