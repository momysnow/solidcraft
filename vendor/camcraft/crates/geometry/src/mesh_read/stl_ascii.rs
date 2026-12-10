//! ASCII STL: the `solid` / `facet normal` / `outer loop` / `vertex` /
//! `endloop` / `endfacet` / `endsolid` token lines, read one line at a
//! time. The slice reader and the stream reader share one state machine.
//!
//! Provenance: the public ASCII STL line grammar; our own state machine.

use std::io::{BufRead, BufReader, Read};

use super::stl::accepted;
use super::{MeshReadError, MAX_FACETS};
use crate::geometry::{Mesh, Point3, Triangle};

/// ASCII streamed line by line. `endsolid` stops the PARSE but the read
/// continues, because the buffer path validates the file's whole UTF-8
/// before it breaks - skipping the tail here would accept files the
/// buffer refuses, and the two paths must agree verdict-for-verdict.
pub(super) fn parse_ascii_stream<R: Read>(src: &mut BufReader<R>) -> Result<Mesh, MeshReadError> {
    let mut fsm = AsciiFsm::default();
    let mut buf = String::new();
    let mut line = 0usize;
    let mut done = false;
    loop {
        buf.clear();
        match src.read_line(&mut buf) {
            Ok(0) => break,
            Ok(_) => {}
            Err(e) if e.kind() == std::io::ErrorKind::InvalidData => {
                return Err(MeshReadError::Stl("not valid UTF-8".into()));
            }
            Err(e) => return Err(MeshReadError::Io(e)),
        }
        line += 1;
        if !done {
            done = fsm.line(&buf, line)?;
        }
    }
    fsm.finish()
}

pub(super) fn parse_ascii(data: &[u8]) -> Result<Mesh, MeshReadError> {
    let text = std::str::from_utf8(data)
        .map_err(|_| MeshReadError::Stl("not valid UTF-8".into()))?;
    let mut fsm = AsciiFsm::default();
    for (ln, raw) in text.lines().enumerate() {
        if fsm.line(raw, ln + 1)? {
            break;
        }
    }
    fsm.finish()
}

/// The ASCII grammar as a one-line-at-a-time machine, shared by the
/// buffer and streaming paths (M5.3 E): both flavors and both read
/// styles run one law, so `parse` and `parse_file` cannot drift.
#[derive(Default)]
struct AsciiFsm {
    state: State,
    verts: [Option<Point3>; 3],
    vi: usize, // vertices collected in the current facet
    facets: Vec<Triangle>,
    declared: usize,
}

impl AsciiFsm {
    /// Feed one physical line; `true` means `endsolid` closed the solid.
    fn line(&mut self, raw: &str, line: usize) -> Result<bool, MeshReadError> {
        let mut tok = raw.split_whitespace();
        let word = match tok.next() {
            Some(w) => w,
            None => return Ok(false),
        };
        match word {
            "solid" => {
                if !matches!(self.state, State::Start) {
                    return Err(MeshReadError::Stl(format!("line {line}: nested solid")));
                }
                self.state = State::InSolid;
            }
            "facet" | "outer" | "endloop" | "endfacet" | "vertex"
                if matches!(self.state, State::Start) =>
            {
                return Err(MeshReadError::Stl(format!(
                    "line {line}: '{word}' before 'solid'"
                )));
            }
            "facet" => {
                expect_next(&mut tok, "normal", line)?;
                read_f32_triple(&mut tok, line, "normal")?;
                self.state = State::InFacet;
                self.verts = [None, None, None];
                self.vi = 0;
            }
            "outer" => {
                expect_next(&mut tok, "loop", line)?;
            }
            "vertex" if matches!(self.state, State::InFacet) => {
                let p = read_f64_triple(&mut tok, line, "vertex")?;
                if self.vi < 3 {
                    self.verts[self.vi] = Some(p);
                    self.vi += 1;
                } else {
                    return Err(MeshReadError::Stl(format!("line {line}: >3 vertices")));
                }
            }
            "endloop" => {}
            "endfacet" => {
                if !matches!(self.state, State::InFacet) {
                    return Err(MeshReadError::Stl(format!("line {line}: stray endfacet")));
                }
                let (Some(a), Some(b), Some(c)) = (self.verts[0], self.verts[1], self.verts[2])
                else {
                    return Err(MeshReadError::Stl(format!(
                        "line {line}: facet has {} vertices",
                        self.vi
                    )));
                };
                self.facets
                    .push(accepted(a, b, c, || format!("line {line}: facet"))?);
                self.declared += 1;
                if self.declared > MAX_FACETS {
                    return Err(MeshReadError::TooLarge);
                }
                self.state = State::InSolid;
            }
            "endsolid" => return Ok(true),
            other => {
                return Err(MeshReadError::Stl(format!(
                    "line {line}: unknown token '{other}'"
                )));
            }
        }
        Ok(false)
    }

    /// End of input. A missing `endsolid` on a complete solid is
    /// accepted (common writer quirk); zero facets is not.
    fn finish(self) -> Result<Mesh, MeshReadError> {
        if self.declared == 0 {
            return Err(MeshReadError::Empty);
        }
        Ok(Mesh::from_facets(self.facets))
    }
}

#[derive(Default)]
enum State {
    #[default]
    Start,
    InSolid,
    InFacet,
}

fn expect_next<'a>(
    tok: &mut impl Iterator<Item = &'a str>,
    want: &str,
    line: usize,
) -> Result<(), MeshReadError> {
    match tok.next() {
        Some(w) if w == want => Ok(()),
        _ => Err(MeshReadError::Stl(format!("line {line}: expected '{want}'"))),
    }
}

fn read_f32_triple<'a>(
    tok: &mut impl Iterator<Item = &'a str>,
    line: usize,
    what: &str,
) -> Result<[f32; 3], MeshReadError> {
    let vals = read_float_triple::<f32>(tok, line, what)?;
    if !vals.iter().all(|v| v.is_finite()) {
        return Err(MeshReadError::Stl(format!(
            "line {line}: non-finite {what} value"
        )));
    }
    Ok(vals)
}

fn read_f64_triple<'a>(
    tok: &mut impl Iterator<Item = &'a str>,
    line: usize,
    what: &str,
) -> Result<Point3, MeshReadError> {
    let t = read_float_triple::<f64>(tok, line, what)?;
    let p = Point3::new(t[0], t[1], t[2]);
    if !p.is_finite() {
        return Err(MeshReadError::Stl(format!("line {line}: non-finite {what}")));
    }
    Ok(p)
}

/// Reads exactly 3 whitespace-separated floats from the caller's token
/// iterator.
fn read_float_triple<'a, T>(
    tok: &mut impl Iterator<Item = &'a str>,
    line: usize,
    what: &str,
) -> Result<[T; 3], MeshReadError>
where
    T: std::str::FromStr,
{
    Ok([
        parse_one(tok, line, what)?,
        parse_one(tok, line, what)?,
        parse_one(tok, line, what)?,
    ])
}

fn parse_one<'a, T>(
    tok: &mut impl Iterator<Item = &'a str>,
    line: usize,
    what: &str,
) -> Result<T, MeshReadError>
where
    T: std::str::FromStr,
{
    let word = tok
        .next()
        .ok_or_else(|| MeshReadError::Stl(format!("line {line}: expected a {what} value")))?;
    word.parse::<T>()
        .map_err(|_| MeshReadError::Stl(format!("line {line}: bad {what} value '{word}'")))
}
