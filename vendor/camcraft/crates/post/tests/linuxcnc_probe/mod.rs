//! Test-only: a LinuxCNC / PathPilot controller evaluator for probing
//! programs (`G38.2`, `G38.3`, `G10 L20`, `G43 H`, `G54..G59.3`, `G92`,
//! `#5061..#5063`, `#5070`, `#5420..#5422`, `#<_task>`, `o<n> if`/`endif`).
//!
//! Provenance: public LinuxCNC G-code reference (G10 L20, G38.n, G43,
//! G92, O-code conditionals, `#<_task>` and numbered parameters).
//! Our own test code.
#![allow(dead_code)]

pub mod expr;
mod motion;

use expr::{Cursor, Vars};
use motion::{dist, machine_to_wcs, parse_o_endif, probe_to, split_comment, sweep, wcs_to_machine, ProbeHit};
use std::collections::HashMap;

pub type Pt = [f64; 3];

#[derive(Clone, Debug, PartialEq)]
pub enum Stop {
    M2,
    M30,
    Eof,
    Halt(String),
    Alarm(u32, String),
    Crash(usize, Pt),
}

#[derive(Clone, Debug, Default)]
pub struct Config {
    pub offsets: [Pt; 9],
    pub rotations: [f64; 9],
    pub tool_tlo: HashMap<u32, f64>,
    pub g92: Pt,
    pub task: bool,
}

#[derive(Clone, Debug)]
pub struct Run {
    pub stop: Stop,
    pub offsets: [Pt; 9],
    pub g92: Pt,
    pub active: usize,
    pub tlo: f64,
    pub last_tip: Option<Pt>,
    pub trips: Vec<Pt>,
    pub probe_tlos: Vec<f64>,
    pub debug_lines: Vec<String>,
}

struct Ctl<'a> {
    material: &'a dyn Fn(Pt) -> bool,
    vars: HashMap<u32, f64>,
    offsets: [Pt; 9],
    rotations: [f64; 9],
    tool_tlo: HashMap<u32, f64>,
    selected_tool: u32,
    tlo: f64,
    g92: Pt,
    active: usize,
    abs: bool,
    inch: bool,
    task: bool,
    motion: u32,
    pos: Option<Pt>,
    z_only: Option<f64>,
    skip: Pt,
    tripped: bool,
    trips: Vec<Pt>,
    probe_tlos: Vec<f64>,
    debug_lines: Vec<String>,
}

impl Vars for Ctl<'_> {
    fn read(&self, n: u32) -> Result<f64, String> {
        let scale = self.scale();
        match n {
            5061..=5063 => Ok(self.skip[(n - 5061) as usize]),
            5070 => Ok(if self.tripped { 1.0 } else { 0.0 }),
            5221..=5383 if (n - 5221) % 20 < 3 => {
                let k = (n - 5221) as usize;
                Ok(self.offsets[k / 20][k % 20] / scale)
            }
            5230..=5390 if (n - 5230).is_multiple_of(20) => Ok(self.rotations[((n - 5230) / 20) as usize]),
            5420..=5422 => {
                let p = self.pos.ok_or("read of #5420..#5422 before position is known")?;
                Ok(self.to_wcs(p)[(n - 5420) as usize])
            }
            _ => self.vars.get(&n).copied().ok_or_else(|| format!("read of vacant #{n}")),
        }
    }

    fn read_named(&self, name: &str) -> Result<f64, String> {
        match name {
            "_TASK" => Ok(if self.task { 1.0 } else { 0.0 }),
            _ => Err(format!("unknown named parameter #<{name}>")),
        }
    }
}

pub fn run(program: &str, cfg: Config, material: &dyn Fn(Pt) -> bool) -> Result<Run, String> {
    let mut c = Ctl {
        material,
        vars: HashMap::new(),
        offsets: cfg.offsets,
        rotations: cfg.rotations,
        tool_tlo: cfg.tool_tlo,
        selected_tool: 0,
        tlo: 0.0,
        g92: cfg.g92,
        active: 0,
        abs: true,
        inch: false,
        task: cfg.task,
        motion: 0,
        pos: None,
        z_only: None,
        skip: [0.0; 3],
        tripped: false,
        trips: Vec::new(),
        probe_tlos: Vec::new(),
        debug_lines: Vec::new(),
    };
    let lines: Vec<&str> = program.lines().collect();
    let mut pc = 0usize;
    while let Some(line) = lines.get(pc) {
        let n = pc + 1;
        pc += 1;
        match c.line(line, n).map_err(|e| format!("line {n} {line:?}: {e}"))? {
            Flow::Next => {}
            Flow::SkipIf(o_num) => {
                let found = lines.iter().enumerate().skip(pc).find_map(|(i, l)| (parse_o_endif(l) == Some(o_num)).then_some(i + 1));
                pc = found.ok_or_else(|| format!("line {n}: missing o{o_num} endif"))?;
            }
            Flow::Stop(stop) => return Ok(c.finish(stop)),
        }
    }
    Ok(c.finish(Stop::Eof))
}

enum Flow {
    Next,
    SkipIf(u32),
    Stop(Stop),
}

impl Ctl<'_> {
    fn scale(&self) -> f64 {
        if self.inch { 25.4 } else { 1.0 }
    }

    fn tip(&self, m: Pt) -> Pt {
        [m[0], m[1], m[2] - self.tlo]
    }

    fn to_wcs(&self, m: Pt) -> Pt {
        let w = machine_to_wcs(m, self.offsets[self.active], self.g92, self.tlo, self.rotations[self.active]);
        let s = self.scale();
        [w[0] / s, w[1] / s, w[2] / s]
    }

    fn finish(&self, stop: Stop) -> Run {
        Run {
            stop,
            offsets: self.offsets,
            g92: self.g92,
            active: self.active,
            tlo: self.tlo,
            last_tip: self.pos.map(|p| self.tip(p)),
            trips: self.trips.clone(),
            probe_tlos: self.probe_tlos.clone(),
            debug_lines: self.debug_lines.clone(),
        }
    }

    fn line(&mut self, raw: &str, n: usize) -> Result<Flow, String> {
        let (code, note) = split_comment(raw);
        if note.trim_start().to_ascii_uppercase().starts_with("DEBUG,") {
            self.debug_lines.push(note.clone());
        }
        let mut cur = Cursor::new(&code);
        if cur.done() || cur.peek() == Some(b'%') {
            return Ok(Flow::Next);
        }
        if cur.kw("O") {
            let o_num = cur.u32_digits()?;
            if cur.kw("IF[") {
                let yes = cur.cond(self)?;
                cur.want("]")?;
                if !cur.done() {
                    return Err(format!("trailing text after if: {:?}", cur.rest()));
                }
                return Ok(if yes { Flow::Next } else { Flow::SkipIf(o_num) });
            }
            if (cur.kw("ENDIF") && cur.done()) || cur.done() {
                return Ok(Flow::Next);
            }
            return Err(format!("unsupported O-word {:?}", cur.rest()));
        }
        if cur.kw("N") {
            cur.num()?;
        }
        if cur.peek() == Some(b'#') {
            return self.assign(&mut cur);
        }
        self.block(&mut cur, n, &note)
    }

    fn assign(&mut self, cur: &mut Cursor) -> Result<Flow, String> {
        cur.want("#")?;
        let to = cur.var_no(self)?;
        cur.want("=")?;
        let v = cur.expr(self)?;
        if !cur.done() {
            return Err(format!("trailing text {:?}", cur.rest()));
        }
        match to {
            100..=199 | 500..=999 => {
                self.vars.insert(to, v);
                Ok(Flow::Next)
            }
            _ => Err(format!("#{to} is not a writable variable")),
        }
    }

    fn block(&mut self, cur: &mut Cursor, n: usize, note: &str) -> Result<Flow, String> {
        let mut words: Vec<(char, f64)> = Vec::new();
        while !cur.done() {
            let l = cur.letter().ok_or_else(|| format!("expected an address at {:?}", cur.rest()))?;
            words.push((l, cur.unary(self)?));
        }
        let get = |l: char| words.iter().find(|(c, _)| *c == l).map(|(_, v)| *v);
        let has_g = |target: i64| words.iter().any(|(c, v)| *c == 'G' && (*v * 10.0).round() as i64 == target);
        let (mut probe_contact, mut probe_guard) = (false, false);
        let (mut g10, mut g53, mut home, mut g43, mut g92_set) = (false, false, false, false, false);
        let mut stop: Option<Stop> = None;
        for (l, v) in &words {
            let code = (v * 10.0).round() as i64;
            match (l, code) {
                ('G', 0 | 10) => self.motion = code as u32,
                ('G', 200) => self.inch = true,
                ('G', 210) => self.inch = false,
                ('G', 382) => probe_contact = true,
                ('G', 383) => probe_guard = true,
                ('G', 900) => self.abs = true,
                ('G', 910) => self.abs = false,
                ('G', 100) => g10 = true,
                ('G', 530) => g53 = true,
                ('G', 280 | 300) => home = true,
                ('G', 430) => g43 = true,
                ('G', 490) => self.tlo = 0.0,
                ('G', 920) => g92_set = true,
                ('G', 921) => self.g92 = [0.0; 3],
                ('G', 540..=590) if code % 10 == 0 => self.active = (code / 10 - 54) as usize,
                ('G', 591..=593) => self.active = (6 + (code - 591)) as usize,
                ('G', 170 | 400 | 610 | 640 | 800 | 911 | 940 | 970) => {}
                ('M', 0) => stop = Some(Stop::Halt(note.trim().to_owned())),
                ('M', 20) => stop = Some(Stop::M2),
                ('M', 300) => stop = Some(Stop::M30),
                ('M', 50 | 60) | ('F' | 'S', _) => {}
                ('T', _) => self.selected_tool = v.round() as u32,
                ('H', _) if g43 || has_g(430) => {}
                ('L', _) if g10 || has_g(100) => {}
                ('P', _) if g10 || has_g(100) || has_g(640) => {}
                ('X' | 'Y' | 'Z', _) => {}
                _ => return Err(format!("{l}{v} is not modelled")),
            }
        }
        let finish = |s: Option<Stop>| s.map_or(Flow::Next, Flow::Stop);
        if g43 { self.tlo = self.tool_tlo.get(&get('H').map_or(self.selected_tool, |v| v.round() as u32)).copied().unwrap_or(0.0); }
        let scale = self.scale();
        if g10 {
            let l_code = get('L').ok_or("G10 needs L")?;
            let p = get('P').ok_or("G10 needs P")?;
            if !(1.0..=9.0).contains(&p) || p.fract() != 0.0 { return Err(format!("G10 P{p} is not G54..G59.3")); }
            let slot = p as usize - 1;
            match l_code.round() as i64 {
                2 => for (a, ax) in ['X', 'Y', 'Z'].into_iter().enumerate() { if let Some(v) = get(ax) { self.offsets[slot][a] = v * scale; } },
                20 => {
                    let cur_m = self.pos.ok_or("G10 L20 before position is known")?;
                    let cur_w = machine_to_wcs(cur_m, self.offsets[slot], self.g92, self.tlo, self.rotations[slot]);
                    let w = [
                        get('X').map_or(cur_w[0], |v| v * scale),
                        get('Y').map_or(cur_w[1], |v| v * scale),
                        get('Z').map_or(cur_w[2], |v| v * scale),
                    ];
                    let shifted = wcs_to_machine(w, [0.0; 3], self.g92, self.tlo, self.rotations[slot]);
                    for (a, ax) in ['X', 'Y', 'Z'].into_iter().enumerate() { if get(ax).is_some() { self.offsets[slot][a] = cur_m[a] - shifted[a]; } }
                }
                _ => return Err(format!("G10 L{l_code} is not modelled")),
            }
            return Ok(finish(stop));
        }
        if g92_set {
            let cur_m = self.pos.ok_or("G92 before position is known")?;
            let cur_w = machine_to_wcs(cur_m, self.offsets[self.active], self.g92, self.tlo, self.rotations[self.active]);
            for (a, ax) in ['X', 'Y', 'Z'].into_iter().enumerate() {
                if let Some(v) = get(ax) {
                    self.g92[a] += cur_w[a] - v * scale;
                }
            }
            return Ok(finish(stop));
        }
        if home {
            self.pos = None;
            self.z_only = None;
            return Ok(finish(stop));
        }
        let given = [get('X'), get('Y'), get('Z')];
        if given.iter().all(Option::is_none) {
            return Ok(finish(stop));
        }
        if g53 {
            if self.pos.is_none()
                && given[0].is_none()
                && given[1].is_none()
                && let Some(z) = given[2]
            {
                self.z_only = Some(if self.abs { z * scale } else { self.z_only.unwrap_or(0.0) + z * scale });
                return Ok(finish(stop));
            }
            let cur = self.pos.unwrap_or([0.0, 0.0, self.z_only.unwrap_or(0.0)]);
            let end = [0, 1, 2].map(|a| match given[a] {
                Some(v) if self.abs => v * scale,
                Some(v) => cur[a] + v * scale,
                None => cur[a],
            });
            if self.task
                && self.pos.is_some()
                && let Some(hit) = sweep(self.material, self.tlo, self.pos, end)
            {
                return Ok(Flow::Stop(Stop::Crash(n, hit)));
            }
            self.pos = Some(end);
            return Ok(finish(stop));
        }
        if let (None, None, Some(z), None, true, false, false) =
            (given[0], given[1], given[2], self.pos, self.abs, probe_contact, probe_guard)
        {
            self.z_only = Some(wcs_to_machine([0.0, 0.0, z * scale], self.offsets[self.active], self.g92, self.tlo, self.rotations[self.active])[2]);
            return Ok(finish(stop));
        }
        let end = if self.abs {
            let cur_w = self.pos.map(|p| machine_to_wcs(p, self.offsets[self.active], self.g92, self.tlo, self.rotations[self.active]));
            let mut w = [0.0; 3];
            for a in 0..3 {
                w[a] = match (given[a], cur_w) {
                    (Some(v), _) => v * scale,
                    (None, Some(cw)) => cw[a],
                    (None, None) if a == 2 && self.z_only.is_some() => {
                        machine_to_wcs([0.0, 0.0, self.z_only.unwrap_or_default()], self.offsets[self.active], self.g92, self.tlo, self.rotations[self.active])[2]
                    }
                    _ => return Err("move from an unknown position".into()),
                };
            }
            wcs_to_machine(w, self.offsets[self.active], self.g92, self.tlo, self.rotations[self.active])
        } else {
            let p = self.pos.ok_or("incremental move from an unknown position")?;
            [0, 1, 2].map(|a| p[a] + given[a].unwrap_or(0.0) * scale)
        };
        if probe_contact || probe_guard {
            let from = self.pos.ok_or("G38 from an unknown position")?;
            if dist(from, end) < 1e-9 {
                return Err("zero-length probe move".into());
            }
            if probe_contact {
                self.probe_tlos.push(self.tlo);
            }
            if !self.task {
                self.pos = Some(end);
                self.tripped = false;
                self.skip = self.to_wcs(end);
                return Ok(finish(stop));
            }
            match probe_to(self.material, self.tlo, from, end) {
                ProbeHit::AlreadyTripped => return Ok(Flow::Stop(Stop::Alarm(0, "PROBE ALREADY TRIPPED".into()))),
                ProbeHit::Tripped(at) => {
                    self.pos = Some(at);
                    self.tripped = true;
                    self.skip = self.to_wcs(at);
                    if probe_contact {
                        self.trips.push(self.tip(at));
                    }
                }
                ProbeHit::NoContact => {
                    self.pos = Some(end);
                    self.tripped = false;
                    self.skip = self.to_wcs(end);
                    if probe_contact {
                        return Ok(Flow::Stop(Stop::Alarm(0, "G38.2 NO CONTACT".into())));
                    }
                }
            }
            return Ok(finish(stop));
        }
        if self.task
            && let Some(hit) = sweep(self.material, self.tlo, self.pos, end)
        {
            return Ok(Flow::Stop(Stop::Crash(n, hit)));
        }
        self.pos = Some(end);
        Ok(finish(stop))
    }
}
