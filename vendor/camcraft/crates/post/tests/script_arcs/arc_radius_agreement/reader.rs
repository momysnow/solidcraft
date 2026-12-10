//! A reader of posted centre-format arc blocks for #4656 (our own code):
//! it follows the modal motion word, the modal plane and the written
//! position (RS-274 / ISO 6983 word address), and gives each arc block
//! with the two radii that a control computes from its written words.

pub struct ArcRead {
    pub line: String,
    /// The written in-plane start.
    pub start: (f64, f64),
    /// The distance from the written start to the centre (the increments).
    pub r_start: f64,
    /// The distance from the written end to that centre.
    pub r_end: f64,
}

fn word(tok: &str) -> Option<(char, f64)> {
    let mut cs = tok.chars();
    let l = cs.next()?;
    if !l.is_ascii_uppercase() {
        return None;
    }
    cs.as_str().parse::<f64>().ok().map(|v| (l, v))
}

/// Each `G2` / `G3` block of `program` that has a centre word. On a lathe
/// the plane is G18, X is a diameter and I is a radius.
pub fn arcs(program: &str, lathe: bool) -> Vec<ArcRead> {
    let mut out = Vec::new();
    let mut pos: [Option<f64>; 3] = [None; 3];
    let (mut motion, mut plane) = (0u32, if lathe { 18u32 } else { 17u32 });
    for raw in program.lines() {
        let code: String = raw.split(['(', ';']).next().unwrap_or("").to_string();
        let words: Vec<(char, f64)> = code.split_whitespace().filter_map(word).collect();
        let gs: Vec<u32> = words.iter().filter(|(l, _)| *l == 'G').map(|(_, v)| (*v * 10.0).round() as u32).collect();
        if gs.iter().any(|g| matches!(g, 280 | 300 | 530 | 920)) {
            continue;
        }
        for g in &gs {
            match g {
                0 | 10 | 20 | 30 => motion = g / 10,
                170 | 180 | 190 => plane = g / 10,
                _ => {}
            }
        }
        let get = |l: char| words.iter().find(|(c, _)| *c == l).map(|(_, v)| *v);
        let half = |v: Option<f64>| if lathe { v.map(|d| d / 2.0) } else { v };
        let xyz = [half(get('X')), get('Y'), get('Z')];
        if xyz.iter().all(Option::is_none) {
            continue;
        }
        let end = [xyz[0].or(pos[0]), xyz[1].or(pos[1]), xyz[2].or(pos[2])];
        let ijk = [get('I'), get('J'), get('K')];
        let (u, v) = match plane {
            18 => (2, 0),
            19 => (1, 2),
            _ => (0, 1),
        };
        if (motion == 2 || motion == 3)
            && (ijk[u].is_some() || ijk[v].is_some())
            && let (Some(su), Some(sv), Some(eu), Some(ev)) = (pos[u], pos[v], end[u], end[v])
        {
            let (iu, iv) = (ijk[u].unwrap_or(0.0), ijk[v].unwrap_or(0.0));
            out.push(ArcRead {
                line: raw.trim().to_string(),
                start: (su, sv),
                r_start: iu.hypot(iv),
                r_end: (eu - su - iu).hypot(ev - sv - iv),
            });
        }
        pos = end;
    }
    out
}

/// The largest difference of the two radii over `arcs`, and its block.
pub fn worst_gap(arcs: &[ArcRead]) -> (f64, String) {
    arcs.iter().map(|a| ((a.r_start - a.r_end).abs(), a.line.clone())).fold((0.0, String::new()), |w, g| if g.0 > w.0 { g } else { w })
}
