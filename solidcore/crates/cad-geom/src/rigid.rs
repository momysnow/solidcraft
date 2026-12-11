//! Rigid motions of the plane, applied exactly to every kind of profile segment, and of space.
//!
//! Not upstream (SolidCraft's sheet development, moved here from SolidCraft's `crates/math`).
//!
//! Deviations: none (no upstream counterpart). No recursion.

use crate::det;
use crate::plane_geom::PlaneGeom;
use crate::vec_geom::{Vec2Geom, Vec3Geom};
use cad_values::{Loop2, Plane, Region2, Seg2};
use cad_values::{Vec2, Vec3};

/// How far from a unit vector, or from square to another, a frame's axis may be.
const FRAME_TOL: f64 = 1e-9;

/// A rigid motion of the plane: a turn about the origin (its cosine and sine), then a shift. It
/// never reflects, so a panel keeps its handedness and an arc its sense of turning.
///
/// Its parts are private, so no value scales or reflects: it is made only by its constructors,
/// as the kernel's `develop::rigid::Rigid2` is.
///
/// ```compile_fail
/// use cad_geom::rigid::Rigid2;
/// use cad_values::Vec2;
/// let scaled = Rigid2 { cos: 2.0, sin: 0.0, shift: Vec2::ZERO };
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rigid2 {
    /// The turn's cosine.
    cos: f64,
    /// The turn's sine.
    sin: f64,
    /// The shift after the turn.
    shift: Vec2,
}

impl Rigid2 {
    /// The motion that moves nothing.
    pub const IDENTITY: Rigid2 = Rigid2 {
        cos: 1.0,
        sin: 0.0,
        shift: Vec2::ZERO,
    };

    /// The turn by `angle` radians about the origin.
    #[must_use]
    pub fn turn(angle: f64) -> Rigid2 {
        Rigid2 {
            cos: det::cos(angle),
            sin: det::sin(angle),
            shift: Vec2::ZERO,
        }
    }

    /// The pure shift by `by`, no turn.
    #[must_use]
    pub fn shifted(by: Vec2) -> Rigid2 {
        Rigid2 {
            cos: 1.0,
            sin: 0.0,
            shift: by,
        }
    }

    /// The turn that takes the x axis to the unit direction `dir`, then the shift `shift`. `dir`
    /// must have length one: its parts become the turn's cosine and sine as they are.
    #[must_use]
    pub fn along_unit(dir: Vec2, shift: Vec2) -> Rigid2 {
        Rigid2 {
            cos: dir.x,
            sin: dir.y,
            shift,
        }
    }

    /// This motion, then a shift by `by`.
    #[must_use]
    pub fn then_shift(&self, by: Vec2) -> Rigid2 {
        Rigid2 {
            shift: self.shift + by,
            ..*self
        }
    }

    /// The turn's cosine.
    #[must_use]
    pub fn cos(&self) -> f64 {
        self.cos
    }

    /// The turn's sine.
    #[must_use]
    pub fn sin(&self) -> f64 {
        self.sin
    }

    /// The shift after the turn.
    #[must_use]
    pub fn shift(&self) -> Vec2 {
        self.shift
    }

    /// The motion that puts the point `from` on `to` and turns the direction `from_dir` to
    /// `to_dir`. `None` when either direction has no length.
    #[must_use]
    pub fn onto(from: Vec2, from_dir: Vec2, to: Vec2, to_dir: Vec2) -> Option<Rigid2> {
        let (f, t) = (from_dir.normalized()?, to_dir.normalized()?);
        let (cos, sin) = (f.dot(t), f.cross(t));
        let turned = Rigid2 {
            cos,
            sin,
            shift: Vec2::ZERO,
        };
        Some(Rigid2 {
            shift: to - turned.vector(from),
            ..turned
        })
    }

    /// The turn this motion makes, in radians.
    #[must_use]
    pub fn angle(&self) -> f64 {
        det::atan2(self.sin, self.cos)
    }

    /// A vector turned.
    #[must_use]
    pub fn vector(&self, v: Vec2) -> Vec2 {
        Vec2::new(
            self.cos * v.x - self.sin * v.y,
            self.sin * v.x + self.cos * v.y,
        )
    }

    /// A point moved.
    #[must_use]
    pub fn point(&self, p: Vec2) -> Vec2 {
        self.vector(p) + self.shift
    }

    /// This motion, then `next`.
    #[must_use]
    pub fn then(&self, next: &Rigid2) -> Rigid2 {
        let turn = Rigid2 {
            shift: Vec2::ZERO,
            ..*next
        };
        Rigid2 {
            cos: next.cos * self.cos - next.sin * self.sin,
            sin: next.sin * self.cos + next.cos * self.sin,
            shift: turn.vector(self.shift) + next.shift,
        }
    }

    /// The motion undone.
    #[must_use]
    pub fn inverse(&self) -> Rigid2 {
        let back = Rigid2 {
            cos: self.cos,
            sin: -self.sin,
            shift: Vec2::ZERO,
        };
        Rigid2 {
            shift: -back.vector(self.shift),
            ..back
        }
    }

    /// A segment moved: control points move, and an arc keeps its radius and sweep and turns
    /// its start angle. Exact for every kind of segment, since a rigid motion maps each one to
    /// one of its own kind.
    #[must_use]
    pub fn seg(&self, s: &Seg2) -> Seg2 {
        match *s {
            Seg2::Line { a, b } => Seg2::Line {
                a: self.point(a),
                b: self.point(b),
            },
            Seg2::Arc {
                center,
                radius,
                start,
                sweep,
            } => Seg2::Arc {
                center: self.point(center),
                radius,
                start: start + self.angle(),
                sweep,
            },
            Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic {
                p0: self.point(p0),
                p1: self.point(p1),
                p2: self.point(p2),
                p3: self.point(p3),
            },
            Seg2::Conic { a, apex, b, w } => Seg2::Conic {
                a: self.point(a),
                apex: self.point(apex),
                b: self.point(b),
                w,
            },
            Seg2::Bezier { n, mut p } => {
                // Only the first n + 1 points are the curve's; the unused tail stays zero.
                for q in p.iter_mut().take(usize::from(n) + 1) {
                    *q = self.point(*q);
                }
                Seg2::Bezier { n, p }
            }
        }
    }

    /// A loop moved, segment by segment.
    #[must_use]
    pub fn loop2(&self, l: &Loop2) -> Loop2 {
        Loop2 {
            segs: l.segs.iter().map(|s| self.seg(s)).collect(),
        }
    }

    /// A region moved, loop by loop.
    #[must_use]
    pub fn region(&self, r: &Region2) -> Region2 {
        Region2 {
            outer: self.loop2(&r.outer),
            holes: r.holes.iter().map(|h| self.loop2(h)).collect(),
        }
    }
}

/// A rigid motion of space: a turn that puts the axes on `x`, `y` and `z` (unit vectors, square
/// to each other and right-handed), then a shift. It never reflects.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rigid3 {
    /// Where the x axis goes.
    pub x: Vec3,
    /// Where the y axis goes.
    pub y: Vec3,
    /// Where the z axis goes.
    pub z: Vec3,
    /// The shift after the turn.
    pub shift: Vec3,
}

impl Rigid3 {
    /// The motion that moves nothing.
    pub const IDENTITY: Rigid3 = Rigid3 {
        x: Vec3::X,
        y: Vec3::Y,
        z: Vec3::Z,
        shift: Vec3::ZERO,
    };

    /// The frame at `origin` whose axes are `x`, `y` and `x × y`. `None` unless `x` and `y` are
    /// unit vectors square to each other, within [`FRAME_TOL`].
    #[must_use]
    pub fn frame(origin: Vec3, x: Vec3, y: Vec3) -> Option<Rigid3> {
        let unit = |v: Vec3| (v.len() - 1.0).abs() <= FRAME_TOL;
        (origin.is_finite() && unit(x) && unit(y) && x.dot(y).abs() <= FRAME_TOL).then(|| Rigid3 {
            x,
            y,
            z: x.cross(y),
            shift: origin,
        })
    }

    /// A vector turned.
    #[must_use]
    pub fn vector(&self, v: Vec3) -> Vec3 {
        self.x * v.x + self.y * v.y + self.z * v.z
    }

    /// A point moved.
    #[must_use]
    pub fn point(&self, p: Vec3) -> Vec3 {
        self.vector(p) + self.shift
    }

    /// This motion, then `next`.
    #[must_use]
    pub fn then(&self, next: &Rigid3) -> Rigid3 {
        Rigid3 {
            x: next.vector(self.x),
            y: next.vector(self.y),
            z: next.vector(self.z),
            shift: next.point(self.shift),
        }
    }

    /// The motion undone.
    #[must_use]
    pub fn inverse(&self) -> Rigid3 {
        // The turn's transpose.
        let (x, y, z) = (self.x, self.y, self.z);
        let back = Rigid3 {
            x: Vec3::new(x.x, y.x, z.x),
            y: Vec3::new(x.y, y.y, z.y),
            z: Vec3::new(x.z, y.z, z.z),
            shift: Vec3::ZERO,
        };
        Rigid3 {
            shift: -back.vector(self.shift),
            ..back
        }
    }

    /// The angle of the turn from this motion's to `other`'s, in radians.
    #[must_use]
    pub fn angle_to(&self, other: &Rigid3) -> f64 {
        let trace = self.x.dot(other.x) + self.y.dot(other.y) + self.z.dot(other.z);
        det::acos(((trace - 1.0) / 2.0).clamp(-1.0, 1.0))
    }

    /// The frame at `origin` whose z axis points along `z` and whose x axis along `x`, which must
    /// be square to `z` (the cosine of their angle at most `1e-6`). With no `x`, the x axis is
    /// world X for a `z` along world Z or Y, world Y (signed as `z`'s x) for one along world X,
    /// and otherwise the horizontal Z × `z`, made square to `z`.
    pub fn from_z(origin: Vec3, z: Vec3, x: Option<Vec3>) -> Result<Rigid3, FrameRefused> {
        let z = z
            .normalized()
            .filter(|z| z.is_finite())
            .ok_or(FrameRefused::ZNotADirection)?;
        let x = match x {
            Some(x) => {
                let x = x
                    .normalized()
                    .filter(|x| x.is_finite())
                    .ok_or(FrameRefused::XNotADirection)?;
                if x.dot(z).abs() > 1e-6 {
                    return Err(FrameRefused::XNotSquare);
                }
                x
            }
            None => {
                let near = 1.0 - 1e-9;
                let x = if z.z.abs() > near || z.y.abs() > near {
                    Vec3::X
                } else if z.x.abs() > near {
                    Vec3::new(0.0, z.x.signum(), 0.0)
                } else {
                    Vec3::Z
                        .cross(z)
                        .normalized()
                        .ok_or(FrameRefused::ZNotADirection)?
                };
                // The snapped axes above are only nearly square to a nearly snapped `z`.
                (x - z * x.dot(z))
                    .normalized()
                    .ok_or(FrameRefused::ZNotADirection)?
            }
        };
        let y = z
            .cross(x)
            .normalized()
            .filter(|y| y.is_finite())
            .ok_or(FrameRefused::NoFrame)?;
        Rigid3::frame(origin, x, y).ok_or(FrameRefused::NoFrame)
    }

    /// `regions` drawn on `plane`, in this frame's XY (the plane's points put into the frame's
    /// coordinates, their heights dropped). Arcs keep their radius; a plane facing against the
    /// frame's z mirrors them. `None` unless the plane is square to the frame's z, within `1e-9`.
    #[must_use]
    pub fn plane_regions(&self, plane: &Plane, regions: &[Region2]) -> Option<Vec<Region2>> {
        let facing = plane.normal().dot(self.z);
        if !(facing.abs() > 1.0 - 1e-9) {
            return None;
        }
        let mirrored = facing < 0.0;
        let x_axis = plane.dir_to_world(Vec2::new(1.0, 0.0));
        let turn = det::atan2(x_axis.dot(self.y), x_axis.dot(self.x));
        let point = |p: Vec2| {
            let d = plane.to_world(p) - self.shift;
            Vec2::new(d.dot(self.x), d.dot(self.y))
        };
        let seg = |s: &Seg2| match *s {
            Seg2::Line { a, b } => Seg2::Line {
                a: point(a),
                b: point(b),
            },
            Seg2::Arc {
                center,
                radius,
                start,
                sweep,
            } => Seg2::Arc {
                center: point(center),
                radius,
                start: if mirrored { turn - start } else { turn + start },
                sweep: if mirrored { -sweep } else { sweep },
            },
            Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic {
                p0: point(p0),
                p1: point(p1),
                p2: point(p2),
                p3: point(p3),
            },
            Seg2::Conic { a, apex, b, w } => Seg2::Conic {
                a: point(a),
                apex: point(apex),
                b: point(b),
                w,
            },
            Seg2::Bezier { n, p } => Seg2::Bezier { n, p: p.map(point) },
        };
        let lp = |l: &Loop2| Loop2 {
            segs: l.segs.iter().map(seg).collect(),
        };
        Some(
            regions
                .iter()
                .map(|r| Region2 {
                    outer: lp(&r.outer),
                    holes: r.holes.iter().map(lp).collect(),
                })
                .collect(),
        )
    }
}

/// Why [`Rigid3::from_z`] made no frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameRefused {
    /// The z axis is zero or not finite.
    ZNotADirection,
    /// The x axis is zero or not finite.
    XNotADirection,
    /// The x axis is not square to the z axis.
    XNotSquare,
    /// The axes do not form a frame.
    NoFrame,
}

#[cfg(test)]
mod tests {
    use super::{FrameRefused, Rigid3};
    use crate::plane_geom::PlaneGeom;
    use crate::vec_geom::Vec3Geom;
    use cad_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

    #[test]
    fn a_frame_from_z_round_trips_and_keeps_its_axes() {
        for z in [Vec3::Z, Vec3::X, -Vec3::Y, Vec3::new(1.0, 2.0, 3.0)] {
            let f = Rigid3::from_z(Vec3::new(1.0, 2.0, 3.0), z, None).unwrap();
            assert!(f.z.dist(z.normalized().unwrap()) < 1e-12, "{z:?}");
            assert!(f.x.dot(f.z).abs() < 1e-12 && f.y.dot(f.z).abs() < 1e-12);
            let w = Vec3::new(4.0, -5.0, 6.0);
            assert!(f.inverse().point(f.point(w)).dist(w) < 1e-9);
        }
        // Along world Z the axes are the world's.
        let up = Rigid3::from_z(Vec3::ZERO, Vec3::Z, None).unwrap();
        assert_eq!((up.x, up.y), (Vec3::X, Vec3::Y));
    }

    #[test]
    fn a_frame_from_z_refuses_bad_axes() {
        let z = Vec3::Z;
        assert_eq!(
            Rigid3::from_z(Vec3::ZERO, Vec3::ZERO, None),
            Err(FrameRefused::ZNotADirection)
        );
        assert_eq!(
            Rigid3::from_z(Vec3::ZERO, Vec3::new(f64::NAN, 0.0, 1.0), None),
            Err(FrameRefused::ZNotADirection)
        );
        assert_eq!(
            Rigid3::from_z(Vec3::ZERO, z, Some(Vec3::ZERO)),
            Err(FrameRefused::XNotADirection)
        );
        assert_eq!(
            Rigid3::from_z(Vec3::ZERO, z, Some(Vec3::new(1.0, 0.0, 0.1))),
            Err(FrameRefused::XNotSquare)
        );
        let given = Rigid3::from_z(Vec3::ZERO, z, Some(Vec3::Y)).unwrap();
        assert_eq!((given.x, given.y), (Vec3::Y, -Vec3::X));
    }

    #[test]
    fn regions_on_a_plane_come_into_the_frame_and_a_facing_plane_mirrors_arcs() {
        let square = |p: &Plane| Rigid3::frame(p.origin, p.x, p.y).unwrap();
        let disc = vec![Region2 {
            outer: Loop2 {
                segs: vec![Seg2::Arc {
                    center: Vec2::new(1.0, 0.0),
                    radius: 2.0,
                    start: 0.5,
                    sweep: 1.0,
                }],
            },
            holes: vec![],
        }];
        let top = Plane::from_normal(Vec3::new(0.0, 0.0, 5.0), Vec3::Z).unwrap();
        let frame = square(&top);
        let same = frame.plane_regions(&top, &disc).unwrap();
        assert_eq!(same, disc);
        let under = top.flipped(false);
        let Seg2::Arc {
            center,
            start,
            sweep,
            ..
        } = frame.plane_regions(&under, &disc).unwrap()[0].outer.segs[0]
        else {
            panic!("an arc stays an arc");
        };
        assert!(center.x == 1.0 && center.y == 0.0 && start == -0.5 && sweep == -1.0);
        let side = Plane::from_normal(Vec3::ZERO, Vec3::X).unwrap();
        assert!(frame.plane_regions(&side, &disc).is_none());
    }
}
