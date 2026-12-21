//! Right-handed rigid transforms, in millimetres and FreeCAD's [x,y,z,w]
//! quaternion order. Composition applies the right operand first.
use super::{Result, Serialize, ensure};

pub type Vector = [f64; 3];
pub(super) const LENGTH: f64 = 1e-6;
const ROTATION: f64 = 1e-9;

#[derive(Debug, Serialize, Clone, Copy, PartialEq)]
pub struct Pose {
    pub mm: Vector,
    pub xyzw: [f64; 4],
}

fn quaternion([x, y, z, w]: [f64; 4], [a, b, c, d]: [f64; 4]) -> [f64; 4] {
    [
        w * a + x * d + y * c - z * b,
        w * b + y * d + z * a - x * c,
        w * c + z * d + x * b - y * a,
        w * d - x * a - y * b - z * c,
    ]
}

fn norm<const N: usize>(a: [f64; N]) -> f64 {
    libm::sqrt(a.iter().map(|v| v * v).sum::<f64>())
}

impl Pose {
    pub(crate) const IDENTITY: Self = Self {
        mm: [0.; 3],
        xyzw: [0., 0., 0., 1.],
    };

    pub(super) fn axis(axis: Vector, radians: f64) -> Result<[f64; 4]> {
        let length = norm(axis);
        ensure!(
            radians.is_finite() && (length - 1.).abs() <= 1e-8,
            "invalid rotation axis or angle"
        );
        let [x, y, z] = axis.map(|v| v / length);
        let sin = libm::sin(radians * 0.5);
        let cos = libm::cos(radians * 0.5);
        Ok([x * sin, y * sin, z * sin, cos])
    }

    pub(crate) fn checked(self, axis: Vector, radians: f64) -> Result<Self> {
        ensure!(
            self.mm.iter().all(|x| x.abs() < 1e9) && (norm(self.xyzw) - 1.).abs() < ROTATION,
            "invalid rigid pose"
        );
        let reference = Self {
            xyzw: Self::axis(axis, radians)?,
            ..self
        };
        ensure!(
            self.agrees(reference),
            "saved quaternion disagrees with axis and angle"
        );
        Ok(self)
    }

    pub(super) fn to_axis(self) -> (Vector, f64) {
        let [x, y, z, w] = self.xyzw;
        let length = norm([x, y, z]);
        if length <= 1e-14 {
            ([0., 0., 1.], 0.)
        } else {
            ([x, y, z].map(|v| v / length), 2. * libm::atan2(length, w))
        }
    }

    pub(crate) fn rotate(self, [x, y, z]: Vector) -> Vector {
        let q = quaternion(quaternion(self.xyzw, [x, y, z, 0.]), self.conjugate());
        [q[0], q[1], q[2]]
    }
    fn conjugate(self) -> [f64; 4] {
        let [x, y, z, w] = self.xyzw;
        [-x, -y, -z, w]
    }
    pub(super) fn inverse(self) -> Self {
        let mut inverse = Self {
            xyzw: self.conjugate(),
            ..Self::IDENTITY
        };
        inverse.mm = inverse.rotate(self.mm.map(|v| -v));
        inverse
    }
    pub(crate) fn then(self, child: Self) -> Self {
        let translated = self.rotate(child.mm);
        let q = quaternion(self.xyzw, child.xyzw);
        let magnitude = norm(q);
        Self {
            mm: std::array::from_fn(|i| self.mm[i] + translated[i]),
            xyzw: q.map(|v| v / magnitude),
        }
    }
    pub(super) fn error(self, other: Self) -> (f64, f64) {
        let translation = norm::<3>(std::array::from_fn(|i| self.mm[i] - other.mm[i]));
        // q and −q represent the same rotation. Chord length is stable near zero.
        let chord = |s: f64| norm::<4>(std::array::from_fn(|i| self.xyzw[i] + s * other.xyzw[i]));
        let angle = 4. * libm::asin(0.5 * chord(1.).min(chord(-1.)));
        (translation, angle)
    }
    pub(super) fn agrees(self, other: Self) -> bool {
        let (t, r) = self.error(other);
        t <= LENGTH && r <= ROTATION
    }
}
