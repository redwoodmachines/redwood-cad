//! Added volume of a concave rolling-ball blend between an oblique tube
//! and the straight portion of a bridge with a rounded upper edge.
use std::f64::consts::FRAC_PI_2;

// Symmetric 16-point Gauss-Legendre rule on a smooth interval.
fn integrate(a: f64, b: f64, f: impl Fn(f64) -> Option<f64>) -> Option<f64> {
    let mid = (a + b) * 0.5;
    let half = (b - a) * 0.5;
    let mut sum = 0.;
    for (node, weight) in [
        (0.09501250983763744, 0.1894506104550685),
        (0.2816035507792589, 0.1826034150449236),
        (0.4580167776572274, 0.16915651939500254),
        (0.6178762444026438, 0.14959598881657673),
        (0.755404408355003, 0.12462897125553387),
        (0.8656312023878318, 0.09515851168249279),
        (0.9445750230732326, 0.06225352393864789),
        (0.9894009349916499, 0.027152459411754095),
    ] {
        sum += weight * (f(mid - half * node)? + f(mid + half * node)?);
    }
    Some(half * sum)
}

/// Tube axis (0,c,s) crosses the front plane y=0 at the origin. The
/// original elliptical seam must be below the round. The caller checks
/// clearance from end faces, other tools and the bottom of the bridge.
pub(super) fn added_volume(
    c: f64,
    s: f64,
    top: f64,
    round: f64,
    tube: f64,
    blend: f64,
) -> Option<f64> {
    let z0 = top - round;
    if ![c, s, top, round, tube, blend]
        .iter()
        .all(|x| x.is_finite())
        || c <= 0.
        || s >= 0.
        || (c * c + s * s - 1.).abs() > 1e-10
        || round <= 0.
        || tube <= 0.
        || blend <= 0.
        || z0 * c <= tube
    {
        return None;
    }
    let r = tube + blend;
    let q = round + blend;
    let angle = libm::atan2(s, c);
    let transition = libm::asin(((c * z0 + s * blend) / r).min(1.));
    let max_sin = (r + s * round - c * z0) / q;
    if max_sin >= c {
        return None;
    } // sweep runs over the crown

    // Use the divergence field (x,0,0). Both the planar wall and its
    // cylindrical round have zero flux, leaving only the sweep and the
    // strip of original tube which it covers.
    let flux = |theta: f64| -> Option<f64> {
        let (st, ct) = libm::sincos(theta);
        let on_round = theta > transition;
        let phi = if on_round {
            libm::asin((r * st + s * round - c * z0) / q) - angle
        } else {
            0.
        };
        let (sp, cp) = libm::sincos(phi);
        let y = round - q * cp;
        let contact = y + blend * s * st;
        if contact >= 0. {
            return None;
        }
        let strip = tube * tube * ct * ct * contact / c;

        // U=(ct,-s st,c st), V=(0,-cp,sp) are the two support normals.
        // The center rail C is their common offset. With T=C'/|C'|,
        // U'·T=r/|C'| and V'·T is zero on the flat wall.
        let m = st * (s * cp + c * sp);
        let w = libm::sqrt(1. - m * m);
        let speed = r * ct / (c * cp - s * sp);
        let len = libm::hypot(r * st, speed);
        let du = r / len;
        let dv = if on_round {
            speed * speed / (q * len)
        } else {
            0.
        };
        // The unit normal arc is N=a U + b V. On P=C-blend*N,
        // dA = blend*(|C'|-blend*N'·T) dβ dθ.
        let sweep = integrate(0., libm::acos(m), |beta| {
            let (sn, cs) = libm::sincos(beta);
            let b = sn / w;
            let a = cs - m * b;
            let nx = a * ct;
            let jac = len - blend * (a * du + b * dv);
            (jac > 0.).then_some((r * ct - blend * nx) * nx * blend * jac)
        })?;
        Some(strip + sweep)
    };

    // Reflect across x=0. Split at the change of support where the center
    // rail changes curvature. Require convergence under bounded subdivision.
    let mut previous = 0.;
    for panels in [1, 2, 4, 8, 16, 32] {
        let mut volume = 0.;
        for (a, b) in [(-FRAC_PI_2, transition), (transition, FRAC_PI_2)] {
            if a == b {
                continue;
            }
            let step = (b - a) / f64::from(panels);
            for i in 0..panels {
                let left = a + f64::from(i) * step;
                volume += 2. * integrate(left, left + step, flux)?;
            }
        }
        if !volume.is_finite() || volume <= 0. {
            return None;
        }
        if panels > 1 && (volume - previous).abs() < 1e-11 * volume {
            return Some(volume);
        }
        previous = volume;
    }
    None
}
