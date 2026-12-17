// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Stiffness estimates: the effective modulus of a graded lattice from its solid fraction, and the through-thickness,
// in-plane and bending stiffness of a stack of layers. These are design estimates to compare options and check that a
// grade runs the right way; calibrate against a printed test piece before relying on a number.

use serde::{Deserialize, Serialize};

use crate::math::Vec3;
use crate::sdf::{lattice_value, LatticeKind};

/// Points per side to measure a cell with struts as thin as `strut`: about ten across a strut, within 24 to 80.
fn samples_for(cell: f64, strut: f64) -> usize {
    ((10.0 * cell / strut).ceil() as usize).clamp(24, 80)
}

/// Share of one cell filled by material for a lattice of `cell` and `strut`, measured on the same implicit the
/// geometry is cut from.
pub fn solid_fraction(kind: LatticeKind, cell: f64, strut: f64) -> f64 {
    solid_fraction_at(kind, cell, strut, samples_for(cell, strut))
}

/// As [`solid_fraction`] with `n` sample points per side. The same points at a thicker strut always catch at least
/// as much material, so a profile measured with one `n` can only rise as the strut grows.
fn solid_fraction_at(kind: LatticeKind, cell: f64, strut: f64, n: usize) -> f64 {
    let mut inside = 0usize;
    for z in 0..n {
        for y in 0..n {
            for x in 0..n {
                let p = Vec3::new((x as f64 + 0.5) / n as f64, (y as f64 + 0.5) / n as f64, (z as f64 + 0.5) / n as f64) * cell;
                if lattice_value(kind, cell, strut, p) <= 0.0 {
                    inside += 1;
                }
            }
        }
    }
    inside as f64 / (n * n * n) as f64
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LatticeStiffness {
    pub name: String,
    /// `cubic` or `gyroid`.
    pub kind: String,
    pub cell: f64,
    /// Strut thickness at the low end of the grade axis.
    pub strut: f64,
    /// Strut thickness at the high end; the same as `strut` for an even lattice.
    #[serde(default)]
    pub strut_end: Option<f64>,
    /// Modulus of the solid material, MPa.
    pub e_solid_mpa: f64,
    /// Points along the grade (at least 2, at most 50).
    #[serde(default)]
    pub samples: Option<usize>,
    /// Override the stiffness law `E = e_solid * scale * fraction^exponent`.
    #[serde(default)]
    pub scale: Option<f64>,
    #[serde(default)]
    pub exponent: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct LatticePoint {
    /// Position along the grade, 0 to 1.
    pub at: f64,
    pub strut_mm: f64,
    pub solid_fraction: f64,
    pub e_mpa: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct LatticeResult {
    pub name: String,
    pub law: String,
    pub points: Vec<LatticePoint>,
    /// Loaded along the grade: the slices act in series, so the softest dominates.
    pub e_along_grade_mpa: f64,
    /// Loaded across the grade: the slices act side by side, so this is their mean.
    pub e_across_grade_mpa: f64,
    /// True when stiffness never falls as the strut grows along the grade (or never rises as it shrinks).
    pub monotonic: bool,
}

/// Effective stiffness along a lattice's grade. Cubic struts loaded along a strut axis carry a third of the material
/// axially, so `E = E_s * fraction / 3`; a gyroid sheet network uses `E = E_s * fraction^1.5`, a mid-way estimate
/// between stretching- and bending-dominated behaviour. `scale` and `exponent` replace either law.
pub fn lattice_stiffness(spec: &LatticeStiffness) -> Result<LatticeResult, String> {
    let kind = LatticeKind::parse(&spec.kind)?;
    let end = spec.strut_end.unwrap_or(spec.strut);
    let n = spec.samples.unwrap_or(5).clamp(2, 50);
    if !(spec.cell.is_finite() && spec.cell > 0.0 && spec.strut.is_finite() && spec.strut > 0.0 && end.is_finite() && end > 0.0 && spec.strut < spec.cell && end < spec.cell) {
        return Err(format!("lattice '{}': cell and struts must be above zero, with each strut thinner than the cell", spec.name));
    }
    if !(spec.e_solid_mpa.is_finite() && spec.e_solid_mpa > 0.0) {
        return Err(format!("lattice '{}': the solid modulus must be above zero", spec.name));
    }
    let (scale, exponent) = match (spec.scale, spec.exponent) {
        (None, None) => match kind {
            LatticeKind::Cubic => (1.0 / 3.0, 1.0),
            LatticeKind::Gyroid => (1.0, 1.5),
        },
        (s, e) => (s.unwrap_or(1.0), e.unwrap_or(1.0)),
    };
    if !(scale.is_finite() && scale > 0.0 && exponent.is_finite() && exponent > 0.0) {
        return Err(format!("lattice '{}': scale and exponent must be above zero", spec.name));
    }
    let samples = samples_for(spec.cell, spec.strut.min(end));
    let points: Vec<LatticePoint> = (0..n)
        .map(|i| {
            let at = i as f64 / (n - 1) as f64;
            let strut = spec.strut + (end - spec.strut) * at;
            let f = solid_fraction_at(kind, spec.cell, strut, samples);
            LatticePoint { at, strut_mm: strut, solid_fraction: f, e_mpa: spec.e_solid_mpa * scale * f.powf(exponent) }
        })
        .collect();
    let e: Vec<f64> = points.iter().map(|p| p.e_mpa).collect();
    // Trapezoid over the grade: series adds compliances, side by side adds stiffnesses.
    let trap = |g: &dyn Fn(f64) -> f64| -> f64 { e.windows(2).map(|w| 0.5 * (g(w[0]) + g(w[1])) / (n - 1) as f64).sum() };
    let e_along = 1.0 / trap(&|x| 1.0 / x.max(1e-12));
    let e_across = trap(&|x| x);
    let up = e.windows(2).all(|w| w[1] >= w[0] - 1e-9);
    let down = e.windows(2).all(|w| w[1] <= w[0] + 1e-9);
    Ok(LatticeResult {
        name: spec.name.clone(),
        law: format!("E = E_solid x {scale:.3} x fraction^{exponent}"),
        points,
        e_along_grade_mpa: e_along,
        e_across_grade_mpa: e_across,
        monotonic: if end >= spec.strut { up } else { down },
    })
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LayerStiffness {
    pub name: String,
    pub thickness: f64,
    pub e_mpa: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct StackResult {
    pub total_thickness_mm: f64,
    /// Loaded through the thickness: layers in series.
    pub e_through_thickness_mpa: f64,
    /// Loaded along the layers: layers side by side.
    pub e_in_plane_mpa: f64,
    /// Bending stiffness per mm of width, N*mm^2 per mm (E in MPa = N/mm^2), about the stack's neutral axis, with
    /// layers listed from the bottom up.
    pub flexural_rigidity_n_mm2_per_mm: f64,
    /// Height of the neutral axis above the bottom of the stack, mm.
    pub neutral_axis_mm: f64,
}

/// Through-thickness, in-plane and bending stiffness of layers bonded perfectly, listed bottom to top.
pub fn stack_stiffness(layers: &[LayerStiffness]) -> Result<StackResult, String> {
    if layers.is_empty() {
        return Err("stack: give at least one layer".into());
    }
    if layers.iter().any(|l| !(l.thickness.is_finite() && l.thickness > 0.0 && l.e_mpa.is_finite() && l.e_mpa > 0.0)) {
        return Err("stack: every layer needs a thickness and a modulus above zero".into());
    }
    let total: f64 = layers.iter().map(|l| l.thickness).sum();
    let series = total / layers.iter().map(|l| l.thickness / l.e_mpa).sum::<f64>();
    let parallel = layers.iter().map(|l| l.e_mpa * l.thickness).sum::<f64>() / total;
    // Neutral axis of the stiffness-weighted section, then each layer about it (own bending plus parallel axis).
    let (mut z, mut ea, mut moment) = (0.0, 0.0, 0.0);
    for l in layers {
        let mid = z + l.thickness / 2.0;
        ea += l.e_mpa * l.thickness;
        moment += l.e_mpa * l.thickness * mid;
        z += l.thickness;
    }
    let na = moment / ea;
    let mut z = 0.0;
    let mut d = 0.0;
    for l in layers {
        let mid = z + l.thickness / 2.0;
        d += l.e_mpa * (l.thickness.powi(3) / 12.0 + l.thickness * (mid - na).powi(2));
        z += l.thickness;
    }
    Ok(StackResult { total_thickness_mm: total, e_through_thickness_mpa: series, e_in_plane_mpa: parallel, flexural_rigidity_n_mm2_per_mm: d, neutral_axis_mm: na })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gyroid(strut: f64, end: f64) -> LatticeStiffness {
        LatticeStiffness { name: "g".into(), kind: "gyroid".into(), cell: 6.0, strut, strut_end: Some(end), e_solid_mpa: 2000.0, samples: Some(6), scale: None, exponent: None }
    }

    #[test]
    fn solid_fraction_grows_with_the_strut_and_matches_known_cases() {
        let thin = solid_fraction(LatticeKind::Gyroid, 6.0, 0.6);
        let thick = solid_fraction(LatticeKind::Gyroid, 6.0, 1.8);
        assert!(thin > 0.0 && thick > 2.0 * thin, "{thin} {thick}");
        // Three crossing round struts of radius r in a cell c fill (3 pi r^2 c - 3 (16/3) r^3 + 8 (2 - sqrt 2) r^3) / c^3
        // by inclusion and exclusion.
        let (c, r) = (10.0_f64, 0.5_f64);
        let ideal = (3.0 * std::f64::consts::PI * r * r * c - 16.0 * r.powi(3) + 8.0 * (2.0 - 2.0_f64.sqrt()) * r.powi(3)) / c.powi(3);
        let f = solid_fraction(LatticeKind::Cubic, c, 2.0 * r);
        assert!((f - ideal).abs() / ideal < 0.05, "{f} vs {ideal}");
    }

    #[test]
    fn a_lattice_that_thickens_along_its_grade_gets_stiffer_in_order() {
        let r = lattice_stiffness(&gyroid(0.8, 2.0)).unwrap();
        assert!(r.monotonic);
        assert!(r.points.windows(2).all(|w| w[1].e_mpa > w[0].e_mpa));
        // In series the soft end dominates; side by side the mean counts, which is always the larger.
        assert!(r.e_along_grade_mpa < r.e_across_grade_mpa);
        let lo = r.points.first().unwrap().e_mpa;
        let hi = r.points.last().unwrap().e_mpa;
        assert!(r.e_along_grade_mpa > lo && r.e_across_grade_mpa < hi);
        // The same lattice thinning toward the far end falls in order the other way.
        let down = lattice_stiffness(&gyroid(2.0, 0.8)).unwrap();
        assert!(down.monotonic && down.points.windows(2).all(|w| w[1].e_mpa < w[0].e_mpa));
        // An even lattice has one stiffness everywhere, whichever way it is loaded.
        let even = lattice_stiffness(&gyroid(1.2, 1.2)).unwrap();
        assert!((even.e_along_grade_mpa - even.e_across_grade_mpa).abs() / even.e_across_grade_mpa < 1e-9);
    }

    #[test]
    fn a_layer_stack_matches_hand_calculation() {
        // Two layers: 2 mm at 1000 MPa under 4 mm at 10 MPa.
        let s = stack_stiffness(&[LayerStiffness { name: "a".into(), thickness: 2.0, e_mpa: 1000.0 }, LayerStiffness { name: "b".into(), thickness: 4.0, e_mpa: 10.0 }]).unwrap();
        assert!((s.e_through_thickness_mpa - 6.0 / (2.0 / 1000.0 + 4.0 / 10.0)).abs() < 1e-9);
        assert!((s.e_in_plane_mpa - (2000.0 + 40.0) / 6.0).abs() < 1e-9);
        // Neutral axis: (1000*2*1 + 10*4*4) / (2000 + 40) = 2160/2040 mm above the bottom.
        assert!((s.neutral_axis_mm - 2160.0 / 2040.0).abs() < 1e-9);
        let d = 1000.0 * (8.0 / 12.0 + 2.0 * (1.0 - s.neutral_axis_mm).powi(2)) + 10.0 * (64.0 / 12.0 + 4.0 * (4.0 - s.neutral_axis_mm).powi(2));
        assert!((s.flexural_rigidity_n_mm2_per_mm - d).abs() / d < 1e-12);
        // One uniform layer: D = E t^3 / 12.
        let one = stack_stiffness(&[LayerStiffness { name: "x".into(), thickness: 3.0, e_mpa: 200.0 }]).unwrap();
        assert!((one.flexural_rigidity_n_mm2_per_mm - 200.0 * 27.0 / 12.0).abs() < 1e-9);
    }

    #[test]
    fn bad_input_is_refused() {
        assert!(lattice_stiffness(&LatticeStiffness { strut: 7.0, ..gyroid(0.8, 2.0) }).is_err());
        assert!(lattice_stiffness(&LatticeStiffness { kind: "foam".into(), ..gyroid(0.8, 2.0) }).is_err());
        assert!(lattice_stiffness(&LatticeStiffness { e_solid_mpa: 0.0, ..gyroid(0.8, 2.0) }).is_err());
        assert!(stack_stiffness(&[]).is_err());
        assert!(stack_stiffness(&[LayerStiffness { name: "a".into(), thickness: 0.0, e_mpa: 1.0 }]).is_err());
    }
}
