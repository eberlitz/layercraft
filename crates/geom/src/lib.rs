//! Fixed-point 2D geometry (`i64` nanometers) and 3D mesh primitives for LayerCraft.

pub mod toolhead;
pub use toolhead::{ToolheadEnvelope, ToolheadZone};

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Fixed-point coordinate scale: 1 millimeter = 1,000,000 nanometers.
pub const NM_PER_MM: i64 = 1_000_000;

/// Errors returned when constructing or converting geometry values.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum GeomError {
    /// A floating-point coordinate was `NaN` or infinite.
    #[error("non-finite coordinate value: {0}")]
    NonFiniteCoordinate(f64),
    /// A coordinate exceeded the representable `i64` nanometer range.
    #[error("coordinate {0} mm overflows fixed-point nanometer range")]
    CoordinateOverflow(f64),
    /// A triangle mesh contained no valid triangles.
    #[error("triangle mesh is empty")]
    EmptyMesh,
    /// An invalid mesh transform parameter was provided.
    #[error("invalid transform parameter: {0}")]
    InvalidTransform(&'static str),
}

/// Convert millimeters (`f64`) to fixed-point nanometers (`i64`).
pub fn mm_to_nm(mm: f64) -> Result<i64, GeomError> {
    if !mm.is_finite() {
        return Err(GeomError::NonFiniteCoordinate(mm));
    }
    let scaled = (mm * (NM_PER_MM as f64)).round();
    if !scaled.is_finite() || scaled < (i64::MIN as f64) * 0.5 || scaled > (i64::MAX as f64) * 0.5 {
        return Err(GeomError::CoordinateOverflow(mm));
    }
    Ok(scaled as i64)
}

/// Convert fixed-point nanometers (`i64`) to millimeters (`f64`).
#[inline]
pub fn nm_to_mm(nm: i64) -> f64 {
    (nm as f64) / (NM_PER_MM as f64)
}

/// A 2D point in fixed-point nanometers (`1 mm = 1_000_000`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize, JsonSchema)]
pub struct Point2 {
    pub x: i64,
    pub y: i64,
}

impl Point2 {
    /// Construct a point from nanometer coordinates.
    #[inline]
    pub const fn new(x: i64, y: i64) -> Self {
        Self { x, y }
    }

    /// Construct a point from millimeter coordinates.
    pub fn from_mm(x_mm: f64, y_mm: f64) -> Result<Self, GeomError> {
        Ok(Self {
            x: mm_to_nm(x_mm)?,
            y: mm_to_nm(y_mm)?,
        })
    }

    /// Convert to millimeter coordinates `(x_mm, y_mm)`.
    #[inline]
    pub fn to_mm(self) -> (f64, f64) {
        (nm_to_mm(self.x), nm_to_mm(self.y))
    }

    /// Euclidean distance between two points in millimeters.
    #[inline]
    pub fn distance_mm(self, other: Self) -> f64 {
        let dx = (self.x as i128 - other.x as i128) as f64;
        let dy = (self.y as i128 - other.y as i128) as f64;
        dx.hypot(dy) / (NM_PER_MM as f64)
    }

    /// Squared Euclidean distance in nanometer^2 as `i128`.
    #[inline]
    pub fn distance_sq_nm(self, other: Self) -> i128 {
        let dx = self.x as i128 - other.x as i128;
        let dy = self.y as i128 - other.y as i128;
        dx * dx + dy * dy
    }
}

/// 2D axis-aligned bounding box in nanometers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
pub struct Aabb2 {
    pub min: Point2,
    pub max: Point2,
}

impl Aabb2 {
    /// Compute bounding box of a point slice, returning `None` if empty.
    pub fn from_points(pts: &[Point2]) -> Option<Self> {
        let first = pts.first()?;
        let mut min = *first;
        let mut max = *first;
        for &p in pts.iter().skip(1) {
            min.x = min.x.min(p.x);
            min.y = min.y.min(p.y);
            max.x = max.x.max(p.x);
            max.y = max.y.max(p.y);
        }
        Some(Self { min, max })
    }

    /// Merge two bounding boxes.
    pub fn union(self, other: Self) -> Self {
        Self {
            min: Point2::new(self.min.x.min(other.min.x), self.min.y.min(other.min.y)),
            max: Point2::new(self.max.x.max(other.max.x), self.max.y.max(other.max.y)),
        }
    }
}

/// A closed 2D polygon defined by ordered vertices in nanometers.
///
/// Convention: outer boundaries are counter-clockwise (positive signed area),
/// and holes are clockwise (negative signed area).
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
pub struct Polygon {
    pub points: Vec<Point2>,
}

impl Polygon {
    /// Create a polygon from vertices.
    pub fn new(points: Vec<Point2>) -> Self {
        Self { points }
    }

    /// Twice the signed area in `nm^2` (`i128`, exact for coordinates up to ~2e9 nm = 2 km).
    pub fn twice_signed_area_nm2(&self) -> i128 {
        let n = self.points.len();
        if n < 3 {
            return 0;
        }
        let mut sum: i128 = 0;
        for i in 0..n {
            let Some(a) = self.points.get(i) else {
                continue;
            };
            let Some(b) = self.points.get((i + 1) % n) else {
                continue;
            };
            sum += (a.x as i128) * (b.y as i128) - (b.x as i128) * (a.y as i128);
        }
        sum
    }

    /// Signed area in square millimeters (positive for CCW, negative for CW).
    pub fn signed_area_mm2(&self) -> f64 {
        let scale = (NM_PER_MM as f64) * (NM_PER_MM as f64) * 2.0;
        (self.twice_signed_area_nm2() as f64) / scale
    }

    /// Unsigned area in square millimeters.
    pub fn area_mm2(&self) -> f64 {
        self.signed_area_mm2().abs()
    }

    /// True if vertices wind counter-clockwise (strictly positive area).
    pub fn is_ccw(&self) -> bool {
        self.twice_signed_area_nm2() > 0
    }

    /// Reverse vertex order in-place.
    pub fn reverse(&mut self) {
        self.points.reverse();
    }

    /// Ensure counter-clockwise orientation.
    pub fn ensure_ccw(&mut self) {
        if self.twice_signed_area_nm2() < 0 {
            self.reverse();
        }
    }

    /// Ensure clockwise orientation.
    pub fn ensure_cw(&mut self) {
        if self.twice_signed_area_nm2() > 0 {
            self.reverse();
        }
    }

    /// Closed perimeter length in millimeters.
    pub fn perimeter_mm(&self) -> f64 {
        let n = self.points.len();
        if n < 2 {
            return 0.0;
        }
        let mut total = 0.0;
        for i in 0..n {
            if let (Some(&a), Some(&b)) = (self.points.get(i), self.points.get((i + 1) % n)) {
                total += a.distance_mm(b);
            }
        }
        total
    }

    /// Bounding box of the polygon.
    pub fn aabb(&self) -> Option<Aabb2> {
        Aabb2::from_points(&self.points)
    }

    /// Winding-number point-in-polygon check using exact `robust::orient2d`.
    pub fn contains_point(&self, p: Point2) -> bool {
        let n = self.points.len();
        if n < 3 {
            return false;
        }
        let rp = robust::Coord {
            x: p.x as f64,
            y: p.y as f64,
        };
        let mut wn: i32 = 0;
        for i in 0..n {
            let (Some(&a), Some(&b)) = (self.points.get(i), self.points.get((i + 1) % n)) else {
                continue;
            };
            let ra = robust::Coord {
                x: a.x as f64,
                y: a.y as f64,
            };
            let rb = robust::Coord {
                x: b.x as f64,
                y: b.y as f64,
            };
            if a.y <= p.y {
                if b.y > p.y && robust::orient2d(ra, rb, rp) > 0.0 {
                    wn += 1;
                }
            } else if b.y <= p.y && robust::orient2d(ra, rb, rp) < 0.0 {
                wn -= 1;
            }
        }
        wn != 0
    }
}

/// An outer boundary polygon with zero or more interior hole polygons.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
pub struct ExPolygon {
    pub outer: Polygon,
    pub holes: Vec<Polygon>,
}

impl ExPolygon {
    /// Construct an `ExPolygon`, normalizing outer to CCW and holes to CW.
    pub fn new(mut outer: Polygon, mut holes: Vec<Polygon>) -> Self {
        outer.ensure_ccw();
        for h in &mut holes {
            h.ensure_cw();
        }
        Self { outer, holes }
    }

    /// Net area in square millimeters (outer area minus hole areas).
    pub fn area_mm2(&self) -> f64 {
        let holes_area: f64 = self.holes.iter().map(Polygon::area_mm2).sum();
        (self.outer.area_mm2() - holes_area).max(0.0)
    }

    /// Bounding box of the outer contour.
    pub fn aabb(&self) -> Option<Aabb2> {
        self.outer.aabb()
    }

    /// Returns `true` if `p` lies inside the outer contour and outside all holes.
    pub fn contains_point(&self, p: Point2) -> bool {
        self.outer.contains_point(p) && !self.holes.iter().any(|h| h.contains_point(p))
    }
}

fn cross_nm2(o: Point2, a: Point2, b: Point2) -> i128 {
    (a.x as i128 - o.x as i128) * (b.y as i128 - o.y as i128)
        - (a.y as i128 - o.y as i128) * (b.x as i128 - o.x as i128)
}

/// Compute the exact 2D convex hull (CCW orientation, collinear boundary vertices pruned).
///
/// Returns `None` if fewer than 3 non-collinear vertices are provided.
pub fn convex_hull_2d(points: &[Point2]) -> Option<Polygon> {
    if points.len() < 3 {
        return None;
    }
    let mut pts = points.to_vec();
    pts.sort_by(|a, b| a.x.cmp(&b.x).then_with(|| a.y.cmp(&b.y)));
    pts.dedup();
    if pts.len() < 3 {
        return None;
    }

    let mut lower: Vec<Point2> = Vec::with_capacity(pts.len());
    for &p in &pts {
        while lower.len() >= 2 {
            let len = lower.len();
            if let (Some(&a), Some(&b)) = (lower.get(len - 2), lower.get(len - 1))
                && cross_nm2(a, b, p) <= 0
            {
                lower.pop();
            } else {
                break;
            }
        }
        lower.push(p);
    }

    let mut upper: Vec<Point2> = Vec::with_capacity(pts.len());
    for &p in pts.iter().rev() {
        while upper.len() >= 2 {
            let len = upper.len();
            if let (Some(&a), Some(&b)) = (upper.get(len - 2), upper.get(len - 1))
                && cross_nm2(a, b, p) <= 0
            {
                upper.pop();
            } else {
                break;
            }
        }
        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    let poly = Polygon::new(lower);
    if poly.points.len() >= 3 && poly.twice_signed_area_nm2() > 0 {
        Some(poly)
    } else {
        None
    }
}

/// A 3D point in millimeters (`f64`).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize, JsonSchema)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Point3 {
    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    #[inline]
    pub fn to_vec3(self) -> glam::DVec3 {
        glam::DVec3::new(self.x, self.y, self.z)
    }

    #[inline]
    pub fn from_vec3(v: glam::DVec3) -> Self {
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

/// A 3D triangle with vertices ordered counter-clockwise when viewed from outside.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct Triangle {
    pub a: Point3,
    pub b: Point3,
    pub c: Point3,
}

impl Triangle {
    #[inline]
    pub const fn new(a: Point3, b: Point3, c: Point3) -> Self {
        Self { a, b, c }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.a.is_finite() && self.b.is_finite() && self.c.is_finite()
    }

    /// Unnormalized area vector `(b - a) x (c - a)` (magnitude is 2x triangle area).
    #[inline]
    pub fn double_area_vec(&self) -> glam::DVec3 {
        let ab = self.b.to_vec3() - self.a.to_vec3();
        let ac = self.c.to_vec3() - self.a.to_vec3();
        ab.cross(ac)
    }

    /// Surface area in `mm^2`.
    #[inline]
    pub fn area_mm2(&self) -> f64 {
        0.5 * self.double_area_vec().length()
    }

    /// Return the same triangle with reversed winding (`a, c, b`), flipping its normal.
    #[inline]
    #[must_use]
    pub const fn flipped(self) -> Self {
        Self {
            a: self.a,
            b: self.c,
            c: self.b,
        }
    }
}

/// 3D axis-aligned bounding box in millimeters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct Aabb3 {
    pub min: Point3,
    pub max: Point3,
}

impl Aabb3 {
    /// Size `(dx, dy, dz)` in millimeters.
    pub fn size(self) -> Point3 {
        Point3::new(
            self.max.x - self.min.x,
            self.max.y - self.min.y,
            self.max.z - self.min.z,
        )
    }

    /// Center point in millimeters.
    pub fn center(self) -> Point3 {
        Point3::new(
            0.5 * (self.min.x + self.max.x),
            0.5 * (self.min.y + self.max.y),
            0.5 * (self.min.z + self.max.z),
        )
    }
}

/// A 3D triangle mesh in millimeters.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize, JsonSchema)]
pub struct TriangleMesh {
    pub triangles: Vec<Triangle>,
}

impl TriangleMesh {
    /// Construct a mesh from triangles, validating finiteness and non-emptiness.
    pub fn new(triangles: Vec<Triangle>) -> Result<Self, GeomError> {
        if triangles.is_empty() {
            return Err(GeomError::EmptyMesh);
        }
        for tri in &triangles {
            if !tri.is_finite() {
                let bad = [
                    tri.a.x, tri.a.y, tri.a.z, tri.b.x, tri.b.y, tri.b.z, tri.c.x, tri.c.y, tri.c.z,
                ]
                .into_iter()
                .find(|v| !v.is_finite())
                .unwrap_or(f64::NAN);
                return Err(GeomError::NonFiniteCoordinate(bad));
            }
        }
        Ok(Self { triangles })
    }

    /// Axis-aligned bounding box of all vertices, or `None` if empty.
    pub fn aabb(&self) -> Option<Aabb3> {
        let first = self.triangles.first()?;
        let mut min = first.a;
        let mut max = first.a;
        for tri in &self.triangles {
            for p in [tri.a, tri.b, tri.c] {
                min.x = min.x.min(p.x);
                min.y = min.y.min(p.y);
                min.z = min.z.min(p.z);
                max.x = max.x.max(p.x);
                max.y = max.y.max(p.y);
                max.z = max.z.max(p.z);
            }
        }
        Some(Aabb3 { min, max })
    }

    /// Signed volume via divergence theorem in `mm^3` (positive for outward-oriented closed meshes).
    pub fn signed_volume_mm3(&self) -> f64 {
        let mut sum6 = 0.0;
        for tri in &self.triangles {
            let a = tri.a.to_vec3();
            let b = tri.b.to_vec3();
            let c = tri.c.to_vec3();
            sum6 += a.dot(b.cross(c));
        }
        sum6 / 6.0
    }

    /// Total surface area in `mm^2`.
    pub fn surface_area_mm2(&self) -> f64 {
        self.triangles.iter().map(Triangle::area_mm2).sum()
    }

    /// Translate every vertex by `(dx, dy, dz)` in place.
    pub fn translate(&mut self, dx: f64, dy: f64, dz: f64) -> Result<(), GeomError> {
        if !dx.is_finite() {
            return Err(GeomError::NonFiniteCoordinate(dx));
        }
        if !dy.is_finite() {
            return Err(GeomError::NonFiniteCoordinate(dy));
        }
        if !dz.is_finite() {
            return Err(GeomError::NonFiniteCoordinate(dz));
        }
        for tri in &mut self.triangles {
            for p in [&mut tri.a, &mut tri.b, &mut tri.c] {
                p.x += dx;
                p.y += dy;
                p.z += dz;
            }
        }
        Ok(())
    }

    /// Ground the mesh so `min_z = 0.0` and center its XY bounding box at `(bed_cx, bed_cy)`.
    pub fn ground_and_center(&mut self, bed_cx: f64, bed_cy: f64) -> Result<(), GeomError> {
        let aabb = self.aabb().ok_or(GeomError::EmptyMesh)?;
        let c = aabb.center();
        self.translate(bed_cx - c.x, bed_cy - c.y, -aabb.min.z)
    }

    /// Scale every vertex by `(sx, sy, sz)` around `(aabb.center().x, aabb.center().y, aabb.min.z)`.
    pub fn scale(&mut self, sx: f64, sy: f64, sz: f64) -> Result<(), GeomError> {
        if !sx.is_finite() || sx <= 0.0 {
            return Err(GeomError::InvalidTransform(
                "scale.x must be finite and > 0",
            ));
        }
        if !sy.is_finite() || sy <= 0.0 {
            return Err(GeomError::InvalidTransform(
                "scale.y must be finite and > 0",
            ));
        }
        if !sz.is_finite() || sz <= 0.0 {
            return Err(GeomError::InvalidTransform(
                "scale.z must be finite and > 0",
            ));
        }
        let aabb = self.aabb().ok_or(GeomError::EmptyMesh)?;
        let c = aabb.center();
        let pivot = Point3::new(c.x, c.y, aabb.min.z);
        for tri in &mut self.triangles {
            for p in [&mut tri.a, &mut tri.b, &mut tri.c] {
                p.x = pivot.x + (p.x - pivot.x) * sx;
                p.y = pivot.y + (p.y - pivot.y) * sy;
                p.z = pivot.z + (p.z - pivot.z) * sz;
            }
        }
        Ok(())
    }

    /// Rotate every vertex around `aabb.center()` by Euler XYZ angles in degrees.
    pub fn rotate_euler_deg(
        &mut self,
        rx_deg: f64,
        ry_deg: f64,
        rz_deg: f64,
    ) -> Result<(), GeomError> {
        if !rx_deg.is_finite() || !ry_deg.is_finite() || !rz_deg.is_finite() {
            return Err(GeomError::InvalidTransform(
                "rotation angles must be finite",
            ));
        }
        let aabb = self.aabb().ok_or(GeomError::EmptyMesh)?;
        let pivot = aabb.center().to_vec3();
        let rot = euler_xyz_deg_mat3(rx_deg, ry_deg, rz_deg);
        for tri in &mut self.triangles {
            for p in [&mut tri.a, &mut tri.b, &mut tri.c] {
                let rel = p.to_vec3() - pivot;
                *p = Point3::from_vec3(pivot + rot * rel);
            }
        }
        Ok(())
    }

    /// Return the 3 orthonormal column vectors `[col_x, col_y, col_z]` of the Euler XYZ rotation in degrees.
    pub fn euler_xyz_deg_columns(
        rx_deg: f64,
        ry_deg: f64,
        rz_deg: f64,
    ) -> Result<[[f64; 3]; 3], GeomError> {
        if !rx_deg.is_finite() || !ry_deg.is_finite() || !rz_deg.is_finite() {
            return Err(GeomError::InvalidTransform(
                "rotation angles must be finite",
            ));
        }
        let rot = euler_xyz_deg_mat3(rx_deg, ry_deg, rz_deg);
        Ok([
            rot.x_axis.to_array(),
            rot.y_axis.to_array(),
            rot.z_axis.to_array(),
        ])
    }

    /// Combine triangles from multiple meshes into a single mesh.
    pub fn merge(meshes: &[TriangleMesh]) -> Result<TriangleMesh, GeomError> {
        Self::merge_refs(meshes)
    }

    /// Combine triangles from borrowed meshes (e.g. behind `Arc`) into a single mesh
    /// without cloning the source meshes first.
    pub fn merge_refs<'a>(
        meshes: impl IntoIterator<Item = &'a TriangleMesh>,
    ) -> Result<TriangleMesh, GeomError> {
        let refs: Vec<&TriangleMesh> = meshes.into_iter().collect();
        let total: usize = refs.iter().map(|m| m.triangles.len()).sum();
        let mut all = Vec::with_capacity(total);
        for m in refs {
            all.extend_from_slice(&m.triangles);
        }
        TriangleMesh::new(all)
    }
}

fn sin_cos_deg_exact(deg: f64) -> (f64, f64) {
    let rem = deg.rem_euclid(360.0);
    const EPS: f64 = 1e-12;
    if rem < EPS || (360.0 - rem) < EPS {
        (0.0, 1.0)
    } else if (rem - 90.0).abs() < EPS {
        (1.0, 0.0)
    } else if (rem - 180.0).abs() < EPS {
        (0.0, -1.0)
    } else if (rem - 270.0).abs() < EPS {
        (-1.0, 0.0)
    } else {
        deg.to_radians().sin_cos()
    }
}

fn euler_xyz_deg_mat3(rx_deg: f64, ry_deg: f64, rz_deg: f64) -> glam::DMat3 {
    let (sx, cx) = sin_cos_deg_exact(rx_deg);
    let (sy, cy) = sin_cos_deg_exact(ry_deg);
    let (sz, cz) = sin_cos_deg_exact(rz_deg);
    let mx = glam::DMat3::from_cols(
        glam::DVec3::new(1.0, 0.0, 0.0),
        glam::DVec3::new(0.0, cx, sx),
        glam::DVec3::new(0.0, -sx, cx),
    );
    let my = glam::DMat3::from_cols(
        glam::DVec3::new(cy, 0.0, -sy),
        glam::DVec3::new(0.0, 1.0, 0.0),
        glam::DVec3::new(sy, 0.0, cy),
    );
    let mz = glam::DMat3::from_cols(
        glam::DVec3::new(cz, sz, 0.0),
        glam::DVec3::new(-sz, cz, 0.0),
        glam::DVec3::new(0.0, 0.0, 1.0),
    );
    mx * my * mz
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_orientation_and_area() {
        let mut square = Polygon::new(vec![
            Point2::from_mm(0.0, 0.0).unwrap(),
            Point2::from_mm(10.0, 0.0).unwrap(),
            Point2::from_mm(10.0, 10.0).unwrap(),
            Point2::from_mm(0.0, 10.0).unwrap(),
        ]);
        assert!(square.is_ccw());
        assert!((square.area_mm2() - 100.0).abs() < 1e-6);
        assert!((square.perimeter_mm() - 40.0).abs() < 1e-6);
        assert!(square.contains_point(Point2::from_mm(5.0, 5.0).unwrap()));
        assert!(!square.contains_point(Point2::from_mm(15.0, 5.0).unwrap()));

        square.ensure_cw();
        assert!(!square.is_ccw());
    }

    #[test]
    fn expolygon_hole_subtraction() {
        let outer = Polygon::new(vec![
            Point2::from_mm(0.0, 0.0).unwrap(),
            Point2::from_mm(20.0, 0.0).unwrap(),
            Point2::from_mm(20.0, 20.0).unwrap(),
            Point2::from_mm(0.0, 20.0).unwrap(),
        ]);
        let hole = Polygon::new(vec![
            Point2::from_mm(5.0, 5.0).unwrap(),
            Point2::from_mm(15.0, 5.0).unwrap(),
            Point2::from_mm(15.0, 15.0).unwrap(),
            Point2::from_mm(5.0, 15.0).unwrap(),
        ]);
        let ex = ExPolygon::new(outer, vec![hole]);
        assert!((ex.area_mm2() - 300.0).abs() < 1e-6);
        assert!(ex.contains_point(Point2::from_mm(2.0, 2.0).unwrap()));
        assert!(!ex.contains_point(Point2::from_mm(10.0, 10.0).unwrap()));
    }

    #[test]
    fn non_finite_coordinates_rejected() {
        assert!(matches!(
            mm_to_nm(f64::NAN),
            Err(GeomError::NonFiniteCoordinate(_))
        ));
        assert!(matches!(
            mm_to_nm(f64::INFINITY),
            Err(GeomError::NonFiniteCoordinate(_))
        ));
        assert!(matches!(
            TriangleMesh::new(vec![]),
            Err(GeomError::EmptyMesh)
        ));
    }

    #[test]
    fn mesh_scale_rotate_and_merge_preserve_geometry() {
        let make_box = |w: f64, d: f64, h: f64| {
            let tris = [
                ((0.0, 0.0, 0.0), (0.0, d, 0.0), (w, d, 0.0)),
                ((0.0, 0.0, 0.0), (w, d, 0.0), (w, 0.0, 0.0)),
                ((0.0, 0.0, h), (w, 0.0, h), (w, d, h)),
                ((0.0, 0.0, h), (w, d, h), (0.0, d, h)),
                ((0.0, 0.0, 0.0), (w, 0.0, 0.0), (w, 0.0, h)),
                ((0.0, 0.0, 0.0), (w, 0.0, h), (0.0, 0.0, h)),
                ((0.0, d, 0.0), (0.0, d, h), (w, d, h)),
                ((0.0, d, 0.0), (w, d, h), (w, d, 0.0)),
                ((0.0, 0.0, 0.0), (0.0, 0.0, h), (0.0, d, h)),
                ((0.0, 0.0, 0.0), (0.0, d, h), (0.0, d, 0.0)),
                ((w, 0.0, 0.0), (w, d, 0.0), (w, d, h)),
                ((w, 0.0, 0.0), (w, d, h), (w, 0.0, h)),
            ]
            .into_iter()
            .map(|(a, b, c)| {
                Triangle::new(
                    Point3::new(a.0, a.1, a.2),
                    Point3::new(b.0, b.1, b.2),
                    Point3::new(c.0, c.1, c.2),
                )
            })
            .collect();
            TriangleMesh::new(tris).unwrap()
        };

        let mut m = make_box(20.0, 10.0, 5.0);
        let orig_vol = m.signed_volume_mm3();
        assert!((orig_vol - 1000.0).abs() < 1e-4);

        m.scale(2.0, 1.5, 3.0).unwrap();
        assert!((m.signed_volume_mm3() - orig_vol * 9.0).abs() < 1e-3);
        let sz_before = m.aabb().unwrap().size();
        assert!((sz_before.x - 40.0).abs() < 1e-4);
        assert!((sz_before.y - 15.0).abs() < 1e-4);

        m.rotate_euler_deg(0.0, 0.0, 90.0).unwrap();
        assert!((m.signed_volume_mm3() - orig_vol * 9.0).abs() < 1e-3);
        let sz_after = m.aabb().unwrap().size();
        assert!((sz_after.x - 15.0).abs() < 1e-4);
        assert!((sz_after.y - 40.0).abs() < 1e-4);

        let b2 = make_box(10.0, 10.0, 10.0);
        let merged = TriangleMesh::merge(&[m.clone(), b2]).unwrap();
        assert_eq!(merged.triangles.len(), 24);
        assert!(TriangleMesh::merge(&[]).is_err());
        let by_ref = TriangleMesh::merge_refs([&m, &m]).unwrap();
        assert_eq!(by_ref.triangles.len(), 24);
        assert!((by_ref.signed_volume_mm3() - 2.0 * m.signed_volume_mm3()).abs() < 1e-6);
        assert!(TriangleMesh::merge_refs(std::iter::empty()).is_err());

        let tri = m.triangles[0];
        let f = tri.flipped();
        assert_eq!(f.a, tri.a);
        assert_eq!(f.b, tri.c);
        assert_eq!(f.c, tri.b);
        assert!((f.double_area_vec() + tri.double_area_vec()).length() < 1e-9);
        assert_eq!(f.flipped(), tri);

        assert!(m.scale(0.0, 1.0, 1.0).is_err());
        assert!(m.scale(-1.0, 1.0, 1.0).is_err());
        assert!(m.scale(f64::NAN, 1.0, 1.0).is_err());
        assert!(m.rotate_euler_deg(f64::INFINITY, 0.0, 0.0).is_err());
    }

    #[test]
    fn convex_hull_2d_handles_concavity_duplicates_and_collinear_cases() {
        assert!(convex_hull_2d(&[]).is_none());
        let p0 = Point2::from_mm(0.0, 0.0).unwrap();
        let p1 = Point2::from_mm(5.0, 0.0).unwrap();
        let p2 = Point2::from_mm(10.0, 0.0).unwrap();
        assert!(convex_hull_2d(&[p0, p1]).is_none());
        assert!(convex_hull_2d(&[p0, p1, p2]).is_none());
        assert!(convex_hull_2d(&[p0, p0, p1, p1]).is_none());

        // Square with interior points and boundary midpoint + duplicates.
        let pts = vec![
            Point2::from_mm(0.0, 0.0).unwrap(),
            Point2::from_mm(10.0, 0.0).unwrap(),
            Point2::from_mm(5.0, 0.0).unwrap(),
            Point2::from_mm(10.0, 10.0).unwrap(),
            Point2::from_mm(0.0, 10.0).unwrap(),
            Point2::from_mm(3.0, 4.0).unwrap(),
            Point2::from_mm(7.0, 6.0).unwrap(),
            Point2::from_mm(0.0, 0.0).unwrap(),
        ];
        let hull = convex_hull_2d(&pts).expect("non-collinear hull");
        assert!(hull.is_ccw());
        assert_eq!(hull.points.len(), 4);
        assert!((hull.area_mm2() - 100.0).abs() < 1e-6);

        // Concave L-shape wraps the notch into a 10x10 pentagon/quadrilateral? Wait:
        // L-shape vertices: (0,0), (10,0), (10,3), (3,3), (3,10), (0,10) -> 5-vertex convex hull.
        let l_pts = vec![
            Point2::from_mm(0.0, 0.0).unwrap(),
            Point2::from_mm(10.0, 0.0).unwrap(),
            Point2::from_mm(10.0, 3.0).unwrap(),
            Point2::from_mm(3.0, 3.0).unwrap(),
            Point2::from_mm(3.0, 10.0).unwrap(),
            Point2::from_mm(0.0, 10.0).unwrap(),
        ];
        let l_hull = convex_hull_2d(&l_pts).expect("L-shape convex hull");
        assert!(l_hull.is_ccw());
        assert_eq!(l_hull.points.len(), 5);
        // Area of 10x10 minus upper-right triangle (7x7 / 2 = 24.5) = 75.5 mm^2.
        assert!((l_hull.area_mm2() - 75.5).abs() < 1e-6);
    }

    #[test]
    fn right_angle_euler_rotations_are_exact_and_general_angles_match_quat() {
        let cols = TriangleMesh::euler_xyz_deg_columns(180.0, 0.0, 0.0).unwrap();
        assert_eq!(cols, [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]);

        let cols_y = TriangleMesh::euler_xyz_deg_columns(0.0, 90.0, 0.0).unwrap();
        assert_eq!(cols_y, [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]);
        let cols_yz = TriangleMesh::euler_xyz_deg_columns(0.0, 90.0, -270.0).unwrap();
        assert_eq!(cols_yz, [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]]);

        let q = glam::DQuat::from_euler(
            glam::EulerRot::XYZ,
            37.0_f64.to_radians(),
            (-53.0_f64).to_radians(),
            129.0_f64.to_radians(),
        );
        let gen_cols = TriangleMesh::euler_xyz_deg_columns(37.0, -53.0, 129.0).unwrap();
        let expected_cols = [
            (q * glam::DVec3::X).to_array(),
            (q * glam::DVec3::Y).to_array(),
            (q * glam::DVec3::Z).to_array(),
        ];
        for c in 0..3 {
            for r in 0..3 {
                assert!((gen_cols[c][r] - expected_cols[c][r]).abs() < 1e-12);
            }
        }

        // Flipping two symmetric counterbore triangles 180 deg around X keeps bit-identical Z.
        let mut sym = TriangleMesh::new(vec![
            Triangle::new(
                Point3::new(-34.2, -22.2, 21.5),
                Point3::new(34.2, -22.2, 21.5),
                Point3::new(0.0, 0.0, 25.0),
            ),
            Triangle::new(
                Point3::new(-34.2, 22.2, 21.5),
                Point3::new(34.2, 22.2, 21.5),
                Point3::new(0.0, 0.0, 19.0),
            ),
        ])
        .unwrap();
        sym.rotate_euler_deg(180.0, 0.0, 0.0).unwrap();
        assert_eq!(sym.triangles[0].a.z, sym.triangles[1].a.z);
        assert_eq!(sym.triangles[0].b.z, sym.triangles[1].b.z);
    }
}
