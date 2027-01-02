use std::ops::{Mul, Neg};

use crate::{
    dodeca::{Side, Vertex},
    math::{MDirection, MIsometry, MPoint, MVector},
};

/// A hyperbolic plane. This data structure uses a separate "exponent" field to
/// allow for planes very far from the origin. This struct is meant to be used
/// with world generation.
#[derive(Debug, Copy, Clone)]
pub struct Plane {
    scaled_normal: MVector<f32>,
    exponent: f32, // Multiply "normal" by e^exponent to get the actual normal vector
}

impl From<Side> for Plane {
    /// A surface overlapping with a particular dodecahedron side
    fn from(side: Side) -> Self {
        Plane::from(*side.normal())
    }
}

impl From<MDirection<f32>> for Plane {
    fn from(normal: MDirection<f32>) -> Self {
        Plane {
            scaled_normal: normal.into(),
            exponent: 0.0,
        }
    }
}

impl From<na::Unit<na::Vector3<f32>>> for Plane {
    /// A plane passing through the origin
    fn from(x: na::UnitVector3<f32>) -> Self {
        Self::from(MDirection::from(x))
    }
}

impl Neg for Plane {
    type Output = Self;
    fn neg(self) -> Self {
        Self {
            scaled_normal: -self.scaled_normal,
            exponent: self.exponent,
        }
    }
}

impl Mul<Plane> for Side {
    type Output = Plane;
    /// Reflect a plane across the side
    fn mul(self, rhs: Plane) -> Plane {
        self.reflection() * rhs
    }
}

impl Mul<Plane> for &MIsometry<f32> {
    type Output = Plane;
    fn mul(self, rhs: Plane) -> Plane {
        Plane {
            scaled_normal: self * rhs.scaled_normal,
            exponent: rhs.exponent,
        }
        .update_exponent()
    }
}

impl Plane {
    /// Hyperbolic normal vector identifying the plane, possibly scaled to avoid
    /// being too large to represent in an f32.
    pub fn scaled_normal(&self) -> &MVector<f32> {
        &self.scaled_normal
    }

    /// Shortest distance between the plane and a point
    pub fn distance_to(&self, point: &MPoint<f32>) -> f32 {
        if self.exponent == 0.0 {
            libm::asinhf(self.scaled_normal.mip(point))
        } else {
            let mip_2 = self.scaled_normal.mip(point) * 2.0;
            (libm::logf(mip_2.abs()) + self.exponent) * mip_2.signum()
        }
    }

    /// Precompute a chunk-local projection of this plane so repeated queries inside the same
    /// chunk avoid transforming coordinates back to node space.
    #[inline]
    pub fn in_chunk(&self, chunk: Vertex) -> ChunkPlane {
        // `dual_to_node` is a Minkowski isometry whose inverse is `node_to_dual`, so for
        // `v = [s * coord, 1]` we have `<n, M v>_h = <M^-1 n, v>_h` and
        // `-<M v, M v>_h = -<v, v>_h = 1 - s^2 * ||coord||^2`.
        let dual_normal = chunk.node_to_dual() * self.scaled_normal;
        let s = Vertex::chunk_to_dual_factor();
        ChunkPlane {
            scaled_normal: MVector::new(
                dual_normal.x * s,
                dual_normal.y * s,
                dual_normal.z * s,
                dual_normal.w,
            ),
            chunk_to_dual_sq: s * s,
            origin_mip: -self.scaled_normal.w,
            exponent: self.exponent,
        }
    }

    /// Like `distance_to`, but using chunk coordinates for a chunk in the same node space
    #[inline]
    pub fn distance_to_chunk(&self, chunk: Vertex, coord: &na::Vector3<f32>) -> f32 {
        self.in_chunk(chunk).distance_to(coord)
    }

    fn update_exponent(mut self) -> Self {
        // For simplicity, we use the basic approximation of sinh whenever the
        // exponent is nonzero, so we want to only update the exponent when
        // we're sure such an approximation will be good enough. Once the
        // vector's w-coordinate is above 1.0e8, the error becomes unnoticeable
        // even with double-precision floating point. With single-precision,
        // it's overkill, but there's no real downside to using a large value
        // here.

        // Note that this is a one-way operation. Since trying to use matrices
        // to transform a plane closer to the origin would result in a kind of
        // catastrophic cancellation, Plane is not designed to handle that kind
        // of use case.
        while self.scaled_normal.w.abs() > 1.0e8 {
            self.scaled_normal *= libm::expf(-16.0);
            self.exponent += 16.0;
        }
        self
    }
}

/// A hyperbolic plane pre-transformed into a specific chunk's coordinate frame.
#[derive(Debug, Copy, Clone)]
pub struct ChunkPlane {
    scaled_normal: MVector<f32>,
    chunk_to_dual_sq: f32,
    origin_mip: f32,
    exponent: f32,
}

impl ChunkPlane {
    /// Minkowski inner product between this plane's scaled normal and the normalized point
    /// at chunk coordinate `coord`.
    #[inline]
    pub fn mip_to(&self, coord: &na::Vector3<f32>) -> f32 {
        let norm_sq = 1.0 - self.chunk_to_dual_sq * coord.norm_squared();
        if norm_sq <= 0.0 {
            debug_assert!(
                false,
                "Tried to normalize a non-point-like vector as a point."
            );
            return self.origin_mip;
        }
        let raw_mip = self.scaled_normal.x * coord.x
            + self.scaled_normal.y * coord.y
            + self.scaled_normal.z * coord.z
            - self.scaled_normal.w;
        raw_mip / libm::sqrtf(norm_sq)
    }

    /// Shortest distance between the plane and a point given in chunk coordinates.
    #[inline]
    pub fn distance_to(&self, coord: &na::Vector3<f32>) -> f32 {
        let mip = self.mip_to(coord);
        if self.exponent == 0.0 {
            libm::asinhf(mip)
        } else {
            let mip_2 = mip * 2.0;
            (libm::logf(mip_2.abs()) + self.exponent) * mip_2.signum()
        }
    }

    /// Returns whether `self.distance_to(coord) > threshold`, avoiding `asinhf` when
    /// `exponent == 0.0` by comparing against `sinh_threshold = libm::sinhf(threshold)`.
    #[inline]
    pub fn distance_gt(
        &self,
        coord: &na::Vector3<f32>,
        threshold: f32,
        sinh_threshold: f32,
    ) -> bool {
        if self.exponent == 0.0 {
            self.mip_to(coord) > sinh_threshold
        } else {
            self.distance_to(coord) > threshold
        }
    }

    /// Returns whether `self.distance_to(coord) < threshold`, avoiding `asinhf` when
    /// `exponent == 0.0` by comparing against `sinh_threshold = libm::sinhf(threshold)`.
    #[inline]
    pub fn distance_lt(
        &self,
        coord: &na::Vector3<f32>,
        threshold: f32,
        sinh_threshold: f32,
    ) -> bool {
        if self.exponent == 0.0 {
            self.mip_to(coord) < sinh_threshold
        } else {
            self.distance_to(coord) < threshold
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::*;

    #[test]
    fn distance_sanity() {
        for &axis in &[
            na::Vector3::x_axis(),
            na::Vector3::y_axis(),
            na::Vector3::z_axis(),
        ] {
            for &distance in &[-1.5, 0.0, 1.5] {
                let plane = Plane::from(axis);
                assert_abs_diff_eq!(
                    plane.distance_to(
                        &(MIsometry::translation_along(&(axis.into_inner() * distance))
                            * MPoint::origin())
                    ),
                    distance,
                    epsilon = 1e-6
                );
            }
        }
    }

    #[test]
    fn check_surface_flipped() {
        let root = Plane::from(Side::A);
        assert_abs_diff_eq!(
            root.distance_to_chunk(Vertex::A, &na::Vector3::new(-1.0, 1.0, 1.0)),
            -root.distance_to_chunk(Vertex::J, &na::Vector3::new(-1.0, 1.0, 1.0)),
            epsilon = 1e-5
        );
    }

    #[test]
    fn check_surface_on_plane() {
        assert_abs_diff_eq!(
            Plane::from(Side::A).distance_to_chunk(
                Vertex::from_sides([Side::A, Side::B, Side::C]).unwrap(),
                &na::Vector3::new(0.0, 0.7, 0.1), // The first 0.0 is important, the plane is the midplane of the cube in Side::A direction
            ),
            0.0,
            epsilon = 1e-6,
        );
    }

    #[test]
    fn check_elevation_consistency() {
        let abc = Vertex::from_sides([Side::A, Side::B, Side::C]).unwrap();

        // A cube corner should have the same elevation seen from different cubes
        assert_abs_diff_eq!(
            Plane::from(Side::A).distance_to_chunk(abc, &na::Vector3::new(1.0, 1.0, 1.0)),
            Plane::from(Side::A).distance_to_chunk(
                Vertex::from_sides([Side::F, Side::H, Side::J]).unwrap(),
                &na::Vector3::new(1.0, 1.0, 1.0),
            ),
            epsilon = 1e-6,
        );

        // The same corner should have the same distance_to_chunk when represented from the same cube at different corners
        assert_abs_diff_eq!(
            Plane::from(Side::A).distance_to_chunk(abc, &na::Vector3::new(0.0, 1.0, 1.0)),
            (Side::A * Plane::from(Side::A))
                .distance_to_chunk(abc, &na::Vector3::new(0.0, 1.0, 1.0),),
            epsilon = 1e-6,
        );

        // Corners of midplane cubes separated by the midplane should have the same distance_to_chunk with a different sign
        assert_abs_diff_eq!(
            Plane::from(Side::A).distance_to_chunk(abc, &na::Vector3::new(1.0, 1.0, 1.0)),
            -Plane::from(Side::A).distance_to_chunk(abc, &na::Vector3::new(-1.0, 1.0, 1.0)),
            epsilon = 1e-6,
        );

        // Corners of midplane cubes not separated by the midplane should have the same distance_to_chunk
        assert_abs_diff_eq!(
            Plane::from(Side::A).distance_to_chunk(abc, &na::Vector3::new(1.0, 1.0, 1.0)),
            Plane::from(Side::A).distance_to_chunk(abc, &na::Vector3::new(1.0, 1.0, -1.0)),
            epsilon = 1e-6,
        );
    }

    #[test]
    fn large_distances() {
        for offset in [10.0, -10.0] {
            let mut plane = Plane::from(MDirection::x());
            let point = MPoint::<f32>::origin();
            let mut expected_distance = 0.0;

            for _ in 0..200 {
                plane = &MIsometry::translation_along(&(na::Vector3::x() * offset)) * plane;
                expected_distance -= offset;
                assert_abs_diff_eq!(
                    plane.distance_to(&point),
                    expected_distance,
                    epsilon = 1.0e-6
                );
            }
        }
    }

    #[test]
    fn chunk_plane_matches_node_space_distance() {
        let near_planes = [Plane::from(Side::A), -Plane::from(Side::B)];
        let step = MIsometry::translation_along(&na::Vector3::new(10.0, 0.0, 0.0));
        let mut far_plane = Plane::from(Side::A);
        for _ in 0..3 {
            far_plane = &step * far_plane;
        }
        assert!(far_plane.exponent > 0.0);

        let coords = [
            na::Vector3::new(0.0, 0.0, 0.0),
            na::Vector3::new(0.5, 0.5, 0.5),
            na::Vector3::new(0.25, 0.75, 0.125),
            na::Vector3::new(1.0, 1.0, 1.0),
            na::Vector3::new(-1.0, 1.0, -1.0),
        ];

        for plane in [near_planes[0], near_planes[1], far_plane] {
            for vertex in Vertex::iter() {
                let chunk_plane = plane.in_chunk(vertex);
                for coord in &coords {
                    let pos =
                        MVector::from(vertex.chunk_to_node() * coord.push(1.0)).normalized_point();
                    let expected = plane.distance_to(&pos);
                    let via_chunk_plane = chunk_plane.distance_to(coord);
                    let via_method = plane.distance_to_chunk(vertex, coord);
                    assert_eq!(via_chunk_plane.to_bits(), via_method.to_bits());
                    assert_abs_diff_eq!(via_chunk_plane, expected, epsilon = 2.0e-6);
                }
            }
        }
    }

    #[test]
    fn chunk_plane_threshold_helpers_match_distance() {
        let step = MIsometry::translation_along(&na::Vector3::new(10.0, 0.0, 0.0));
        let mut far_plane = Plane::from(Side::A);
        for _ in 0..3 {
            far_plane = &step * far_plane;
        }
        let planes = [
            Plane::from(Side::A),
            -Plane::from(Side::B),
            far_plane,
            -far_plane,
        ];
        let thresholds = [-15.0_f32, 0.075, 0.15, 0.3, 0.9, 15.0];

        for plane in planes {
            for vertex in Vertex::iter() {
                let cp = plane.in_chunk(vertex);
                for step_i in 0..=4 {
                    let t = step_i as f32 * 0.25;
                    let coord = na::Vector3::new(t, 1.0 - t, 0.5);
                    let dist = cp.distance_to(&coord);
                    for &th in &thresholds {
                        let s = libm::sinhf(th);
                        assert_eq!(cp.distance_gt(&coord, th, s), dist > th);
                        assert_eq!(cp.distance_lt(&coord, th, s), dist < th);
                    }
                }
            }
        }

        // Verify bit-exact boundary agreement around sinhf(threshold) for the inequalities
        // used by road and road-support generation.
        for &th in &[0.3_f32, 0.9] {
            let s = libm::sinhf(th);
            let bits = s.to_bits() as i32;
            for delta in -4..=4 {
                let m = f32::from_bits((bits + delta) as u32);
                assert_eq!(libm::asinhf(m) > th, m > s);
            }
        }
        for &th in &[0.075_f32, 0.15] {
            let s = libm::sinhf(th);
            let bits = s.to_bits() as i32;
            for delta in -4..=4 {
                let m = f32::from_bits((bits + delta) as u32);
                assert_eq!(libm::asinhf(m) < th, m < s);
            }
        }
    }
}
