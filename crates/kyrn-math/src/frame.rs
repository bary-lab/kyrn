use crate::mat::{Mat3, Mat4};
use crate::vec::{Vec2, Vec3};

/// Right-handed orthonormal 3D coordinate frame (maps directly to STEP `AXIS2_PLACEMENT_3D`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame3 {
    pub origin: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Default for Frame3 {
    fn default() -> Self {
        Self::WORLD
    }
}

impl Frame3 {
    pub const WORLD: Self = Self {
        origin: Vec3::ZERO,
        x: Vec3::X,
        y: Vec3::Y,
        z: Vec3::Z,
    };

    pub const XY: Self = Self::WORLD;

    pub const XZ: Self = Self {
        origin: Vec3::ZERO,
        x: Vec3::X,
        y: Vec3::Z,
        z: Vec3::new(0.0, -1.0, 0.0),
    };

    pub const YZ: Self = Self {
        origin: Vec3::ZERO,
        x: Vec3::Y,
        y: Vec3::Z,
        z: Vec3::X,
    };

    /// Construct a right-handed orthonormal frame from origin and Z normal.
    /// Aligns X with world +X whenever `normal` is not nearly parallel to X (so normal=+Z yields standard XY).
    pub fn from_origin_normal(origin: Vec3, normal: Vec3) -> Self {
        let z = normal.normalize();
        let x_hint = if z.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        Self::from_origin_z_x(origin, z, x_hint)
    }

    /// Construct a right-handed orthonormal frame from origin, Z axis, and preferred X hint.
    pub fn from_origin_z_x(origin: Vec3, z_axis: Vec3, x_hint: Vec3) -> Self {
        let z = z_axis.normalize();
        let proj = x_hint - z * x_hint.dot(z);
        let x = proj.try_normalize().unwrap_or_else(|| z.any_orthogonal());
        let y = z.cross(x).normalize();
        Self { origin, x, y, z }
    }

    /// Convert a 3D point in local frame coordinates to world coordinates.
    #[inline]
    pub fn local_to_world(&self, p: Vec3) -> Vec3 {
        self.origin + self.x * p.x + self.y * p.y + self.z * p.z
    }

    /// Convert a 2D point `(u, v)` on the frame's XY plane to world coordinates.
    #[inline]
    pub fn point_2d(&self, u: f64, v: f64) -> Vec3 {
        self.origin + self.x * u + self.y * v
    }

    /// Convert a world 3D point into local `(x, y, z)` coordinates.
    #[inline]
    pub fn world_to_local(&self, p: Vec3) -> Vec3 {
        let d = p - self.origin;
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// Project a world 3D point onto the frame's XY plane as `(u, v)`.
    #[inline]
    pub fn project_2d(&self, p: Vec3) -> Vec2 {
        let d = p - self.origin;
        Vec2::new(d.dot(self.x), d.dot(self.y))
    }

    /// Signed distance from point `p` to this frame's XY plane.
    #[inline]
    pub fn signed_distance(&self, p: Vec3) -> f64 {
        (p - self.origin).dot(self.z)
    }

    #[inline]
    pub fn vector_to_world(&self, v: Vec3) -> Vec3 {
        self.x * v.x + self.y * v.y + self.z * v.z
    }

    #[inline]
    pub fn vector_to_local(&self, v: Vec3) -> Vec3 {
        Vec3::new(v.dot(self.x), v.dot(self.y), v.dot(self.z))
    }

    /// Flip normal (`z -> -z`, `y -> -y`) keeping right-handedness.
    pub fn flipped(&self) -> Self {
        Self {
            origin: self.origin,
            x: self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Apply a rigid/similarity transform to this frame.
    pub fn transformed(&self, t: &Transform) -> Self {
        let origin = t.apply_point(self.origin);
        let z = t.apply_normal(self.z);
        let x_raw = t.apply_vector(self.x);
        Self::from_origin_z_x(origin, z, x_raw)
    }
}

/// 3D affine transformation (translation, rotation, uniform/non-uniform scale, mirror).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform {
    pub mat: Mat4,
    pub normal_mat: Mat3,
    pub det_sign: f64,
}

impl Default for Transform {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Transform {
    pub const IDENTITY: Self = Self {
        mat: Mat4::IDENTITY,
        normal_mat: Mat3::IDENTITY,
        det_sign: 1.0,
    };

    pub fn from_mat4(mat: Mat4) -> Self {
        let upper = mat.upper_3x3();
        let det = upper.det();
        let det_sign = if det < 0.0 { -1.0 } else { 1.0 };
        let normal_mat = upper
            .inverse()
            .map(|inv| inv.transpose())
            .unwrap_or(Mat3::IDENTITY);
        Self {
            mat,
            normal_mat,
            det_sign,
        }
    }

    pub fn translate(v: Vec3) -> Self {
        Self::from_mat4(Mat4::new([
            [1.0, 0.0, 0.0, v.x],
            [0.0, 1.0, 0.0, v.y],
            [0.0, 0.0, 1.0, v.z],
            [0.0, 0.0, 0.0, 1.0],
        ]))
    }

    pub fn scale(s: f64) -> Self {
        Self::scale_xyz(s, s, s)
    }

    pub fn scale_xyz(sx: f64, sy: f64, sz: f64) -> Self {
        Self::from_mat4(Mat4::new([
            [sx, 0.0, 0.0, 0.0],
            [0.0, sy, 0.0, 0.0],
            [0.0, 0.0, sz, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]))
    }

    /// Rotation around an axis passing through `origin` by `angle` radians.
    pub fn rotate_axis(origin: Vec3, axis: Vec3, angle: f64) -> Self {
        let k = axis.normalize();
        let (s, c) = angle.sin_cos();
        let omc = 1.0 - c;
        let rot = Mat4::new([
            [
                c + k.x * k.x * omc,
                k.x * k.y * omc - k.z * s,
                k.x * k.z * omc + k.y * s,
                0.0,
            ],
            [
                k.y * k.x * omc + k.z * s,
                c + k.y * k.y * omc,
                k.y * k.z * omc - k.x * s,
                0.0,
            ],
            [
                k.z * k.x * omc - k.y * s,
                k.z * k.y * omc + k.x * s,
                c + k.z * k.z * omc,
                0.0,
            ],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        if origin.norm_sq() < 1e-24 {
            Self::from_mat4(rot)
        } else {
            let t_back = Self::translate(-origin);
            let t_fwd = Self::translate(origin);
            t_fwd.then(&Self::from_mat4(rot)).then(&t_back)
        }
    }

    pub fn rotate_x(angle: f64) -> Self {
        Self::rotate_axis(Vec3::ZERO, Vec3::X, angle)
    }

    pub fn rotate_y(angle: f64) -> Self {
        Self::rotate_axis(Vec3::ZERO, Vec3::Y, angle)
    }

    pub fn rotate_z(angle: f64) -> Self {
        Self::rotate_axis(Vec3::ZERO, Vec3::Z, angle)
    }

    /// Reflection across the plane passing through `origin` with unit normal `normal`.
    pub fn mirror_plane(origin: Vec3, normal: Vec3) -> Self {
        let n = normal.normalize();
        let refl = Mat4::new([
            [1.0 - 2.0 * n.x * n.x, -2.0 * n.x * n.y, -2.0 * n.x * n.z, 0.0],
            [-2.0 * n.y * n.x, 1.0 - 2.0 * n.y * n.y, -2.0 * n.y * n.z, 0.0],
            [-2.0 * n.z * n.x, -2.0 * n.z * n.y, 1.0 - 2.0 * n.z * n.z, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        Self::translate(origin)
            .then(&Self::from_mat4(refl))
            .then(&Self::translate(-origin))
    }

    /// Construct a rigid placement transform mapping local coordinates of `Frame3::WORLD` into `f`.
    pub fn from_frame(f: &Frame3) -> Self {
        Self::from_mat4(Mat4 {
            m: [
                [f.x.x, f.y.x, f.z.x, f.origin.x],
                [f.x.y, f.y.y, f.z.y, f.origin.y],
                [f.x.z, f.y.z, f.z.z, f.origin.z],
                [0.0, 0.0, 0.0, 1.0],
            ],
        })
    }

    /// Construct the rigid transform mapping points from frame `from` into frame `to`.
    pub fn from_frame_to_frame(from: &Frame3, to: &Frame3) -> Self {
        let tf_to = Self::from_frame(to);
        if let Some(inv_from) = Self::from_frame(from).inverse() {
            tf_to.then(&inv_from)
        } else {
            tf_to
        }
    }

    /// Compose `self * rhs` (apply `rhs` first, then `self`).
    pub fn then(&self, rhs: &Self) -> Self {
        Self::from_mat4(self.mat.mul_mat(rhs.mat))
    }

    pub fn inverse(&self) -> Option<Self> {
        self.mat.inverse_affine().map(Self::from_mat4)
    }

    #[inline]
    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        self.mat.mul_point(p)
    }

    #[inline]
    pub fn apply_vector(&self, v: Vec3) -> Vec3 {
        self.mat.mul_vector(v)
    }

    #[inline]
    pub fn apply_normal(&self, n: Vec3) -> Vec3 {
        self.normal_mat.mul_vec(n).normalize()
    }

    /// Returns true if the transform reverses orientation (e.g. reflection).
    #[inline]
    pub fn reverses_orientation(&self) -> bool {
        self.det_sign < 0.0
    }

    /// Uniform scale factor (estimated from X basis length).
    #[inline]
    pub fn uniform_scale(&self) -> f64 {
        self.apply_vector(Vec3::X).norm()
    }
}
