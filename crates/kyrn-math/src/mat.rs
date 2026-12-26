use crate::vec::{Vec3, Vec4};

/// 3x3 row-major matrix.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat3 {
    pub m: [[f64; 3]; 3],
}

impl Default for Mat3 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Mat3 {
    pub const ZERO: Self = Self { m: [[0.0; 3]; 3] };
    pub const IDENTITY: Self = Self {
        m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    };

    #[inline]
    pub const fn new(m: [[f64; 3]; 3]) -> Self {
        Self { m }
    }

    #[inline]
    pub fn from_cols(c0: Vec3, c1: Vec3, c2: Vec3) -> Self {
        Self {
            m: [
                [c0.x, c1.x, c2.x],
                [c0.y, c1.y, c2.y],
                [c0.z, c1.z, c2.z],
            ],
        }
    }

    #[inline]
    pub fn mul_vec(self, v: Vec3) -> Vec3 {
        Vec3::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z,
        )
    }

    pub fn mul_mat(self, b: Self) -> Self {
        let mut r = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                r[i][j] = self.m[i][0] * b.m[0][j]
                    + self.m[i][1] * b.m[1][j]
                    + self.m[i][2] * b.m[2][j];
            }
        }
        Self { m: r }
    }

    pub fn transpose(self) -> Self {
        Self {
            m: [
                [self.m[0][0], self.m[1][0], self.m[2][0]],
                [self.m[0][1], self.m[1][1], self.m[2][1]],
                [self.m[0][2], self.m[1][2], self.m[2][2]],
            ],
        }
    }

    pub fn det(self) -> f64 {
        let m = self.m;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    pub fn inverse(self) -> Option<Self> {
        let d = self.det();
        if d.abs() < 1e-15 {
            return None;
        }
        let inv_d = 1.0 / d;
        let m = self.m;
        Some(Self {
            m: [
                [
                    (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_d,
                    (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_d,
                    (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_d,
                ],
                [
                    (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_d,
                    (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_d,
                    (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_d,
                ],
                [
                    (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_d,
                    (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_d,
                    (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_d,
                ],
            ],
        })
    }

    /// Eigenvalues and eigenvectors of a symmetric 3x3 matrix via Jacobi rotations.
    /// Returns `(eigenvalues_sorted_asc, [eigenvector_0, eigenvector_1, eigenvector_2])`.
    pub fn symmetric_eigen(self) -> ([f64; 3], [Vec3; 3]) {
        let mut a = self.m;
        let mut v = Self::IDENTITY.m;
        for _ in 0..50 {
            let mut p = 0;
            let mut q = 1;
            let mut max_off = a[0][1].abs();
            if a[0][2].abs() > max_off {
                max_off = a[0][2].abs();
                p = 0;
                q = 2;
            }
            if a[1][2].abs() > max_off {
                max_off = a[1][2].abs();
                p = 1;
                q = 2;
            }
            if max_off < 1e-14 {
                break;
            }
            let diff = a[q][q] - a[p][p];
            let t = if a[p][q].abs() < 1e-30 {
                0.0
            } else {
                let phi = diff / (2.0 * a[p][q]);
                let sign = if phi >= 0.0 { 1.0 } else { -1.0 };
                sign / (phi.abs() + (1.0 + phi * phi).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;

            let app = a[p][p];
            let aqq = a[q][q];
            let apq = a[p][q];
            a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
            a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
            a[p][q] = 0.0;
            a[q][p] = 0.0;

            for r in 0..3 {
                if r != p && r != q {
                    let arp = a[r][p];
                    let arq = a[r][q];
                    a[r][p] = c * arp - s * arq;
                    a[p][r] = a[r][p];
                    a[r][q] = s * arp + c * arq;
                    a[q][r] = a[r][q];
                }
            }
            for row in &mut v {
                let vrp = row[p];
                let vrq = row[q];
                row[p] = c * vrp - s * vrq;
                row[q] = s * vrp + c * vrq;
            }
        }
        let mut pairs = [
            (a[0][0], Vec3::new(v[0][0], v[1][0], v[2][0]).normalize()),
            (a[1][1], Vec3::new(v[0][1], v[1][1], v[2][1]).normalize()),
            (a[2][2], Vec3::new(v[0][2], v[1][2], v[2][2]).normalize()),
        ];
        pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
        (
            [pairs[0].0, pairs[1].0, pairs[2].0],
            [pairs[0].1, pairs[1].1, pairs[2].1],
        )
    }
}

/// 4x4 row-major matrix for affine & projective transformations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat4 {
    pub m: [[f64; 4]; 4],
}

impl Default for Mat4 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Mat4 {
    pub const IDENTITY: Self = Self {
        m: [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    };

    #[inline]
    pub const fn new(m: [[f64; 4]; 4]) -> Self {
        Self { m }
    }

    pub fn mul_mat(self, b: Self) -> Self {
        let mut r = [[0.0; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                r[i][j] = self.m[i][0] * b.m[0][j]
                    + self.m[i][1] * b.m[1][j]
                    + self.m[i][2] * b.m[2][j]
                    + self.m[i][3] * b.m[3][j];
            }
        }
        Self { m: r }
    }

    #[inline]
    pub fn mul_vec4(self, v: Vec4) -> Vec4 {
        Vec4::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z + self.m[0][3] * v.w,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z + self.m[1][3] * v.w,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z + self.m[2][3] * v.w,
            self.m[3][0] * v.x + self.m[3][1] * v.y + self.m[3][2] * v.z + self.m[3][3] * v.w,
        )
    }

    #[inline]
    pub fn mul_point(self, p: Vec3) -> Vec3 {
        Vec3::new(
            self.m[0][0] * p.x + self.m[0][1] * p.y + self.m[0][2] * p.z + self.m[0][3],
            self.m[1][0] * p.x + self.m[1][1] * p.y + self.m[1][2] * p.z + self.m[1][3],
            self.m[2][0] * p.x + self.m[2][1] * p.y + self.m[2][2] * p.z + self.m[2][3],
        )
    }

    #[inline]
    pub fn mul_vector(self, v: Vec3) -> Vec3 {
        Vec3::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z,
        )
    }

    pub fn upper_3x3(self) -> Mat3 {
        Mat3::new([
            [self.m[0][0], self.m[0][1], self.m[0][2]],
            [self.m[1][0], self.m[1][1], self.m[1][2]],
            [self.m[2][0], self.m[2][1], self.m[2][2]],
        ])
    }

    /// Invert an affine 4x4 matrix (last row `[0, 0, 0, 1]`).
    pub fn inverse_affine(self) -> Option<Self> {
        let lin_inv = self.upper_3x3().inverse()?;
        let t = Vec3::new(self.m[0][3], self.m[1][3], self.m[2][3]);
        let nt = -lin_inv.mul_vec(t);
        Some(Self::new([
            [lin_inv.m[0][0], lin_inv.m[0][1], lin_inv.m[0][2], nt.x],
            [lin_inv.m[1][0], lin_inv.m[1][1], lin_inv.m[1][2], nt.y],
            [lin_inv.m[2][0], lin_inv.m[2][1], lin_inv.m[2][2], nt.z],
            [0.0, 0.0, 0.0, 1.0],
        ]))
    }
}
