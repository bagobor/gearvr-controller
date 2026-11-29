//! Triangles for the renderer, and the small amount of vector math needed to place them.

use gearvr_controller::Quat;

pub type V3 = [f32; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: V3, s: f32) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn length(a: V3) -> f32 {
    dot(a, a).sqrt()
}

/// The same direction with length 1, or `None` for a vector too short to have a direction.
pub fn normalize(a: V3) -> Option<V3> {
    let len = length(a);
    (len > 1e-6).then(|| scale(a, 1.0 / len))
}

/// Two directions at right angles to `axis` and to each other.
pub fn perpendiculars(axis: V3) -> (V3, V3) {
    let helper = if axis[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = normalize(cross(helper, axis)).unwrap_or([1.0, 0.0, 0.0]);
    (u, cross(axis, u))
}

/// A colour written the usual way (`0xRRGGBB`), converted to the linear values the GPU blends in.
pub fn rgb(hex: u32) -> [f32; 3] {
    let channel = |shift: u32| {
        let c = ((hex >> shift) & 0xff) as f32 / 255.0;
        if c <= 0.04045 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    };
    [channel(16), channel(8), channel(0)]
}

/// How a surface is coloured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Paint {
    /// Linear red, green, blue.
    pub color: [f32; 3],
    pub alpha: f32,
    /// 0 = shaded by the light, 1 = shown at full brightness whatever its direction.
    pub glow: f32,
}

impl Paint {
    /// A surface shaded by the scene's light.
    pub fn lit(color: [f32; 3]) -> Paint {
        Paint {
            color,
            alpha: 1.0,
            glow: 0.0,
        }
    }

    /// A surface that shows its colour as it is.
    pub fn glowing(color: [f32; 3]) -> Paint {
        Paint {
            color,
            alpha: 1.0,
            glow: 1.0,
        }
    }

    pub fn alpha(self, alpha: f32) -> Paint {
        Paint { alpha, ..self }
    }

    pub fn dimmed(self, factor: f32) -> Paint {
        Paint {
            color: scale(self.color, factor),
            ..self
        }
    }
}

/// One cross-section of a ribbon: its two edges, which way it faces, and its colour there.
#[derive(Clone, Copy)]
pub struct Rung {
    pub left: V3,
    pub right: V3,
    pub normal: V3,
    pub paint: Paint,
}

/// A list of triangles. Each vertex is [`Mesh::FLOATS`] numbers: position, normal, colour
/// with alpha, glow.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub data: Vec<f32>,
}

impl Mesh {
    pub const FLOATS: usize = 11;

    pub fn clear(&mut self) {
        self.data.clear();
    }

    pub fn vertex_count(&self) -> usize {
        self.data.len() / Mesh::FLOATS
    }

    pub fn extend(&mut self, other: &Mesh) {
        self.data.extend_from_slice(&other.data);
    }

    /// Adds `other` turned by `q` about the origin.
    pub fn extend_rotated(&mut self, other: &Mesh, q: Quat) {
        for vertex in other.data.as_chunks::<{ Mesh::FLOATS }>().0 {
            let position = q.rotate([vertex[0], vertex[1], vertex[2]]);
            let normal = q.rotate([vertex[3], vertex[4], vertex[5]]);
            self.data.extend_from_slice(&position);
            self.data.extend_from_slice(&normal);
            self.data.extend_from_slice(&vertex[6..]);
        }
    }

    fn vertex(&mut self, position: V3, normal: V3, paint: Paint) {
        self.data.extend_from_slice(&position);
        self.data.extend_from_slice(&normal);
        self.data.extend_from_slice(&paint.color);
        self.data.push(paint.alpha);
        self.data.push(paint.glow);
    }

    pub fn triangle(&mut self, corners: [V3; 3], normal: V3, paint: Paint) {
        for corner in corners {
            self.vertex(corner, normal, paint);
        }
    }

    /// A flat, convex polygon whose lit side faces away from `inside`.
    pub fn facet(&mut self, corners: &[V3], inside: V3, paint: Paint) {
        if corners.len() < 3 {
            return;
        }
        // The widest pair of edges gives the steadiest normal when corners nearly coincide.
        let mut normal = [0.0; 3];
        for i in 1..corners.len() - 1 {
            let n = cross(sub(corners[i], corners[0]), sub(corners[i + 1], corners[0]));
            if length(n) > length(normal) {
                normal = n;
            }
        }
        let Some(mut normal) = normalize(normal) else {
            return;
        };
        if dot(normal, sub(corners[0], inside)) < 0.0 {
            normal = scale(normal, -1.0);
        }
        for i in 1..corners.len() - 1 {
            self.triangle([corners[0], corners[i], corners[i + 1]], normal, paint);
        }
    }

    /// A filled circle facing along `normal`.
    pub fn disc(&mut self, centre: V3, normal: V3, radius: f32, segments: usize, paint: Paint) {
        let (u, v) = perpendiculars(normal);
        let rim = |i: usize| {
            let a = i as f32 / segments as f32 * std::f32::consts::TAU;
            add(
                centre,
                add(scale(u, radius * a.cos()), scale(v, radius * a.sin())),
            )
        };
        for i in 0..segments {
            self.triangle([centre, rim(i), rim(i + 1)], normal, paint);
        }
    }

    /// A flat circular band facing along `normal`.
    pub fn ring(
        &mut self,
        centre: V3,
        normal: V3,
        inner: f32,
        outer: f32,
        segments: usize,
        paint: Paint,
    ) {
        let (u, v) = perpendiculars(normal);
        let at = |i: usize, radius: f32| {
            let a = i as f32 / segments as f32 * std::f32::consts::TAU;
            add(
                centre,
                add(scale(u, radius * a.cos()), scale(v, radius * a.sin())),
            )
        };
        for i in 0..segments {
            let (a, b, c, d) = (
                at(i, inner),
                at(i, outer),
                at(i + 1, outer),
                at(i + 1, inner),
            );
            self.triangle([a, b, c], normal, paint);
            self.triangle([a, c, d], normal, paint);
        }
    }

    /// A ribbon through the given cross-sections. Colour blends smoothly from one to the next.
    pub fn ribbon(&mut self, rungs: &[Rung]) {
        for pair in rungs.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            self.vertex(a.left, a.normal, a.paint);
            self.vertex(a.right, a.normal, a.paint);
            self.vertex(b.right, b.normal, b.paint);
            self.vertex(a.left, a.normal, a.paint);
            self.vertex(b.right, b.normal, b.paint);
            self.vertex(b.left, b.normal, b.paint);
        }
    }
}

/// A 4×4 matrix stored column by column, as the GPU expects it.
pub type Mat4 = [f32; 16];

pub fn multiply(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = [0.0; 16];
    for column in 0..4 {
        for row in 0..4 {
            out[column * 4 + row] = (0..4).map(|k| a[k * 4 + row] * b[column * 4 + k]).sum();
        }
    }
    out
}

/// Perspective projection for a right-handed view space, with depth running from 0 (near) to 1 (far).
pub fn perspective(fov_y: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / (fov_y / 2.0).tan();
    let mut m = [0.0; 16];
    m[0] = f / aspect;
    m[5] = f;
    m[10] = far / (near - far);
    m[11] = -1.0;
    m[14] = near * far / (near - far);
    m
}

/// A view from `eye` toward `target`.
pub fn look_at(eye: V3, target: V3, up: V3) -> Mat4 {
    let forward = normalize(sub(target, eye)).unwrap_or([0.0, 1.0, 0.0]);
    let side = normalize(cross(forward, up)).unwrap_or([1.0, 0.0, 0.0]);
    let above = cross(side, forward);
    [
        side[0],
        above[0],
        -forward[0],
        0.0,
        side[1],
        above[1],
        -forward[1],
        0.0,
        side[2],
        above[2],
        -forward[2],
        0.0,
        -dot(side, eye),
        -dot(above, eye),
        dot(forward, eye),
        1.0,
    ]
}

/// Where a point lands on screen: x and y from -1 to 1 (y up), depth from 0 to 1.
/// `None` for points behind the viewer.
#[cfg(test)]
pub fn project(m: &Mat4, p: V3) -> Option<V3> {
    let row = |r: usize| m[r] * p[0] + m[4 + r] * p[1] + m[8 + r] * p[2] + m[12 + r];
    let w = row(3);
    (w > 1e-6).then(|| [row(0) / w, row(1) / w, row(2) / w])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colours_convert_to_linear_light() {
        assert_eq!(rgb(0x000000), [0.0, 0.0, 0.0]);
        assert_eq!(rgb(0xffffff), [1.0, 1.0, 1.0]);
        // Middle grey on screen is about a fifth of full light.
        let grey = rgb(0x808080)[0];
        assert!((grey - 0.2158).abs() < 1e-3, "{grey}");
    }

    #[test]
    fn facets_face_away_from_the_inside() {
        let corners = [
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        for order in [corners, [corners[3], corners[2], corners[1], corners[0]]] {
            let mut mesh = Mesh::default();
            mesh.facet(&order, [0.5, 0.5, 0.0], Paint::lit([1.0; 3]));
            assert_eq!(mesh.vertex_count(), 6);
            for vertex in mesh.data.as_chunks::<{ Mesh::FLOATS }>().0 {
                assert_eq!(&vertex[3..6], [0.0, 0.0, 1.0]);
            }
        }
    }

    #[test]
    fn the_view_centres_its_target_and_orders_depth() {
        let eye = [0.0, -30.0, 10.0];
        let m = multiply(
            &perspective(0.9, 1.6, 1.0, 400.0),
            &look_at(eye, [0.0, 20.0, 5.0], [0.0, 0.0, 1.0]),
        );
        let centre = project(&m, [0.0, 20.0, 5.0]).unwrap();
        assert!(
            centre[0].abs() < 1e-5 && centre[1].abs() < 1e-5,
            "{centre:?}"
        );
        // To the right and above in the world is to the right and above on screen.
        let right = project(&m, [10.0, 20.0, 5.0]).unwrap();
        let above = project(&m, [0.0, 20.0, 15.0]).unwrap();
        assert!(right[0] > 0.1 && above[1] > 0.1);
        // Nearer points get smaller depth, all within 0..1.
        let near = project(&m, [0.0, 0.0, 8.0]).unwrap();
        assert!(0.0 < near[2] && near[2] < centre[2] && centre[2] < 1.0);
        // Nothing behind the viewer is drawn.
        assert_eq!(project(&m, [0.0, -60.0, 10.0]), None);
    }

    #[test]
    fn rotating_a_mesh_turns_positions_and_normals_and_keeps_colour() {
        let mut flat = Mesh::default();
        flat.triangle(
            [[0.0, 1.0, 0.0], [1.0, 1.0, 0.0], [0.0, 2.0, 0.0]],
            [0.0, 0.0, 1.0],
            Paint::lit([0.1, 0.2, 0.3]),
        );
        // A quarter turn about x tips "forward" up and "up" backward.
        let quarter = Quat::from_axis_angle([1.0, 0.0, 0.0], std::f32::consts::FRAC_PI_2);
        let mut turned = Mesh::default();
        turned.extend_rotated(&flat, quarter);
        let first = &turned.data[..Mesh::FLOATS];
        let close = |a: &[f32], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-5);
        assert!(close(&first[0..3], [0.0, 0.0, 1.0]), "{first:?}");
        assert!(close(&first[3..6], [0.0, -1.0, 0.0]), "{first:?}");
        assert_eq!(&first[6..], [0.1, 0.2, 0.3, 1.0, 0.0]);
    }
}
