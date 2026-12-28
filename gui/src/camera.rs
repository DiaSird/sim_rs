//! Camera that orbits a target, with z up.

use glam::{Mat4, Vec2, Vec3};

const FOV_Y: f32 = 0.6;
const MAX_PITCH: f32 = 1.55;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrbitCamera {
    pub target: Vec3,
    pub distance: f32,
    pub yaw: f32,
    pub pitch: f32,
    /// Nearest and farthest visible distance as multiples of the distance to the target.
    pub depth: [f32; 2],
}

impl OrbitCamera {
    /// Views the whole box from ahead, above and to the right, as close as possible.
    pub fn frame(min: Vec3, max: Vec3) -> Self {
        Self::frame_from(min, max, [2.5, 0.45], 1.0)
    }

    /// Views the whole box from the given yaw and pitch, for a picture of the given aspect.
    pub fn frame_from(min: Vec3, max: Vec3, [yaw, pitch]: [f32; 2], aspect: f32) -> Self {
        let mut camera = Self {
            target: (min + max) / 2.0,
            distance: 1.0,
            yaw,
            pitch,
            depth: [0.01, 400.0],
        };
        let (right, up) = camera.screen_axes();
        let outward = camera.outward();
        let tan = (FOV_Y / 2.0).tan();
        let half = (max - min) / 2.0;
        camera.distance = (0..8)
            .map(|i| {
                let sign = |bit: usize| if i >> bit & 1 == 0 { -1.0 } else { 1.0 };
                let corner = half * Vec3::new(sign(0), sign(1), sign(2));
                let wide = corner.dot(right).abs() / aspect.max(1.0);
                let across = wide.max(corner.dot(up).abs());
                corner.dot(outward) + 1.05 * across / tan
            })
            .fold(0.0, f32::max);
        camera
    }

    /// Unit vectors pointing right and up on the screen.
    fn screen_axes(&self) -> (Vec3, Vec3) {
        let forward = -self.outward();
        let right = forward.cross(Vec3::Z).normalize_or_zero();
        (right, right.cross(forward))
    }

    /// Unit vector from the target to the eye.
    fn outward(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        Vec3::new(cy * cp, sy * cp, sp)
    }

    pub fn eye(&self) -> Vec3 {
        self.target + self.outward() * self.distance
    }

    /// Direction from the eye through a point of the view given in clip coordinates.
    pub fn ray(&self, view_proj: Mat4, at: Vec2) -> Vec3 {
        let far = view_proj.inverse().project_point3(at.extend(0.9));
        (far - self.eye()).normalize_or_zero()
    }

    /// Rotates by a pointer movement in points.
    pub fn orbit(&mut self, delta: Vec2) {
        self.yaw = delta
            .x
            .mul_add(-0.008, self.yaw)
            .rem_euclid(std::f32::consts::TAU);
        self.pitch = delta
            .y
            .mul_add(0.008, self.pitch)
            .clamp(-MAX_PITCH, MAX_PITCH);
    }

    /// Moves the target by a pointer movement given as a fraction of the view height.
    pub fn pan(&mut self, delta: Vec2) {
        let (right, up) = self.screen_axes();
        let scale = 2.0 * self.distance * (FOV_Y / 2.0).tan();
        self.target += (up * delta.y - right * delta.x) * scale;
    }

    pub fn zoom(&mut self, factor: f32) {
        self.distance = (self.distance / factor).clamp(0.5, 2000.0);
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        // A narrow view needs a wider vertical angle to keep the width in sight.
        let fov = 2.0 * ((FOV_Y / 2.0).tan() / aspect.clamp(0.05, 1.0)).atan();
        Mat4::perspective_rh(
            fov,
            aspect.max(0.05),
            self.distance * self.depth[0],
            self.distance * self.depth[1],
        ) * Mat4::look_at_rh(self.eye(), self.target, Vec3::Z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MIN: Vec3 = Vec3::new(0.0, -17.0, -3.0);
    const MAX: Vec3 = Vec3::new(39.0, 17.0, 9.0);

    #[test]
    fn framed_model_is_inside_view() {
        let camera = OrbitCamera::frame(MIN, MAX);
        for aspect in [0.5, 1.0, 2.5] {
            for i in 0..8 {
                let pick = |bit: usize, lo: f32, hi: f32| if i >> bit & 1 == 0 { lo } else { hi };
                let corner = Vec3::new(
                    pick(0, MIN.x, MAX.x),
                    pick(1, MIN.y, MAX.y),
                    pick(2, MIN.z, MAX.z),
                );
                let p = camera.view_proj(aspect).project_point3(corner);
                assert!(
                    p.x.abs() <= 1.0 && p.y.abs() <= 1.0 && (0.0..=1.0).contains(&p.z),
                    "{aspect} {p}"
                );
            }
        }
    }

    #[test]
    fn pitch_is_clamped() {
        let mut camera = OrbitCamera::frame(MIN, MAX);
        for dy in [1e6, -1e6] {
            camera.orbit(Vec2::new(12_345.0, dy));
            assert!(camera.view_proj(1.0).is_finite());
            assert!(camera.pitch.abs() <= MAX_PITCH);
        }
    }

    #[test]
    fn panning_follows_the_pointer() {
        let mut camera = OrbitCamera::frame(MIN, MAX);
        let before = camera.view_proj(1.0).project_point3(camera.target);
        let point = camera.target;
        camera.pan(Vec2::new(0.1, 0.0));
        let after = camera.view_proj(1.0).project_point3(point);
        assert!((after.x - before.x - 0.2).abs() < 1e-3, "{before} {after}");
    }

    #[test]
    fn ray_through_the_center_hits_the_target() {
        let camera = OrbitCamera::frame(MIN, MAX);
        let ray = camera.ray(camera.view_proj(1.5), Vec2::ZERO);
        let to_target = (camera.target - camera.eye()).normalize();
        assert!(ray.dot(to_target) > 0.99999, "{ray} {to_target}");
    }
}
