#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use raylib::{
    color::Color,
    prelude::{RaylibDraw, RaylibDrawHandle},
};

use crate::vector::Vector3;
pub const LOW_SPEED: Color = Color::new(80, 250, 123, 255);
pub const HIGH_SPEED: Color = Color::new(255, 85, 85, 255);
/// Represents a particle. Contains all the necessary fields
/// then some to apply most physics calculations needed.
/// <div class="note">
/// We waste some memory holding on to `inverse_mass` and `mass`, but
/// that is ok and warever
/// </div>
#[derive(Debug)]
pub struct Particle {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
    pub damping: f64,
    pub inverse_mass: f64,
    pub mass: f64,
    pub force_accum: Vector3<f64>,
    pub radius: f64,
    pub density: f64,
}

impl Default for Particle {
    fn default() -> Self {
        Self {
            position: Default::default(),
            velocity: Default::default(),
            acceleration: Default::default(),
            damping: 1.0,
            inverse_mass: 1.0,
            mass: 1.0,
            force_accum: Default::default(),
            radius: 1.0,
            density: 1.0 / (4.0 / 3.0 * std::f64::consts::PI * 1.0_f64.powi(3)),
        }
    }
}

impl Particle {
    /// Integrate the particle using Velocity Verlet logic.
    /// This is much more stable than Euler for springs and collisions.
    /// # Panics
    /// Panics if dt is less or equal to 0.
    pub fn integrate(&mut self, dt: f64) {
        if self.inverse_mass <= 0.0 {
            return;
        }
        assert!(dt > 0.0);
        let resulting_acceleration = self.acceleration + (self.force_accum * self.inverse_mass);
        self.position.add_scaled_vec_inp(&self.velocity, dt);
        self.position
            .add_scaled_vec_inp(&resulting_acceleration, 0.5 * dt * dt);
        self.velocity
            .add_scaled_vec_inp(&((resulting_acceleration + self.acceleration) * 0.5), dt);
        self.velocity *= self.damping;
        self.clear_accumulator();
    }
    /// Check if particle hass finite mass
    pub fn has_finite_mass(&self) -> bool {
        self.inverse_mass.is_finite()
    }
    /// Clears the forces acting in the particle
    pub fn clear_accumulator(&mut self) {
        self.force_accum = Vector3::default();
    }
    /// Add a force that acts in the particle
    pub fn add_force(&mut self, force: &Vector3<f64>) {
        self.force_accum += *force;
    }
    fn gradient_speed(&self) -> Color {
        const MAX_SPEED: f64 = 256.0;
        let speed = (self.velocity.magnitude() / MAX_SPEED).clamp(0.0, 1.0);
        Color::lerp(&LOW_SPEED, HIGH_SPEED, speed as f32)
    }
    pub fn render(&self, rl_handle: &mut RaylibDrawHandle) {
        rl_handle.draw_circle(
            self.position.x as i32,
            self.position.y as i32,
            self.radius as f32,
            self.gradient_speed(),
        );
    }
}

pub struct ParticleBuilder {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
    pub damping: f64,
    pub inverse_mass: f64,
    pub mass: f64,
    pub force_accum: Vector3<f64>,
    pub radius: f64,
    pub density: f64,
}

impl Default for ParticleBuilder {
    fn default() -> Self {
        Self {
            position: Default::default(),
            velocity: Default::default(),
            acceleration: Default::default(),
            damping: 0.5,
            inverse_mass: 1.0,
            mass: 1.0,
            force_accum: Default::default(),
            radius: 5.0,
            density: 1.0,
        }
    }
}

impl ParticleBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn position(self, position: Vector3<f64>) -> Self {
        Self { position, ..self }
    }

    pub fn velocity(self, velocity: Vector3<f64>) -> Self {
        Self { velocity, ..self }
    }

    pub fn acceleration(self, acceleration: Vector3<f64>) -> Self {
        Self {
            acceleration,
            ..self
        }
    }

    pub fn damping(self, damping: f64) -> Self {
        Self { damping, ..self }
    }

    pub fn mass(self, mass: f64) -> Self {
        assert!(mass.is_finite());
        Self {
            mass,
            inverse_mass: 1.0 / mass,
            ..self
        }
    }

    pub fn radius(self, radius: f64) -> Self {
        Self { radius, ..self }
    }

    pub fn force(self, force: Vector3<f64>) -> Self {
        Self {
            force_accum: force,
            ..self
        }
    }
    pub fn density(self, density: f64) -> Self {
        Self { density, ..self }
    }

    pub fn build(self) -> Particle {
        Particle {
            position: self.position,
            velocity: self.velocity,
            acceleration: self.acceleration,
            damping: self.damping,
            inverse_mass: self.inverse_mass,
            mass: self.mass,
            force_accum: self.force_accum,
            radius: self.radius,
            density: self.density,
        }
    }
}
