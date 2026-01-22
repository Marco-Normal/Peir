#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use std::collections::HashMap;

use crate::particle::Particle;
use crate::vector::Vector3;
use crate::vector3;
/// Main trait that returns a force that acts over a `particle` in a interval `dt` in which may or may not
/// have `others` influence it.
pub trait ParticleForceGenerator {
    fn update_force(
        &self,
        particle: &Particle,
        others: &HashMap<usize, Particle>,
        dt: f64,
    ) -> Vector3<f64>;
}
/// Structs that holds a `force` that acts over a `particle`
pub struct ParticleForceRegistration {
    pub(crate) particle: usize,
    pub(crate) force: Box<dyn ParticleForceGenerator>,
}

impl ParticleForceRegistration {
    #[must_use]
    pub fn new(particle: usize, force: Box<dyn ParticleForceGenerator>) -> Self {
        Self { particle, force }
    }
}

/// Structs that holds all the forces that are acting over the particles.
#[derive(Default)]
pub struct ParticleForceRegistry {
    pub(crate) registry: HashMap<usize, ParticleForceRegistration>,
    pub(crate) index: usize,
}

impl ParticleForceRegistry {
    /// Creates a new empty Registry
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    /// Push a force into to the registry.
    /// Returns the index of that force
    pub fn push_force(&mut self, force: ParticleForceRegistration) -> usize {
        let id = self.index;
        self.registry.insert(self.index, force);
        self.index += 1;
        id
    }
    /// Remove a force at the `index`.
    pub fn pop_force(&mut self, index: usize) -> Option<ParticleForceRegistration> {
        self.registry.remove(&index)
    }
    /// Clear all the forces
    pub fn clear_forces(&mut self) {
        self.registry.clear();
    }

    #[must_use]
    pub fn get_force(&self, index: usize) -> Option<&ParticleForceRegistration> {
        self.registry.get(&index)
    }
    #[must_use]
    pub fn get_force_mut(&mut self, index: usize) -> Option<&mut ParticleForceRegistration> {
        self.registry.get_mut(&index)
    }
}

// impl std::ops::DerefMut for ParticleForceRegestry {
//     fn deref_mut(&mut self) -> &mut Self::Target {
//         &mut self.registry
//     }
// }

// impl std::ops::Deref for ParticleForceRegestry {
//     type Target = Vec<ParticleForceRegistration>;
//     fn deref(&self) -> &Self::Target {
//         &self.registry
//     }
// }

/// Implements Gravity, with `direction`. Defaults to earth gravity pulling in the negative `y`.
pub struct Gravity {
    direction: Vector3<f64>,
}

impl Gravity {
    pub fn new(direction: Vector3<f64>) -> Self {
        Self { direction }
    }
}

impl Default for Gravity {
    fn default() -> Self {
        Self {
            direction: crate::vector3![0.0, -9.81, 0.0],
        }
    }
}

impl ParticleForceGenerator for Gravity {
    fn update_force(
        &self,
        particle: &Particle,
        _others: &HashMap<usize, Particle>,
        _delta_t: f64,
    ) -> Vector3<f64> {
        if !particle.has_finite_mass() {
            return vector3![0.0, 0.0, 0.0];
        }
        self.direction * particle.mass
    }
}

pub struct ParticleDrag {
    k1: f64,
    k2: f64,
}

impl ParticleDrag {
    #[must_use]
    pub fn new(k1: f64, k2: f64) -> Self {
        Self { k1, k2 }
    }
}

impl ParticleForceGenerator for ParticleDrag {
    fn update_force(
        &self,
        particle: &Particle,
        _others: &HashMap<usize, Particle>,
        _delta_t: f64,
    ) -> Vector3<f64> {
        let mut force = particle.velocity;
        let drag_coeff = force.magnitude();
        let drag_coeff = self.k1 * drag_coeff + f64::powi(drag_coeff, 2) * self.k2;
        force.normalize_inp();
        force *= -drag_coeff;
        force
    }
}

pub struct ParticleSpring {
    other: usize,
    spring_constant: f64,
    rest_lenght: f64,
}

impl ParticleSpring {
    #[must_use]
    pub fn new(other: usize, spring_constant: f64, rest_lenght: f64) -> Self {
        Self {
            other,
            spring_constant,
            rest_lenght,
        }
    }
}

impl ParticleForceGenerator for ParticleSpring {
    fn update_force(
        &self,
        particle: &Particle,
        others: &HashMap<usize, Particle>,
        _delta_t: f64,
    ) -> Vector3<f64> {
        if let Some(other_particle) = others.get(&self.other) {
            let mut force = particle.position;
            force -= other_particle.position;
            let magnitude = force.magnitude();
            let magnitude = (magnitude - self.rest_lenght) * self.spring_constant;
            force.normalize_inp();
            force *= -magnitude;
            force
        } else {
            Vector3::default()
        }
    }
}

pub struct ParticleAnchoredSpring {
    anchor: Vector3<f64>,
    spring_constant: f64,
    rest_lenght: f64,
}

impl ParticleAnchoredSpring {
    #[must_use]
    pub fn new(anchor: Vector3<f64>, spring_constant: f64, rest_lenght: f64) -> Self {
        Self {
            anchor,
            spring_constant,
            rest_lenght,
        }
    }
    #[must_use]
    pub fn set_anchor(self, anchor: Vector3<f64>) -> Self {
        Self { anchor, ..self }
    }
    pub fn set_anchor_inp(&mut self, anchor: Vector3<f64>) {
        self.anchor = anchor;
    }
}

impl ParticleForceGenerator for ParticleAnchoredSpring {
    fn update_force(
        &self,
        particle: &Particle,
        _others: &HashMap<usize, Particle>,
        _delta_t: f64,
    ) -> Vector3<f64> {
        let mut force = particle.position;
        force -= self.anchor;
        let magnitude = force.magnitude();
        let magnitude = (magnitude - self.rest_lenght) * self.spring_constant;
        force.normalize_inp();
        force *= -magnitude;
        force
    }
}

pub struct ParticleBungee {
    other: usize,
    spring_constant: f64,
    rest_lenght: f64,
}

impl ParticleBungee {
    #[must_use]
    pub fn new(other: usize, spring_constant: f64, rest_lenght: f64) -> Self {
        Self {
            other,
            spring_constant,
            rest_lenght,
        }
    }
}

impl ParticleForceGenerator for ParticleBungee {
    fn update_force(
        &self,
        particle: &Particle,
        others: &HashMap<usize, Particle>,
        _delta_t: f64,
    ) -> Vector3<f64> {
        if let Some(other_particle) = others.get(&self.other) {
            let mut force = particle.position;
            force -= other_particle.position;
            let magnitude = force.magnitude();
            if magnitude <= self.rest_lenght {
                return Vector3::default();
            }
            let magnitude = self.spring_constant * (self.rest_lenght - magnitude);
            force.normalize_inp();
            force *= -magnitude;
            force
        } else {
            Vector3::default()
        }
    }
}

pub struct ParticleBuoyancy {
    max_depth: f64,
    volume: f64,
    water_height: f64,
    density: f64,
}

impl ParticleBuoyancy {
    #[must_use]
    pub fn new(max_depth: f64, volume: f64, water_height: f64, density: f64) -> Self {
        Self {
            max_depth,
            volume,
            water_height,
            density,
        }
    }
}

impl ParticleForceGenerator for ParticleBuoyancy {
    fn update_force(
        &self,
        particle: &Particle,
        _others: &HashMap<usize, Particle>,
        _delta_t: f64,
    ) -> Vector3<f64> {
        let depth = particle.position.y;
        if depth >= self.water_height + self.max_depth {
            return Vector3::new(0.0, 0.0, 0.0);
        }
        let mut force = vector3![0.0, 0.0, 0.0];
        if depth <= self.water_height - self.max_depth {
            force.y = self.density * self.volume;
        } else {
            force.y = self.density * self.volume * (depth - self.max_depth - self.water_height)
                / (2.0 * self.max_depth);
        }
        force
    }
}

pub struct MouseInteraction {
    point: Vector3<f64>,
    strength: f64,
    radius: f64,
}

impl MouseInteraction {
    #[must_use]
    pub fn new(point: Vector3<f64>, strength: f64, radius: f64) -> Self {
        Self {
            point,
            strength,
            radius,
        }
    }
}

impl ParticleForceGenerator for MouseInteraction {
    fn update_force(
        &self,
        particle: &Particle,
        _others: &HashMap<usize, Particle>,
        _delta_t: f64,
    ) -> Vector3<f64> {
        let mut diff = self.point - particle.position;
        let dist_sq = diff.squared_magnitude();

        if dist_sq < self.radius * self.radius && dist_sq > f64::EPSILON {
            let dist = dist_sq.sqrt();
            diff.normalize_inp();
            // Linear falloff
            diff *= self.strength * (1.0 - dist / self.radius);
            diff
        } else {
            Vector3::default()
        }
    }
}
