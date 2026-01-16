#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use crate::particle::Particle;
use crate::vector::Vector3;
use crate::vector3;
pub trait ParticleForceGenerator {
    fn update_force(&self, particle: &Particle, others: &[&Particle], delta_t: f64)
    -> Vector3<f64>;
}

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

#[derive(Default)]
pub struct ParticleForceRegistry {
    pub registry: Vec<ParticleForceRegistration>,
}

impl ParticleForceRegistry {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub fn push_force(&mut self, force: ParticleForceRegistration) {
        self.registry.push(force);
    }
    pub fn pop_force(&mut self, index: usize) -> Option<ParticleForceRegistration> {
        if index < self.registry.len() {
            return Some(self.registry.remove(index));
        }
        None
    }

    pub fn clear_forces(&mut self) {
        self.registry.clear();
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

pub struct Gravity {
    direction: Vector3<f64>,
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
        _others: &[&Particle],
        _delta_t: f64,
    ) -> Vector3<f64> {
        if !particle.has_finite_mass() {
            return Vector3::default();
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
        _others: &[&Particle],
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
        others: &[&Particle],
        _delta_t: f64,
    ) -> Vector3<f64> {
        let mut force = particle.position;
        force -= others[self.other].position;
        let magnitude = force.magnitude();
        let magnitude = (magnitude - self.rest_lenght) * self.spring_constant;
        force.normalize_inp();
        force *= -magnitude;
        force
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
        _others: &[&Particle],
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
        others: &[&Particle],
        _delta_t: f64,
    ) -> Vector3<f64> {
        let mut force = particle.position;
        force -= others[self.other].position;
        let magnitude = force.magnitude();
        if magnitude <= self.rest_lenght {
            return Vector3::default();
        }
        let magnitude = self.spring_constant * (self.rest_lenght - magnitude);
        force.normalize_inp();
        force *= -magnitude;
        force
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
        _others: &[&Particle],
        _delta_t: f64,
    ) -> Vector3<f64> {
        let depth = particle.position.y;
        if depth >= self.water_height + self.max_depth {
            return Vector3::default();
        }
        let mut force = vector3![0.0, 0.0, 0.0];
        if depth <= self.water_height - self.max_depth {
            force.y = self.density * self.volume;
        } else {
            force.y = self.density * self.volume * (depth - self.max_depth - self.water_height)
                / 2.0
                * self.max_depth;
        }
        force
    }
}
