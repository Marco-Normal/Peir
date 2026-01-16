#![allow(dead_code)]
use crate::{particle::Particle, vector::Vector3};

#[derive(Clone, Copy, Debug)]
pub struct Properties {
    index: usize,
    position: Vector3<f64>,
    velocity: Vector3<f64>,
    acceleration: Vector3<f64>,
    inverse_mass: f64,
}

impl Properties {
    pub fn new(
        index: usize,
        position: Vector3<f64>,
        velocity: Vector3<f64>,
        acceleration: Vector3<f64>,
        inverse_mass: f64,
    ) -> Self {
        Self {
            index,
            position,
            velocity,
            acceleration,
            inverse_mass,
        }
    }
}

impl From<(usize, &Particle)> for Properties {
    fn from((index, value): (usize, &Particle)) -> Self {
        Self::new(
            index,
            value.position,
            value.velocity,
            value.acceleration,
            value.inverse_mass,
        )
    }
}

pub struct Resolution {
    pub p_particle_a: Vector3<f64>,
    pub v_particle_a: Vector3<f64>,
    pub index_particle_a: usize,

    pub p_particle_b: Option<Vector3<f64>>,
    pub v_particle_b: Option<Vector3<f64>>,
    pub index_particle_b: Option<usize>,
}

impl Resolution {
    pub fn new(
        p_particle_a: Vector3<f64>,
        v_particle_a: Vector3<f64>,
        index_particle_a: usize,
        p_particle_b: Option<Vector3<f64>>,
        v_particle_b: Option<Vector3<f64>>,
        index_particle_b: Option<usize>,
    ) -> Self {
        Self {
            p_particle_a,
            v_particle_a,
            index_particle_a,
            p_particle_b,
            v_particle_b,
            index_particle_b,
        }
    }
    fn new_single(
        p_particle_a: Vector3<f64>,
        v_particle_a: Vector3<f64>,
        index_particle_a: usize,
    ) -> Self {
        Self {
            p_particle_a,
            v_particle_a,
            index_particle_a,
            p_particle_b: None,
            v_particle_b: None,
            index_particle_b: None,
        }
    }
}

#[derive(Debug)]
pub struct ParticleContact {
    pub(crate) particle_a: Properties,
    pub(crate) particle_b: Option<Properties>, // If None, colision is with scenery
    pub(crate) restitution: f64,
    pub(crate) normal: Vector3<f64>,
    pub(crate) penetration: f64, // Naughty
}

impl PartialEq for ParticleContact {
    fn eq(&self, other: &Self) -> bool {
        let self_vel = match self.particle_b {
            Some(pb) => (self.particle_a.velocity - pb.position).scalar_prod(&self.normal),
            None => self.particle_a.velocity.scalar_prod(&self.normal),
        };
        let other_vel = match other.particle_b {
            Some(pb) => (other.particle_a.velocity - pb.position).scalar_prod(&other.normal),
            None => other.particle_a.velocity.scalar_prod(&other.normal),
        };
        self_vel.eq(&other_vel)
    }
}

impl PartialOrd for ParticleContact {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Eq for ParticleContact {}

impl Ord for ParticleContact {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        let self_vel = match self.particle_b {
            Some(pb) => (self.particle_a.velocity - pb.velocity).scalar_prod(&self.normal),
            None => self.particle_a.velocity.scalar_prod(&self.normal),
        };
        let other_vel = match other.particle_b {
            Some(pb) => (other.particle_a.velocity - pb.position).scalar_prod(&other.normal),
            None => other.particle_a.velocity.scalar_prod(&other.normal),
        };
        self_vel.total_cmp(&other_vel)
    }
}

impl ParticleContact {
    /// General function that will resolve colision between 2 particles.
    /// The second particle could be a scenary, for example, and as such,
    /// al the particle b properties should be None, and in return, all the
    /// return resolution will also be None.
    pub fn resolve(&self, duration: f64) -> Resolution {
        let velocities = self.resolve_velocity(duration);
        let penetrations = self.resolve_pen(duration);
        Resolution::new(
            penetrations.0,
            velocities.0,
            self.particle_a.index,
            penetrations.1,
            velocities.1,
            self.particle_b.map(|pb| pb.index),
        )
    }
    fn separating_velocity(&self) -> f64 {
        if let Some(p2) = &self.particle_b {
            return (self.particle_a.velocity - p2.velocity).scalar_prod(&self.normal);
        }
        self.particle_a.velocity.scalar_prod(&self.normal)
    }
    /// Resolve the contact velocity, between two particles having the `duration`.
    /// If the contact is between a particle and something imovable, like a scenery,
    /// then the resulting vector for particle b will be None.
    fn resolve_velocity(&self, duration: f64) -> (Vector3<f64>, Option<Vector3<f64>>) {
        // Find the velocity in the direction of the contact.
        let sep_velocity = self.separating_velocity();
        // If the separating velocity is posive, no colision needs to be resolve as the
        // particles are moving away from each other, or is stationary
        if sep_velocity > 0.0 {
            let Some(pb) = self.particle_b else {
                return (self.particle_a.velocity, None);
            };
            return (self.particle_a.velocity, Some(pb.velocity));
        }
        // Apply the coefficient of restitution.
        let mut new_sep_vel = -sep_velocity * self.restitution;
        // Check if the velocity build-up is due to acceleration only.
        let acc_cause_velocity = match self.particle_b {
            Some(pb) => self.particle_a.acceleration - pb.acceleration,
            None => self.particle_a.acceleration,
        };
        let acc_caused_sep_vel = acc_cause_velocity.scalar_prod(&self.normal) * duration;
        // If we have a closing velocity due to the acceleration build up, we
        // need to remove it from the separation velocity.
        if acc_caused_sep_vel < 0.0 {
            // Make sure that we don't remove more than what it has to give.
            new_sep_vel = (new_sep_vel + self.restitution * acc_caused_sep_vel).max(0.0);
        }
        let delta_v = new_sep_vel - sep_velocity;
        // Apply the change in velocity proportional to the inverse mass. So if
        // a object has a greater mass, thus a lower inverse mass, it has less
        // of a change.
        let total_inv_mass = match self.particle_b {
            Some(pb) => self.particle_a.inverse_mass + pb.inverse_mass,
            None => self.particle_a.inverse_mass,
        };
        // If all particles have infinite mass, impulse has no effect
        if total_inv_mass <= 0.0 {
            let Some(pb) = self.particle_b else {
                return (self.particle_a.velocity, None);
            };
            return (self.particle_a.velocity, Some(pb.velocity));
        }
        let impulse = delta_v / total_inv_mass;
        let impulse_per_mass = self.normal * impulse;
        let va_impulse = impulse_per_mass * self.particle_a.inverse_mass;
        let vb_impulse = self
            .particle_b
            .map(|pb| -impulse_per_mass * pb.inverse_mass);
        (va_impulse, vb_impulse)
    }
    /// Resolve the interpenetration resulted for the contact of two particles.
    /// The second particle could be a scenery, or something imovable, indicated by
    /// the `None` value in `&self`
    fn resolve_pen(&self, _duration: f64) -> (Vector3<f64>, Option<Vector3<f64>>) {
        // If no penetration, just leave.
        if self.penetration <= 0.0 {
            if let Some(pb) = self.particle_b {
                return (self.particle_a.position, Some(pb.position));
            }
            return (self.particle_a.position, None);
        }
        // The movement is dependent in the total inverse mass.
        let total_inv_mass = match self.particle_b {
            Some(pb) => self.particle_a.inverse_mass + pb.inverse_mass,
            None => self.particle_a.inverse_mass,
        };
        // If all particles have infinite mass, we exit
        if total_inv_mass <= 0.0 {
            if let Some(pb) = self.particle_b {
                return (self.particle_a.position, Some(pb.position));
            }
            return (self.particle_a.position, None);
        }
        // Amount of penetration resolution by uniti of inverse mass
        let move_per_inv_mass = self.normal * (self.penetration / total_inv_mass);
        // Aplly resolution
        let pa_bump_pos = move_per_inv_mass * self.particle_a.inverse_mass;
        let pb_bump_pos = self
            .particle_b
            .map(|pb| -move_per_inv_mass * pb.inverse_mass);
        (pa_bump_pos, pb_bump_pos)
    }
}

pub struct ParticleContactResolver {
    iterations: usize,
}

impl ParticleContactResolver {
    pub fn new(iterations: usize) -> Self {
        Self { iterations }
    }
    pub fn set_iterations(&mut self, iterations: usize) {
        self.iterations = iterations;
    }
    pub fn resolve(&self, contacts: &[ParticleContact], duration: f64) -> Vec<Resolution> {
        // Assumes that is already sorted by min value
        let min_sep_velocities = contacts.iter().take(self.iterations).collect::<Vec<_>>();
        min_sep_velocities
            .iter()
            .map(|v| v.resolve(duration))
            .collect::<Vec<_>>()
        // (0..self.iterations)
        //     .map(|_| {
        //         let min_sep_vel = contacts.iter().min().expect("Must have 1 colision");
        //         min_sep_vel.resolve(duration)
        //     })
        //     .collect::<Vec<_>>();
    }
}
