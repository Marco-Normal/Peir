#![allow(dead_code)]
use std::collections::HashMap;

use crate::{particle::Particle, vector::Vector3};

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
    pub(crate) particle_a: usize,
    pub(crate) particle_b: Option<usize>, // If None, colision is with scenery
    pub(crate) restitution: f64,
    pub(crate) normal: Vector3<f64>,
    pub(crate) penetration: f64, // Naughty
}

// impl PartialEq for ParticleContact {
//     fn eq(&self, other: &Self) -> bool {
//         let self_vel = match self.particle_b {
//             Some(pb) => (self.particle_a.velocity - pb.position).scalar_prod(&self.normal),
//             None => self.particle_a.velocity.scalar_prod(&self.normal),
//         };
//         let other_vel = match other.particle_b {
//             Some(pb) => (other.particle_a.velocity - pb.position).scalar_prod(&other.normal),
//             None => other.particle_a.velocity.scalar_prod(&other.normal),
//         };
//         self_vel.eq(&other_vel)
//     }
// }

// impl PartialOrd for ParticleContact {
//     fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
//         Some(self.cmp(other))
//     }
// }

// impl Eq for ParticleContact {}

// impl Ord for ParticleContact {
//     fn cmp(&self, other: &Self) -> std::cmp::Ordering {
//         let self_vel = match self.particle_b {
//             Some(pb) => (self.particle_a.velocity - pb.velocity).scalar_prod(&self.normal),
//             None => self.particle_a.velocity.scalar_prod(&self.normal),
//         };
//         let other_vel = match other.particle_b {
//             Some(pb) => (other.particle_a.velocity - pb.position).scalar_prod(&other.normal),
//             None => other.particle_a.velocity.scalar_prod(&other.normal),
//         };
//         self_vel.total_cmp(&other_vel)
//     }
// }

/// Safely retrieves two mutable references to particles.
/// # Panics
/// Panics if you try to colide a particle with itself
/// # Unsafe
/// The Rust compile can't guarantee that `id_a` and `id_b` are distinct,
/// so it rejects the code. But we can guarantee that they are distinct,
/// because the colision is always between tow distinct objects. As such
/// we can safely use this function.
fn get_pair_mut(
    particles: &mut HashMap<usize, Particle>,
    id_a: usize,
    id_b: Option<usize>,
) -> (&mut Particle, Option<&mut Particle>) {
    // We need unsafe here to bypass the borrow checker's inability
    // to know that id_a and id_b are distinct keys.
    unsafe {
        let p_a_ptr = particles.get_mut(&id_a).expect("Particle A missing") as *mut Particle;

        match id_b {
            Some(id_b) => {
                assert_ne!(id_a, id_b, "Cannot collide particle with itself");
                let p_b_ptr =
                    particles.get_mut(&id_b).expect("Particle B missing") as *mut Particle;
                (&mut *p_a_ptr, Some(&mut *p_b_ptr))
            }
            None => (&mut *p_a_ptr, None),
        }
    }
}

fn separating_velocity(
    particle_a: &Particle,
    particle_b: Option<&Particle>,
    normal: &Vector3<f64>,
) -> f64 {
    if let Some(p2) = particle_b {
        return (particle_a.velocity - p2.velocity).scalar_prod(normal);
    }
    particle_a.velocity.scalar_prod(normal)
}
impl ParticleContact {
    /// General function that will resolve colision between 2 particles.
    /// The second particle could be a scenary, for example, and as such,
    /// al the particle b properties should be None.
    pub fn resolve(&self, particles: &mut HashMap<usize, Particle>, duration: f64) {
        self.resolve_velocity(particles, duration);
        self.resolve_pen(particles, duration);
    }
    /// Resolve the contact velocity, between two particles having the `duration`.
    /// If the contact is between a particle and something imovable, like a scenery,
    /// then the resulting vector for particle b will be None.
    fn resolve_velocity(&self, particles: &mut HashMap<usize, Particle>, duration: f64) {
        // Find the velocity in the direction of the contact.
        let (p_a, p_b) = get_pair_mut(particles, self.particle_a, self.particle_b);
        let sep_velocity = separating_velocity(p_a, p_b.as_deref(), &self.normal);
        // If the separating velocity is posive, no colision needs to be resolve as the
        // particles are moving away from each other, or is stationary
        if sep_velocity > 0.0 {
            return;
        }
        // Apply the coefficient of restitution.
        let mut new_sep_vel = -sep_velocity * self.restitution;
        // Check if the velocity build-up is due to acceleration only.
        let acc_cause_velocity = match p_b {
            Some(ref pb) => p_a.acceleration - pb.acceleration,
            None => p_a.acceleration,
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
        let total_inv_mass = match p_b {
            Some(ref pb) => p_a.inverse_mass + pb.inverse_mass,
            None => p_a.inverse_mass,
        };
        // If all particles have infinite mass, impulse has no effect
        if total_inv_mass <= 0.0 {
            return;
        }
        let impulse = delta_v / total_inv_mass;
        let impulse_per_mass = self.normal * impulse;
        p_a.velocity += impulse_per_mass * p_a.inverse_mass;
        let Some(pb) = p_b else {
            return;
        };
        pb.velocity -= impulse_per_mass * pb.inverse_mass;
    }
    /// Resolve the interpenetration resulted for the contact of two particles.
    /// The second particle could be a scenery, or something imovable, indicated by
    /// the `None` value in `&self`
    fn resolve_pen(&self, particles: &mut HashMap<usize, Particle>, _duration: f64) {
        let (p_a, p_b) = get_pair_mut(particles, self.particle_a, self.particle_b);
        // If no penetration, just leave.
        if self.penetration <= 0.0 {
            return;
        }
        // The movement is dependent in the total inverse mass.
        let total_inv_mass = match p_b {
            Some(ref p_b) => p_a.inverse_mass + p_b.inverse_mass,
            None => p_a.inverse_mass,
        };
        // If all particles have infinite mass, we exit
        if total_inv_mass <= 0.0 {
            return;
        }
        // Amount of penetration resolution by uniti of inverse mass
        let move_per_inv_mass = self.normal * (self.penetration / total_inv_mass);
        // Aplly resolution
        p_a.position += move_per_inv_mass * p_a.inverse_mass;
        let Some(p_b) = p_b else {
            return;
        };
        p_b.position -= move_per_inv_mass * p_b.inverse_mass;
    }
}
/// Struct responsible for resolving contacts.
/// It has a maximum number of `iterations` that it uses to resolve it.
/// If more were needed, the remaining will be unresolved.
pub struct ParticleContactResolver {
    iterations: usize,
}

impl ParticleContactResolver {
    pub(crate) fn new(iterations: usize) -> Self {
        Self { iterations }
    }
    pub(crate) fn set_iterations(&mut self, iterations: usize) {
        self.iterations = iterations;
    }
    /// Main function that resolves the particles.
    /// Assumes that contacts is already sorted were the most needing contacts
    /// are the firsts one in the slice.
    pub(crate) fn resolve(
        &self,
        contacts: &[ParticleContact],
        particles: &mut HashMap<usize, Particle>,
        duration: f64,
    ) {
        // Assumes that is already sorted by min value
        let min_sep_velocities = contacts.iter().take(self.iterations).collect::<Vec<_>>();
        min_sep_velocities
            .iter()
            .for_each(|v| v.resolve(particles, duration))
        // (0..self.iterations)
        //     .map(|_| {
        //         let min_sep_vel = contacts.iter().min().expect("Must have 1 colision");
        //         min_sep_vel.resolve(duration)
        //     })
        //     .collect::<Vec<_>>();
    }
}
