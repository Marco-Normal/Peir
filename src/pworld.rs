use std::collections::HashMap;

use crate::particle::Particle;
use crate::pcolision::{ParticleContact, ParticleContactResolver, Resolution};
use crate::pcontact::ParticleContactGenerator;
use crate::pfg::{ParticleForceGenerator, ParticleForceRegistration, ParticleForceRegistry};

pub struct ParticleWorld {
    pub particles: HashMap<usize, Particle>,
    pub index: usize,
    pub registry: ParticleForceRegistry,
    pub resolver: ParticleContactResolver,
    pub contact_generators: Vec<Box<dyn ParticleContactGenerator>>,
    pub contacts: Vec<ParticleContact>,
    pub max_contact: usize,
}

impl ParticleWorld {
    #[must_use]
    pub fn new(max_contact: usize, iterations: usize) -> Self {
        Self {
            particles: HashMap::new(),
            index: 0,
            registry: ParticleForceRegistry::new(),
            resolver: ParticleContactResolver::new(iterations),
            contact_generators: Vec::new(),
            contacts: Vec::with_capacity(max_contact),
            max_contact,
        }
    }
    pub fn push_particle(&mut self, particle: Particle) -> usize {
        self.particles.insert(self.index, particle);
        let id = self.index;
        self.index += 1;
        id
    }
    pub fn push_force(&mut self, particle_id: usize, force: Box<dyn ParticleForceGenerator>) {
        self.registry.push_force(ParticleForceRegistration {
            particle: particle_id,
            force,
        });
    }

    #[must_use]
    pub fn get_particle(&self, index: usize) -> Option<&Particle> {
        self.particles.get(&index)
    }
    pub fn start_frame(&mut self) {
        self.contacts.clear();
    }

    pub fn pop_particle(&mut self, index: usize) -> Option<Particle> {
        if self.particles.contains_key(&index) {
            return self.particles.remove(&index);
        }
        None
    }

    /// Clear all the particles in the registry.
    /// Note that it also clears the contacts, because it doesn't make
    /// sense to have contacts in a particles that don't exists anymore.
    pub fn clear_particles(&mut self) {
        self.particles.clear();
        self.contacts.clear();
    }

    pub fn resolve_particles(&mut self, resolution: Resolution) {
        if let Some(particle) = self.particles.get_mut(&resolution.index_particle_a) {
            particle.position += resolution.p_particle_a;
            particle.velocity += resolution.v_particle_a
        }
        let Some(index_particle_b) = resolution.index_particle_b else {
            return;
        };
        if let Some(particle) = self.particles.get_mut(&index_particle_b) {
            particle.position += resolution
                .p_particle_b
                .expect("Must exist since particle b exists");

            particle.velocity += resolution
                .v_particle_b
                .expect("Must exist since particle b exists");
        }
    }

    pub fn update_forces(&mut self, delta_t: f64) {
        let forces = self
            .registry
            .registry
            .iter()
            .map(|reg| {
                (
                    reg.force.update_force(
                        &self.particles[&reg.particle],
                        self.particles.values().collect::<Vec<_>>().as_slice(),
                        delta_t,
                    ),
                    reg.particle,
                )
            })
            .collect::<Vec<_>>();
        #[allow(clippy::missing_panics_doc)]
        for (f, idx) in &forces {
            self.particles
                .get_mut(idx)
                .expect("Index must exist")
                .add_force(f);
        }
    }

    pub fn run(&mut self, dt: f64) {
        self.update_forces(dt);
        for particle in self.particles.values_mut() {
            particle.integrate(dt);
        }
        let particles = self.particles.iter_mut().collect::<Vec<_>>();
        for generator in &self.contact_generators {
            if self.contacts.len() >= self.max_contact {
                break;
            }
            let mut contacts =
                generator.add_contact(particles.as_slice(), self.max_contact - self.contacts.len());
            self.contacts.append(&mut contacts);
        }
        if !self.contacts.is_empty() {
            self.contacts.sort_unstable_by(|a, b| b.cmp(a));
            let resolutions = self.resolver.resolve(&self.contacts, dt);
            for resolution in resolutions {
                self.resolve_particles(resolution);
            }
        }
    }
}
