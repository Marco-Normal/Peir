use std::collections::HashMap;

use raylib::prelude::RaylibDrawHandle;

use crate::particle::Particle;
use crate::pcolision::{ParticleContact, ParticleContactResolver};
use crate::pcontact::ParticleContactGenerator;
use crate::pfg::{ParticleForceGenerator, ParticleForceRegistration, ParticleForceRegistry};

/// Principal struct that handles the simulation of many particles.
/// It stores the particles indexed by their creation.
/// It has all the forces that are acting on particles.
/// It has a contact resolver that resolves particles colision with each other or
/// with scenary.
/// It has generators of contacts, like ground, and particle colision.
pub struct ParticleWorld {
    pub particles: HashMap<usize, Particle>,
    particle_index: usize,
    pub force_registry: ParticleForceRegistry,
    pub resolver: ParticleContactResolver,
    pub contact_generators: HashMap<usize, Box<dyn ParticleContactGenerator>>,
    contact_index: usize,
    pub contacts: Vec<ParticleContact>,
    pub max_contact: usize,
    pub global_forces: Vec<Box<dyn ParticleForceGenerator>>,
}

impl ParticleWorld {
    #[must_use]
    pub fn new(max_contact: usize, iterations: usize) -> Self {
        Self {
            particles: HashMap::new(),
            particle_index: 0,
            force_registry: ParticleForceRegistry::new(),
            resolver: ParticleContactResolver::new(iterations),
            contact_generators: HashMap::new(),
            contact_index: 0,
            contacts: Vec::with_capacity(max_contact),
            max_contact,
            global_forces: Vec::new(),
        }
    }
    /// Push a particle in to the world. Returns the index of the particle so
    /// that forces can be applied on then.
    pub fn push_particle(&mut self, particle: Particle) -> usize {
        self.particles.insert(self.particle_index, particle);
        let id = self.particle_index;
        self.particle_index += 1;
        id
    }
    /// Push a `force` that will be applied to a particle that is in id `particle_id`.
    /// The force will be applied only to that particle.
    #[must_use]
    pub fn push_force(
        &mut self,
        particle_id: usize,
        force: Box<dyn ParticleForceGenerator>,
    ) -> usize {
        self.force_registry.push_force(ParticleForceRegistration {
            particle: particle_id,
            force,
        })
    }
    pub fn pop_force(&mut self, index: usize) -> Option<ParticleForceRegistration> {
        self.force_registry.pop_force(index)
    }
    #[must_use]
    pub fn get_force(&self, index: usize) -> Option<&ParticleForceRegistration> {
        self.force_registry.get_force(index)
    }

    #[must_use]
    pub fn get_force_mut(&mut self, index: usize) -> Option<&mut ParticleForceRegistration> {
        self.force_registry.get_force_mut(index)
    }

    /// Given a `index` returns the reference Particle associated to that index, if it exists
    #[must_use]
    pub fn get_particle(&self, index: usize) -> Option<&Particle> {
        self.particles.get(&index)
    }
    /// Clear all the contacts from the previous frames. That is needed because of the
    /// max number of iterations that could lead to a excess of unresolved contacts.
    pub fn start_frame(&mut self) {
        self.contacts.clear();
    }
    /// Given a `index`, remove the particle associated to that index, if it exists.
    /// <div class="warning">
    /// That index will never be used again, so it "wastes" a bit o memory.
    /// </div>
    pub fn pop_particle(&mut self, index: usize) -> Option<Particle> {
        if self.particles.contains_key(&index) {
            return self.particles.remove(&index);
        }
        None
    }

    /// Clear all the particles in the registry.
    /// <div class="note">
    /// Note that it also clears the contacts, because it doesn't make
    /// sense to have contacts in a particles that don't exists anymore.
    /// </div>
    pub fn clear_particles(&mut self) {
        self.particles.clear();
        self.contacts.clear();
    }
    /// Updates the forces that are applied at each particle. Since each force
    /// registration contains the index that say in which particle it is acting
    /// on, we just gather up that forces and apply it.
    fn update_forces(&mut self, dt: f64) {
        let forces = self
            .force_registry
            .registry
            .values()
            .filter_map(|reg| {
                if let Some(p) = self.particles.get(&reg.particle) {
                    Some((reg.force.update_force(p, &self.particles, dt), reg.particle))
                } else {
                    None
                }
            })
            .collect::<Vec<_>>();
        #[allow(clippy::missing_panics_doc)]
        for (f, idx) in &forces {
            self.particles
                .get_mut(idx)
                .expect("Index must exist")
                .add_force(f);
        }

        let global_forces = self
            .particles
            .iter()
            .flat_map(|(id, p)| {
                self.global_forces
                    .iter()
                    .map(|f| (*id, f.update_force(p, &self.particles, dt)))
            })
            .collect::<Vec<_>>();

        for (id, force) in global_forces {
            if let Some(p) = self.particles.get_mut(&id) {
                p.add_force(&force);
            }
        }
    }

    pub fn push_global_force(&mut self, force: Box<dyn ParticleForceGenerator>) {
        self.global_forces.push(force);
    }

    pub fn clear_global_forces(&mut self) {
        self.global_forces.clear();
    }
    /// Main function that runs a frame of our physics. It has the function of:
    /// 1) Update the forces acting on each particle
    /// 2) Integrate the particle
    /// 3) For each contact generator, generate all the contacts on that frame, up to `self.max_contact`
    /// 4) Resolve each contact, if there are any.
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
            let mut contacts = generator
                .1
                .add_contact(particles.as_slice(), self.max_contact - self.contacts.len());
            self.contacts.append(&mut contacts);
        }
        if !self.contacts.is_empty() {
            self.contacts
                .sort_unstable_by(|a, b| b.penetration.total_cmp(&a.penetration));
            self.resolver
                .resolve(&self.contacts, &mut self.particles, dt);
        }
    }
    pub fn push_contact(&mut self, contact_generator: Box<dyn ParticleContactGenerator>) -> usize {
        let id = self.contact_index;
        self.contact_generators
            .insert(self.contact_index, contact_generator);
        self.contact_index += 1;
        id
    }
    pub fn pop_contact(&mut self, index: usize) -> Option<Box<dyn ParticleContactGenerator>> {
        self.contact_generators.remove(&index)
    }

    pub fn get_contact(&mut self, index: usize) -> Option<&dyn ParticleContactGenerator> {
        self.contact_generators.get(&index).map(|v| &**v)
    }

    pub fn get_contact_mut(
        &mut self,
        index: usize,
    ) -> Option<&mut Box<dyn ParticleContactGenerator>> {
        self.contact_generators.get_mut(&index)
    }
    pub fn render_particles(&self, rl_handle: &mut RaylibDrawHandle) {
        for particle in self.particles.values() {
            particle.render(rl_handle)
        }
    }
    pub fn render_contacts(&self, rl_handle: &mut RaylibDrawHandle) {
        for contact in self.contact_generators.values() {
            contact.render(rl_handle);
        }
    }
    pub fn modify(&mut self, particle_id: usize) -> ParticleModifier<'_> {
        ParticleModifier::modify(self, particle_id)
    }
}

pub struct ParticleModifier<'a> {
    world: &'a mut ParticleWorld,
    particle: usize,
    forces: Vec<ParticleForceRegistration>,
}

impl<'a> ParticleModifier<'a> {
    pub fn modify(world: &'a mut ParticleWorld, particle: usize) -> Self {
        Self {
            world,
            particle,
            forces: Vec::new(),
        }
    }
    pub fn push_force<F>(self, force: F) -> Self
    where
        F: ParticleForceGenerator + 'static,
    {
        let mut forces = self.forces;
        forces.push(ParticleForceRegistration {
            particle: self.particle,
            force: Box::new(force),
        });
        Self { forces, ..self }
    }
    pub fn apply(self) {
        for force in self.forces {
            let _ = self.world.push_force(self.particle, force.force);
        }
    }
}
