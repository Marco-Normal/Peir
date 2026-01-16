#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]

use std::collections::HashMap;

use crate::pcolision::Properties;
use crate::vector3;
use crate::{particle::Particle, pcolision::ParticleContact, vector::Vector3};

pub trait ParticleContactGenerator {
    fn add_contact(
        &self,
        particles: &[(&usize, &mut Particle)],
        limit: usize,
    ) -> Vec<ParticleContact>;
}

pub struct GroundContact {
    normal: Vector3<f64>,
    offset: f64,
    restitution: f64,
}

impl GroundContact {
    #[must_use]
    pub fn new(normal: Vector3<f64>, offset: f64, restitution: f64) -> Self {
        Self {
            normal: normal.normalize(),
            offset,
            restitution,
        }
    }
    #[must_use]
    pub fn floor(offset: f64, restitution: f64) -> Self {
        Self {
            normal: vector3![0.0, 1.0, 0.0],
            offset,
            restitution,
        }
    }
    #[must_use]
    pub fn ceilling(offset: f64, restitution: f64) -> Self {
        Self {
            normal: vector3![0.0, -1.0, 0.0],
            offset,
            restitution,
        }
    }
    #[must_use]
    pub fn r_wall(offset: f64, restitution: f64) -> Self {
        Self {
            normal: vector3![-1.0, 0.0, 0.0],
            offset,
            restitution,
        }
    }

    #[must_use]
    pub fn l_wall(offset: f64, restitution: f64) -> Self {
        Self {
            normal: vector3![1.0, 0.0, 0.0],
            offset,
            restitution,
        }
    }
}

impl ParticleContactGenerator for GroundContact {
    fn add_contact(
        &self,
        particles: &[(&usize, &mut Particle)],
        limit: usize,
    ) -> Vec<ParticleContact> {
        let mut contacts: Vec<ParticleContact> = Vec::with_capacity(limit);
        for (i, particle) in particles {
            if contacts.len() >= limit {
                return contacts;
            }
            let distance = particle.position.scalar_prod(&self.normal) - self.offset;
            if distance <= particle.radius {
                let penetration = particle.radius - distance;
                let contact_property = Properties::from((**i, &**particle));
                let contact = ParticleContact {
                    particle_a: contact_property,
                    particle_b: None,
                    restitution: self.restitution,
                    normal: self.normal,
                    penetration,
                };
                contacts.push(contact);
            }
        }
        contacts
    }
}

type GridKey = (i64, i64, i64);

pub struct SpatialHashGenerator {
    cell_size: f64,
    restitution: f64,
}

impl SpatialHashGenerator {
    #[must_use]
    pub fn new(cell_size: f64, restitution: f64) -> Self {
        Self {
            cell_size,
            restitution,
        }
    }
    #[allow(clippy::cast_possible_truncation)]
    fn get_grid(&self, position: Vector3<f64>) -> GridKey {
        (
            (position.x / self.cell_size).floor() as i64,
            (position.y / self.cell_size).floor() as i64,
            (position.z / self.cell_size).floor() as i64,
        )
    }
}

impl ParticleContactGenerator for SpatialHashGenerator {
    fn add_contact(
        &self,
        particles: &[(&usize, &mut Particle)],
        limit: usize,
    ) -> Vec<ParticleContact> {
        let mut contacts: Vec<ParticleContact> = Vec::with_capacity(limit);
        let grid = particles
            .iter()
            .map(|(i, p)| {
                let key = self.get_grid(p.position);
                (key, vec![**i])
            })
            .collect::<HashMap<GridKey, Vec<usize>>>();
        for (i, p_a) in particles {
            if contacts.len() >= limit {
                return contacts;
            }
            let center_key = self.get_grid(p_a.position);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let n_key = (center_key.0 + dx, center_key.1 + dy, center_key.2 + dz);
                        if let Some(candidates) = grid.get(&n_key) {
                            for &c in candidates {
                                if c == **i {
                                    continue;
                                }
                                let p_b = &particles[c].1;
                                let mid_line = p_a.position - p_b.position;
                                let dist_sq = mid_line.squared_magnitude();
                                let min_dist = p_a.radius * 2.0;
                                if dist_sq < min_dist.powi(2) && min_dist > 0.00001 {
                                    let dist = dist_sq.sqrt();
                                    let normal = mid_line.normalize();
                                    let penetration = min_dist - dist;
                                    let prop_a = Properties::from((**i, &**p_a));
                                    let prop_b = Properties::from((c, &**p_b));
                                    let contact = ParticleContact {
                                        particle_a: prop_a,
                                        particle_b: Some(prop_b),
                                        restitution: self.restitution,
                                        normal,
                                        penetration,
                                    };
                                    contacts.push(contact);
                                }
                            }
                        }
                    }
                }
            }
        }
        contacts
    }
}
