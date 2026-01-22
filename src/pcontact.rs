#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use crate::vector3;
use crate::{particle::Particle, pcolision::ParticleContact, vector::Vector3};
use std::collections::HashMap;
/// Main trait that generates contacts. It generates a vec with the upper lenght of
/// `limit`.
pub trait ParticleContactGenerator {
    fn add_contact(
        &self,
        particles: &[(&usize, &mut Particle)],
        limit: usize,
    ) -> Vec<ParticleContact>;
}
/// Simulates ground, or walls. It is defined by a `normal`, giving the direction of the
/// structure and the `offset` in that direction. The contact has a `restitution` were 1.0
/// means a perfect elastic collision and a value of 0.0 means a inelastic collision.
pub struct GroundContact {
    normal: Vector3<f64>,
    offset: f64,
    restitution: f64,
}

impl GroundContact {
    #[must_use]
    /// Generates a new `GroundContact` pointing at `normal` with `offset` and coefficient
    /// of `restitution`
    pub fn new(start: Vector3<f64>, end: Vector3<f64>, restitution: f64) -> Self {
        let vec = end - start;
        // Rotate vector (x, y) -> (-y, x) to get normal pointing "left" relative to the line direction
        let normal = vector3![-vec.y, vec.x, 0.0].normalize();
        let offset = normal.scalar_prod(&start);
        Self {
            normal,
            offset,
            restitution,
        }
    }
    #[must_use]
    /// Generates a floor with the correct normal with `offset` and `restitution`
    pub fn floor(offset: f64, restitution: f64) -> Self {
        Self {
            normal: vector3![0.0, 1.0, 0.0],
            offset,
            restitution,
        }
    }

    /// Generates a ceilling with the correct normal with `offset` and `restitution`
    #[must_use]
    pub fn ceilling(offset: f64, restitution: f64) -> Self {
        Self {
            normal: vector3![0.0, -1.0, 0.0],
            offset,
            restitution,
        }
    }

    /// Generates a right wall with the correct normal with `offset` and `restitution`
    #[must_use]
    pub fn r_wall(offset: f64, restitution: f64) -> Self {
        Self {
            normal: vector3![-1.0, 0.0, 0.0],
            offset,
            restitution,
        }
    }

    /// Generates a left wall with the correct normal with `offset` and `restitution`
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
                let contact = ParticleContact {
                    particle_a: **i,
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

pub struct ClosedBox {
    walls: [GroundContact; 4],
}

impl ClosedBox {
    pub fn new(top_corner: Vector3<f64>, bottom_corner: Vector3<f64>, restitution: f64) -> Self {
        let lns1 = (
            Vector3::new(top_corner.x, top_corner.y, 0.0),
            Vector3::new(top_corner.x, bottom_corner.y, 0.0),
        );
        let lns2 = (
            Vector3::new(top_corner.x, bottom_corner.y, 0.0),
            Vector3::new(bottom_corner.x, bottom_corner.y, 0.0),
        );
        let lns3 = (
            Vector3::new(bottom_corner.x, bottom_corner.y, 0.0),
            Vector3::new(bottom_corner.x, top_corner.y, 0.0),
        );
        let lns4 = (
            Vector3::new(bottom_corner.x, top_corner.y, 0.0),
            Vector3::new(top_corner.x, top_corner.y, 0.0),
        );

        Self {
            walls: [
                GroundContact::new(lns1.0, lns1.1, restitution),
                GroundContact::new(lns2.0, lns2.1, restitution),
                GroundContact::new(lns3.0, lns3.1, restitution),
                GroundContact::new(lns4.0, lns4.1, restitution),
            ],
        }
    }
}

impl ParticleContactGenerator for ClosedBox {
    fn add_contact(
        &self,
        particles: &[(&usize, &mut Particle)],
        limit: usize,
    ) -> Vec<ParticleContact> {
        let mut contacts = Vec::with_capacity(limit);
        for wall in &self.walls {
            contacts.append(&mut wall.add_contact(particles, limit / 4));
        }
        contacts
    }
}

type GridKey = (i64, i64, i64);
/// Main struct that handles collision between particles. It is somewhat
/// optmized that we don't iterate over all the particles, but only in adjacent
/// cells for the particle that we are looking.
/// It has a `cell_size` a and a coefficient of `restitution` for the colisions
pub struct SpatialHashGenerator {
    cell_size: f64,
    restitution: f64,
}

impl SpatialHashGenerator {
    /// Creates a generator with `cell_size` and `restitution`
    #[must_use]
    pub fn new(cell_size: f64, restitution: f64) -> Self {
        Self {
            cell_size,
            restitution,
        }
    }
    /// Auxiliary function that given a `position` returns the key of that position.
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
        let mut contacts: Vec<ParticleContact> = Vec::with_capacity(limit); // Pre-allocate
        let mut grid: HashMap<GridKey, Vec<usize>> = HashMap::new();
        let mut particle_lookup: HashMap<usize, &Particle> = HashMap::new();
        // NOTE: This is slow and memory wastefull of always rebuilding the entire grid for each particle
        // It would be better to cache the grid and update it as needed.
        for (id, p) in particles {
            let key = self.get_grid(p.position);
            grid.entry(key).or_default().push(**id);
            particle_lookup.insert(**id, &**p);
        }
        for (id_a_ref, p_a) in particles {
            if contacts.len() >= limit {
                return contacts;
            }
            let id_a = **id_a_ref;
            let center_key = self.get_grid(p_a.position);
            // Iterate over the adjacent cells.
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let n_key = (center_key.0 + dx, center_key.1 + dy, center_key.2 + dz);
                        if let Some(candidates) = grid.get(&n_key) {
                            for &id_b in candidates {
                                if id_b <= id_a {
                                    continue;
                                }
                                if let Some(p_b) = particle_lookup.get(&id_b) {
                                    let mid_line = p_a.position - p_b.position;
                                    let dist_sq = mid_line.squared_magnitude();
                                    let min_dist = p_a.radius + p_b.radius;
                                    if dist_sq < min_dist * min_dist && dist_sq > f64::EPSILON {
                                        let dist = dist_sq.sqrt();
                                        let normal = mid_line.normalize();
                                        let penetration = min_dist - dist;
                                        let contact = ParticleContact {
                                            particle_a: id_a,
                                            particle_b: Some(id_b),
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
        }
        contacts
    }
}
