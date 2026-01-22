#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use raylib::color::Color;
use raylib::math::Vector2;
use raylib::prelude::{RaylibDraw, RaylibDrawHandle};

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
    fn render(&self, rl_handle: &mut RaylibDrawHandle);
}
/// Simulates ground, or walls. It is defined by a `start` and `end` point.
/// The contact has a `restitution` were 1.0 means a perfect elastic collision
/// and a value of 0.0 means a inelastic collision.
pub struct GroundContact {
    pub start: Vector3<f64>,
    pub end: Vector3<f64>,
    restitution: f64,
}

impl GroundContact {
    #[must_use]
    /// Generates a new `GroundContact` segment from `start` to `end` with a
    /// coefficient of `restitution`.
    pub fn new(start: Vector3<f64>, end: Vector3<f64>, restitution: f64) -> Self {
        Self {
            start,
            end,
            restitution,
        }
    }

    pub fn render(&self, rl_handle: &mut RaylibDrawHandle) {
        rl_handle.draw_line_ex(
            Vector2::new(self.start.x as f32, self.start.y as f32),
            Vector2::new(self.end.x as f32, self.end.y as f32),
            2.0,
            Color::WHITE,
        );
    }
}

impl ParticleContactGenerator for GroundContact {
    fn add_contact(
        &self,
        particles: &[(&usize, &mut Particle)],
        limit: usize,
    ) -> Vec<ParticleContact> {
        let mut contacts: Vec<ParticleContact> = Vec::with_capacity(limit);
        let seg_vec = self.end - self.start;
        let seg_len_sq = seg_vec.squared_magnitude();

        for (i, particle) in particles {
            if contacts.len() >= limit {
                return contacts;
            }

            // Find closest point on segment to particle
            let t = if seg_len_sq > f64::EPSILON {
                let p_vec = particle.position - self.start;
                (p_vec.scalar_prod(&seg_vec) / seg_len_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };

            let closest = self.start + seg_vec * t;
            let dist_vec = particle.position - closest;
            let dist_sq = dist_vec.squared_magnitude();

            if dist_sq <= particle.radius * particle.radius {
                let dist = dist_sq.sqrt();
                let normal = if dist > f64::EPSILON {
                    dist_vec.normalize()
                } else {
                    Vector3::new(0.0, 1.0, 0.0)
                };

                let penetration = particle.radius - dist;
                let contact = ParticleContact {
                    particle_a: **i,
                    particle_b: None,
                    restitution: self.restitution,
                    normal,
                    penetration,
                };
                contacts.push(contact);
            }
        }
        contacts
    }

    fn render(&self, rl_handle: &mut RaylibDrawHandle) {
        self.render(rl_handle);
    }
}

pub struct ClosedBox {
    walls: [GroundContact; 4],
}

impl ClosedBox {
    pub fn new(top_corner: Vector3<f64>, bottom_corner: Vector3<f64>, restitution: f64) -> Self {
        let tl = Vector3::new(top_corner.x, top_corner.y, 0.0);
        let tr = Vector3::new(bottom_corner.x, top_corner.y, 0.0);
        let br = Vector3::new(bottom_corner.x, bottom_corner.y, 0.0);
        let bl = Vector3::new(top_corner.x, bottom_corner.y, 0.0);

        Self {
            walls: [
                GroundContact::new(tl, tr, restitution),
                GroundContact::new(tr, br, restitution),
                GroundContact::new(br, bl, restitution),
                GroundContact::new(bl, tl, restitution),
            ],
        }
    }

    pub fn render(&self, rl_handle: &mut RaylibDrawHandle) {
        for wall in &self.walls {
            wall.render(rl_handle);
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

        let x_min = self.walls[3].start.x;
        let x_max = self.walls[1].start.x;
        let y_min = self.walls[0].start.y;
        let y_max = self.walls[2].start.y;
        let restitution = self.walls[0].restitution;

        for (id, p) in particles {
            // Check Left
            if p.position.x - p.radius < x_min {
                if contacts.len() >= limit {
                    break;
                }
                let penetration = x_min - (p.position.x - p.radius);
                contacts.push(ParticleContact {
                    particle_a: **id,
                    particle_b: None,
                    restitution,
                    normal: Vector3::new(1.0, 0.0, 0.0),
                    penetration,
                });
            }
            // Check Right
            if p.position.x + p.radius > x_max {
                if contacts.len() >= limit {
                    break;
                }
                let penetration = (p.position.x + p.radius) - x_max;
                contacts.push(ParticleContact {
                    particle_a: **id,
                    particle_b: None,
                    restitution,
                    normal: Vector3::new(-1.0, 0.0, 0.0),
                    penetration,
                });
            }
            // Check Top
            if p.position.y - p.radius < y_min {
                if contacts.len() >= limit {
                    break;
                }
                let penetration = y_min - (p.position.y - p.radius);
                contacts.push(ParticleContact {
                    particle_a: **id,
                    particle_b: None,
                    restitution,
                    normal: Vector3::new(0.0, 1.0, 0.0),
                    penetration,
                });
            }
            // Check Bottom
            if p.position.y + p.radius > y_max {
                if contacts.len() >= limit {
                    break;
                }
                let penetration = (p.position.y + p.radius) - y_max;
                contacts.push(ParticleContact {
                    particle_a: **id,
                    particle_b: None,
                    restitution,
                    normal: Vector3::new(0.0, -1.0, 0.0),
                    penetration,
                });
            }
        }
        contacts
    }

    fn render(&self, rl_handle: &mut RaylibDrawHandle) {
        self.render(rl_handle);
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

    fn render(&self, _rl_handle: &mut RaylibDrawHandle) {}
}
