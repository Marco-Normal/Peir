#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use peir::pcontact::{GroundContact, SpatialHashGenerator};
use peir::pworld::ParticleWorld;
use raylib::prelude::*;

const DT: f64 = 1.0 / 60.0;
const IMAGE_PROPORTION: i32 = 80;
const WIDTH: i32 = 16 * IMAGE_PROPORTION;
const HEIGHT: i32 = 9 * IMAGE_PROPORTION;

fn main() {
    let (mut rl, thread) = raylib::init()
        .width(WIDTH)
        .height(HEIGHT)
        .title("Simple Particle Simulation")
        .build();
    rl.set_target_fps(60);
    let dt = rl.get_frame_time();
    let mut world = ParticleWorld::new(100000, 100000);
    let (width, height) = (600.0, 800.0);
    let floor = Box::new(GroundContact::floor(-height, 1.0));
    let r_wall = Box::new(GroundContact::r_wall(-width, 1.0));
    let ceil = Box::new(GroundContact::ceilling(0.0, 1.0));
    let l_wall = Box::new(GroundContact::l_wall(0.0, 1.0));
    world.contact_generators.push(floor);
    world.contact_generators.push(r_wall);
    world.contact_generators.push(ceil);
    world.contact_generators.push(l_wall);
    let particle_colider = Box::new(SpatialHashGenerator::new(5.0, 1.0));
    world.contact_generators.push(particle_colider);
    // let drag = Box::new(peir::pfg::ParticleDrag::new(0.1, 0.01));
    // world.push_force(pid, drag);
}

fn set_mass_to_radii(radius: f64) -> f64 {
    (4.0 / 3.0) * std::f64::consts::PI * radius.powi(3)
}
