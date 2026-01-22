#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use peir::particle::ParticleBuilder;
use peir::pcontact::{ClosedBox, SpatialHashGenerator};
use peir::pworld::ParticleWorld;
use raylib::prelude::*;

const DT: f64 = 1.0 / 60.0;
const IMAGE_PROPORTION: i32 = 80;
const WIDTH: i32 = 16 * IMAGE_PROPORTION;
const HEIGHT: i32 = 9 * IMAGE_PROPORTION;
const OFFSET: i32 = 20;

fn main() {
    let (mut rl, thread) = raylib::init()
        .width(WIDTH)
        .height(HEIGHT)
        .title("Simple Particle Simulation")
        .build();
    rl.set_target_fps(60);
    let dx = WIDTH - OFFSET;
    let dy = HEIGHT - OFFSET;
    let mut world = ParticleWorld::new(100_000_000, 100_000_000);
    let closed_box = Box::new(ClosedBox::new(
        peir::vector::Vector3 {
            x: f64::from(OFFSET),
            y: f64::from(OFFSET),
            z: 0.0,
        },
        peir::vector::Vector3 {
            x: f64::from(dx),
            y: f64::from(dy),
            z: 0.0,
        },
        1.0,
    ));
    world.push_contact(closed_box);
    generate_particles(&mut world, 100, &rl);
    let particle_colider = Box::new(SpatialHashGenerator::new(10.0, 1.0));
    world.push_contact(particle_colider);
    // let drag = Box::new(peir::pfg::ParticleDrag::new(0.1, 0.01));
    // world.push_force(pid, drag);
    let mut paused = true;
    while !rl.window_should_close() {
        if rl.is_key_pressed(KeyboardKey::KEY_SPACE) {
            paused = !paused;
        }
        {
            world.start_frame();
            let mut d = rl.begin_drawing(&thread);
            d.clear_background(Color::BLACK);
            if !paused {
                world.run(DT);
            }
            world.render_particles(&mut d);
            world.render_contacts(&mut d);
            d.draw_fps(10, 10);
        }
    }
}

fn generate_particles(world: &mut ParticleWorld, n: usize, rl: &RaylibHandle) {
    for _ in 0..n {
        let particle = ParticleBuilder::new()
            .damping(1.0)
            .mass(1.0)
            .density(1.0)
            .position(peir::vector::Vector3 {
                x: rl.get_random_value::<f64>(0..rl.get_screen_width()),
                y: rl.get_random_value::<f64>(0..rl.get_screen_height()),
                z: (0.0),
            })
            .velocity(peir::vector::Vector3 {
                x: rl.get_random_value::<f64>(-500..500),
                y: rl.get_random_value::<f64>(-500..500),
                z: (0.0),
            })
            .build();
        world.push_particle(particle);
    }
}

fn set_mass_to_radii(radius: f64) -> f64 {
    (4.0 / 3.0) * std::f64::consts::PI * radius.powi(3)
}
