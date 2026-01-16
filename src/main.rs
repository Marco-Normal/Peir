#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use macroquad::prelude::*;
use macroquad::rand::gen_range;
use peir::particle::ParticleBuilder;
use peir::pcontact::{GroundContact, SpatialHashGenerator};
use peir::pworld::ParticleWorld;
use peir::vector::Vector3;

const DT: f64 = 1.0 / 60.0;

#[macroquad::main("Basic Particle")]
async fn main() {
    let mut world = ParticleWorld::new(100000, 100000);
    let height: f64 = screen_height().into();
    let width: f64 = screen_width().into();
    let floor = Box::new(GroundContact::floor(-height, 0.7));
    let r_wall = Box::new(GroundContact::r_wall(-width, 0.7));
    let ceil = Box::new(GroundContact::ceilling(0.0, 0.7));
    let l_wall = Box::new(GroundContact::l_wall(0.0, 0.7));
    world.contact_generators.push(floor);
    world.contact_generators.push(r_wall);
    world.contact_generators.push(ceil);
    world.contact_generators.push(l_wall);
    make_particles(&mut world, 100);
    let particle_colider = Box::new(SpatialHashGenerator::new(5.0, 0.9));
    world.contact_generators.push(particle_colider);
    // let drag = Box::new(peir::pfg::ParticleDrag::new(0.1, 0.01));
    // world.push_force(pid, drag);
    loop {
        if is_key_pressed(KeyCode::Escape) {
            break;
        }
        world.start_frame();
        // draw_circle(0.0, screen_width() / 2.0, 100.0, RED);
        // log!(
        //     log::Level::Info,
        //     "Velocity: {:?}\n Acceleration: {:?}\n Force: {:?}",
        //     partcile.velocity.clone(),
        //     partcile.acceleration.clone(),
        //     partcile.force_accum.clone(),
        // );
        draw_particles(&world);
        draw_box(width as f32, height as f32);
        world.run(DT);
        draw_fps();
        next_frame().await;
    }
}

fn draw_box(width: f32, height: f32) {
    draw_line(0.0, 0.0, 0.0, height, 2.0, WHITE);
    draw_line(-width, 0.0, -width, height, 2.0, WHITE);
    draw_line(0.0, 0.0, width, 0.0, 2.0, WHITE);
    draw_line(0.0, height, width, height, 2.0, WHITE);
}

fn make_particles(world: &mut ParticleWorld, n: usize) {
    for _ in 0..n {
        let p = ParticleBuilder::new()
            .damping(0.99)
            .mass(1.0)
            .position(Vector3::new(
                gen_range(0.0, 500.0),
                gen_range(0.0, -500.0),
                0.0,
            ))
            .velocity(Vector3::new(
                gen_range(-500.0, 500.0),
                gen_range(-500.0, 500.0),
                0.0,
            ))
            .radius(5.0)
            .build();
        let pid = world.push_particle(p);
        // let gravity = Box::new(peir::pfg::Gravity::default());
        // world.push_force(pid, gravity);
    }
}

fn draw_particles(world: &ParticleWorld) {
    for particle in world.particles.values() {
        draw_circle(
            particle.position.x as f32,
            -particle.position.y as f32,
            particle.radius as f32,
            WHITE,
        );
    }
}
