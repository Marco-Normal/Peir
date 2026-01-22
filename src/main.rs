#![allow(dead_code)]
#![warn(clippy::pedantic)]
#![deny(clippy::style, clippy::perf, clippy::correctness, clippy::complexity)]
use peir::gui::SimulationState;
use peir::pcontact::{ClosedBox, SpatialHashGenerator};
use peir::pworld::ParticleWorld;
use raylib::prelude::*;

const DT: f64 = 1.0 / 60.0;
const IMAGE_PROPORTION: i32 = 80;
const WIDTH: i32 = 16 * IMAGE_PROPORTION;
const HEIGHT: i32 = 9 * IMAGE_PROPORTION;
const UI_WIDTH: i32 = 220;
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
            x: f64::from(UI_WIDTH + OFFSET),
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

    // Initial particle count managed by GUI state
    let mut state = SimulationState::new();

    let particle_colider = Box::new(SpatialHashGenerator::new(10.0, 1.0));
    world.push_contact(particle_colider);

    let mut paused = false; // Start running
    while !rl.window_should_close() {
        if rl.is_key_pressed(KeyboardKey::KEY_SPACE) {
            paused = !paused;
        }

        state.update(&rl, &mut world);

        {
            world.start_frame();
            let mut d = rl.begin_drawing(&thread);
            d.clear_background(Color::BLACK);

            if !paused {
                world.run(DT);
            }

            world.render_particles(&mut d);
            world.render_contacts(&mut d);
            state.draw(&mut d);

            d.draw_fps(10, HEIGHT - 30);
        }
    }
}

fn set_mass_to_radii(radius: f64) -> f64 {
    (4.0 / 3.0) * std::f64::consts::PI * radius.powi(3)
}
