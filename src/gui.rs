use crate::particle::ParticleBuilder;
use crate::pcontact::GroundContact;
use crate::pfg::{
    Gravity, MouseInteraction, ParticleAnchoredSpring, ParticleBungee, ParticleBuoyancy,
    ParticleDrag, ParticleSpring,
};
use crate::pworld::ParticleWorld;
use crate::vector::Vector3;
use raylib::math::Vector2;
use raylib::prelude::*;

#[derive(PartialEq, Copy, Clone)]
pub enum InteractionMode {
    View,
    SelectParticles,
    SelectBungee,
    SelectAnchoredSpring,
    DrawWall,
}

pub struct SimulationState {
    pub gravity_active: bool,
    pub gravity_val: f32,
    pub drag_active: bool,
    pub drag_k1: f32,
    pub drag_k2: f32,
    pub buoyancy_active: bool,
    pub water_height: f32,
    pub particle_count_target: usize,
    pub mode: InteractionMode,
    pub selected_particles: Vec<usize>,
    pub wall_start: Option<Vector3<f64>>,
    pub mouse_radius: f32,
    pub mouse_strength: f32,

    // UI Values
    pub dragging_slider: Option<&'static str>,
}

impl SimulationState {
    pub fn new() -> Self {
        Self {
            gravity_active: false,
            gravity_val: 1000.0,
            drag_active: false,
            drag_k1: 0.1,
            drag_k2: 0.0,
            buoyancy_active: false,
            water_height: 300.0,
            particle_count_target: 100,
            mode: InteractionMode::View,
            selected_particles: Vec::new(),
            wall_start: None,
            mouse_radius: 100.0,
            mouse_strength: 5000.0,
            dragging_slider: None,
        }
    }

    pub fn update(&mut self, rl: &RaylibHandle, world: &mut ParticleWorld) {
        // Sync particle count
        let valid_count = world.particles.len();
        if valid_count < self.particle_count_target {
            let needed = self.particle_count_target - valid_count;
            for _ in 0..needed {
                let particle = ParticleBuilder::new()
                    .damping(1.0)
                    .mass(1.0)
                    .density(1.0)
                    .position(Vector3 {
                        x: rl.get_random_value::<f64>(250..rl.get_screen_width() - 50),
                        y: rl.get_random_value::<f64>(50..rl.get_screen_height() - 50),
                        z: 0.0,
                    })
                    .velocity(Vector3 {
                        x: rl.get_random_value::<f64>(-50..50),
                        y: rl.get_random_value::<f64>(-50..50),
                        z: 0.0,
                    })
                    .build();
                world.push_particle(particle);
            }
        } else if valid_count > self.particle_count_target {
            let to_remove = valid_count - self.particle_count_target;
            let keys: Vec<usize> = world.particles.keys().take(to_remove).cloned().collect();
            for k in keys {
                world.pop_particle(k);
            }
        }

        // Apply global forces
        world.clear_global_forces();
        if self.gravity_active {
            world.push_global_force(Box::new(Gravity::new(Vector3::new(
                0.0,
                self.gravity_val as f64,
                0.0,
            ))));
        }
        if self.drag_active {
            world.push_global_force(Box::new(ParticleDrag::new(
                self.drag_k1 as f64,
                self.drag_k2 as f64,
            )));
        }
        if self.buoyancy_active {
            world.push_global_force(Box::new(ParticleBuoyancy::new(
                10.0,
                10.0, // Volume (arbitrary for now)
                self.water_height as f64,
                100.0, // Density
            )));
        }

        // Handle Mouse Input for World Interaction
        let mouse_pos = rl.get_mouse_position();
        let mouse_vec = Vector3::new(mouse_pos.x as f64, mouse_pos.y as f64, 0.0);

        // Mouse Interaction Force (Pull/Push)
        if mouse_pos.x > 220.0 {
            let mut strength = 0.0;
            if rl.is_mouse_button_down(MouseButton::MOUSE_BUTTON_LEFT)
                && self.mode == InteractionMode::View
            {
                strength = self.mouse_strength as f64;
            } else if rl.is_mouse_button_down(MouseButton::MOUSE_BUTTON_RIGHT)
                && self.mode == InteractionMode::View
            {
                strength = -self.mouse_strength as f64;
            }

            if strength.abs() > f64::EPSILON {
                world.push_global_force(Box::new(MouseInteraction::new(
                    mouse_vec,
                    strength,
                    self.mouse_radius as f64,
                )));
            }
        }

        if self.dragging_slider.is_none()
            && rl.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT)
        {
            if mouse_pos.x > 220.0 {
                match self.mode {
                    InteractionMode::SelectParticles => {
                        self.handle_selection(world, mouse_vec, |world, p1, p2| {
                            let spring1 = Box::new(ParticleSpring::new(p2, 1.0, 100.0));
                            let spring2 = Box::new(ParticleSpring::new(p1, 1.0, 100.0));
                            world.push_force(p1, spring1);
                            world.push_force(p2, spring2);
                        });
                    }
                    InteractionMode::SelectBungee => {
                        self.handle_selection(world, mouse_vec, |world, p1, p2| {
                            let bungee1 = Box::new(ParticleBungee::new(p2, 1.0, 100.0));
                            let bungee2 = Box::new(ParticleBungee::new(p1, 1.0, 100.0));
                            world.push_force(p1, bungee1);
                            world.push_force(p2, bungee2);
                        });
                    }
                    InteractionMode::SelectAnchoredSpring => {
                        // Click particle first
                        if self.selected_particles.is_empty() {
                            if let Some(id) = self.get_closest_particle(world, mouse_vec) {
                                self.selected_particles.push(id);
                            }
                        } else {
                            // Click space to set anchor
                            let p1 = self.selected_particles[0];
                            let anchored =
                                Box::new(ParticleAnchoredSpring::new(mouse_vec, 1.0, 100.0));
                            world.push_force(p1, anchored);
                            self.selected_particles.clear();
                        }
                    }
                    InteractionMode::DrawWall => {
                        if self.wall_start.is_none() {
                            self.wall_start = Some(mouse_vec);
                        } else {
                            if let Some(start) = self.wall_start {
                                let wall = Box::new(GroundContact::new(start, mouse_vec, 0.9));
                                world.push_contact(wall);
                                self.wall_start = None;
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    fn get_closest_particle(&self, world: &ParticleWorld, pos: Vector3<f64>) -> Option<usize> {
        let mut closest_id = None;
        let mut min_dist = f64::MAX;
        for (id, p) in &world.particles {
            let dist = (p.position - pos).magnitude();
            if dist < 40.0 && dist < min_dist {
                min_dist = dist;
                closest_id = Some(*id);
            }
        }
        closest_id
    }

    fn handle_selection<F>(&mut self, world: &mut ParticleWorld, pos: Vector3<f64>, mut action: F)
    where
        F: FnMut(&mut ParticleWorld, usize, usize),
    {
        if let Some(id) = self.get_closest_particle(world, pos) {
            if !self.selected_particles.contains(&id) {
                self.selected_particles.push(id);
                if self.selected_particles.len() == 2 {
                    let p1 = self.selected_particles[0];
                    let p2 = self.selected_particles[1];
                    action(world, p1, p2);
                    self.selected_particles.clear();
                }
            }
        }
    }

    pub fn draw(&mut self, d: &mut RaylibDrawHandle) {
        // Draw Panel
        d.draw_rectangle(0, 0, 220, d.get_screen_height(), Color::DARKGRAY);

        let mut y = 20;

        // Particle Count Slider
        d.draw_text("Particles:", 10, y, 20, Color::WHITE);
        y += 25;
        if let Some(v) = self.draw_slider(
            d,
            "count",
            10,
            y,
            200.0,
            0.0,
            500.0,
            self.particle_count_target as f32,
        ) {
            self.particle_count_target = v as usize;
        }
        d.draw_text(
            &format!("{}", self.particle_count_target),
            160,
            y - 25,
            20,
            Color::WHITE,
        );
        y += 30;

        // Forces Section
        d.draw_text("--- FORCES ---", 10, y, 20, Color::LIGHTGRAY);
        y += 25;

        // Gravity
        if self.draw_button(
            d,
            if self.gravity_active {
                "Gravity: ON"
            } else {
                "Gravity: OFF"
            },
            10,
            y,
            200,
            25,
        ) {
            self.gravity_active = !self.gravity_active;
        }
        y += 30;
        if self.gravity_active {
            if let Some(v) = self.draw_slider(
                d,
                "gravity",
                10,
                y,
                200.0,
                -1000.0,
                2000.0,
                self.gravity_val,
            ) {
                self.gravity_val = v;
            }
            y += 25;
        }

        // Drag
        if self.draw_button(
            d,
            if self.drag_active {
                "Drag: ON"
            } else {
                "Drag: OFF"
            },
            10,
            y,
            200,
            25,
        ) {
            self.drag_active = !self.drag_active;
        }
        y += 30;
        if self.drag_active {
            d.draw_text("Drag Coeff:", 10, y, 10, Color::WHITE);
            y += 12;
            if let Some(v) = self.draw_slider(d, "drag", 10, y, 200.0, 0.0, 1.0, self.drag_k1) {
                self.drag_k1 = v;
            }
            y += 20;
        }

        // Buoyancy
        if self.draw_button(
            d,
            if self.buoyancy_active {
                "Buoyancy: ON"
            } else {
                "Buoyancy: OFF"
            },
            10,
            y,
            200,
            25,
        ) {
            self.buoyancy_active = !self.buoyancy_active;
        }
        y += 30;
        if self.buoyancy_active {
            d.draw_text("Water Level:", 10, y, 10, Color::WHITE);
            y += 12;
            if let Some(v) = self.draw_slider(
                d,
                "water",
                10,
                y,
                200.0,
                0.0,
                d.get_screen_height() as f32,
                self.water_height,
            ) {
                self.water_height = v;
            }
            y += 20;
        }

        // Mouse Force Settings
        d.draw_text("Mouse Strength:", 10, y, 10, Color::WHITE);
        y += 12;
        if let Some(v) =
            self.draw_slider(d, "m_str", 10, y, 200.0, 0.0, 20000.0, self.mouse_strength)
        {
            self.mouse_strength = v;
        }
        y += 20;

        y += 10;
        d.draw_text("--- MODES ---", 10, y, 20, Color::LIGHTGRAY);
        y += 25;

        // Modes
        let modes = [
            ("View (Mouse Force)", InteractionMode::View),
            ("Spring (Select 2)", InteractionMode::SelectParticles),
            ("Bungee (Select 2)", InteractionMode::SelectBungee),
            (
                "Anchored (Sel 1+Click)",
                InteractionMode::SelectAnchoredSpring,
            ),
            ("Draw Wall", InteractionMode::DrawWall),
        ];

        for (name, mode_enum) in modes {
            if self.draw_button(d, name, 10, y, 200, 25) {
                self.mode = mode_enum;
                self.selected_particles.clear();
                self.wall_start = None;
            }
            if self.mode == mode_enum {
                d.draw_rectangle_lines(10, y, 200, 25, Color::GREEN);
            }
            y += 30;
        }

        // Interaction Feedback
        if self.buoyancy_active {
            d.draw_rectangle(
                220,
                self.water_height as i32,
                d.get_screen_width() - 220,
                d.get_screen_height() - self.water_height as i32,
                Color::BLUE.fade(0.3),
            );
        }

        if self.mode == InteractionMode::DrawWall {
            if let Some(start) = self.wall_start {
                let end = d.get_mouse_position();
                d.draw_line_ex(
                    Vector2::new(start.x as f32, start.y as f32),
                    end,
                    2.0,
                    Color::RED,
                );
            }
        }

        if !self.selected_particles.is_empty() {
            d.draw_text(
                &format!("Selected: {}", self.selected_particles.len()),
                10,
                y,
                20,
                Color::YELLOW,
            );
            // Highlight selected particles
            // (Logic would require access to world here to get positions, but SimulationState doesn't own world in draw)
            // We can skip highlighting actual particles for now, or pass positions?
            // Since we don't have world reference in draw(), we can't draw selection circles around them easily without changing signature.
        }

        // Draw Mouse interaction radius if in View mode
        if self.mode == InteractionMode::View {
            let m = d.get_mouse_position();
            if m.x > 220.0 {
                d.draw_circle_lines(
                    m.x as i32,
                    m.y as i32,
                    self.mouse_radius,
                    Color::WHITE.fade(0.3),
                );
            }
        }
    }

    fn draw_button(
        &self,
        d: &mut RaylibDrawHandle,
        text: &str,
        x: i32,
        y: i32,
        w: i32,
        h: i32,
    ) -> bool {
        let mouse = d.get_mouse_position();
        let hovered = mouse.x >= x as f32
            && mouse.x <= (x + w) as f32
            && mouse.y >= y as f32
            && mouse.y <= (y + h) as f32;

        d.draw_rectangle(
            x,
            y,
            w,
            h,
            if hovered {
                Color::LIGHTGRAY
            } else {
                Color::GRAY
            },
        );
        d.draw_text(text, x + 10, y + 5, 20, Color::BLACK);

        // Button click should only happen if not dragging slider
        hovered
            && d.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT)
            && self.dragging_slider.is_none()
    }

    fn draw_slider(
        &mut self,
        d: &mut RaylibDrawHandle,
        id: &'static str,
        x: i32,
        y: i32,
        width: f32,
        min: f32,
        max: f32,
        current_val: f32,
    ) -> Option<f32> {
        let height = 20;
        let knob_width = 10;

        let ratio = (current_val - min) / (max - min);
        let knob_x = x as f32 + ratio * (width - knob_width as f32);

        d.draw_rectangle(x, y + height / 2 - 2, width as i32, 4, Color::GRAY);
        d.draw_rectangle(knob_x as i32, y, knob_width, height, Color::LIGHTGRAY);

        let mouse = d.get_mouse_position();
        let mouse_in_rect = mouse.x >= x as f32
            && mouse.x <= (x as f32 + width)
            && mouse.y >= y as f32
            && mouse.y <= (y + height) as f32;

        if d.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT) && mouse_in_rect {
            self.dragging_slider = Some(id);
        }

        if d.is_mouse_button_released(MouseButton::MOUSE_BUTTON_LEFT) {
            self.dragging_slider = None;
        }

        if let Some(dragging) = self.dragging_slider {
            if dragging == id {
                let mut new_ratio = (mouse.x - x as f32) / (width - knob_width as f32);
                new_ratio = new_ratio.clamp(0.0, 1.0);
                return Some(min + new_ratio * (max - min));
            }
        }
        None
    }
}
