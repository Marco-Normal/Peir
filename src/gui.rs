use crate::vector::Vector3;

pub struct SimulationState {
    walls: Vec<(Vec2, Vec2)>,
    gravity: Vector3<f64>,
    particle_count: usize,
}
