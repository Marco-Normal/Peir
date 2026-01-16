use crate::vector::Vector3;

#[derive(Default, Debug)]
pub struct Particle {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
    pub damping: f64,
    pub inverse_mass: f64,
    pub mass: f64,
    pub force_accum: Vector3<f64>,
    pub radius: f64,
}

impl Particle {
    pub fn integrate(&mut self, delta_t: f64) {
        assert!(delta_t > 0.0);
        self.acceleration
            .add_scaled_vec_inp(&self.force_accum, self.inverse_mass);
        self.velocity
            .add_scaled_vec_inp(&self.acceleration, delta_t);
        self.velocity *= self.damping;
        self.position.add_scaled_vec_inp(&self.velocity, delta_t);
        self.clear_accumulator();
    }
    pub fn has_finite_mass(&self) -> bool {
        self.inverse_mass.is_normal()
    }
    pub fn clear_accumulator(&mut self) {
        self.force_accum = Vector3::default();
    }
    pub fn add_force(&mut self, force: &Vector3<f64>) {
        self.force_accum += *force;
    }
}

pub struct ParticleBuilder {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
    pub damping: f64,
    pub inverse_mass: f64,
    pub mass: f64,
    pub force_accum: Vector3<f64>,
    pub radius: f64,
}

impl Default for ParticleBuilder {
    fn default() -> Self {
        Self {
            position: Default::default(),
            velocity: Default::default(),
            acceleration: Default::default(),
            damping: 0.5,
            inverse_mass: 1.0,
            mass: 1.0,
            force_accum: Default::default(),
            radius: 5.0,
        }
    }
}

impl ParticleBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn position(self, position: Vector3<f64>) -> Self {
        Self { position, ..self }
    }

    pub fn velocity(self, velocity: Vector3<f64>) -> Self {
        Self { velocity, ..self }
    }

    pub fn acceleration(self, acceleration: Vector3<f64>) -> Self {
        Self {
            acceleration,
            ..self
        }
    }

    pub fn damping(self, damping: f64) -> Self {
        Self { damping, ..self }
    }

    pub fn mass(self, mass: f64) -> Self {
        assert!(mass.is_finite());
        Self {
            mass,
            inverse_mass: 1.0 / mass,
            ..self
        }
    }

    pub fn radius(self, radius: f64) -> Self {
        Self { radius, ..self }
    }

    pub fn force(self, force: Vector3<f64>) -> Self {
        Self {
            force_accum: force,
            ..self
        }
    }

    pub fn build(self) -> Particle {
        Particle {
            position: self.position,
            velocity: self.velocity,
            acceleration: self.acceleration,
            damping: self.damping,
            inverse_mass: self.inverse_mass,
            mass: self.mass,
            force_accum: self.force_accum,
            radius: self.radius,
        }
    }
}
