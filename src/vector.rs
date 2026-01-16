use std::ops;
#[derive(Default, Clone, Copy, Debug)]
pub struct Vector3<T> {
    pub x: T,
    pub y: T,
    pub z: T,
}

#[macro_export]
macro_rules! vector3 {
    [$x: expr, $y: expr, $z: expr] => {
        $crate::vector::Vector3::new($x, $y, $z)
    };
}

impl<T: ops::Add<Output = T>> ops::Add for Vector3<T> {
    type Output = Self;
    fn add(self, rhs: Self) -> Self::Output {
        Self {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            z: self.z + rhs.z,
        }
    }
}

impl<T: ops::AddAssign> ops::AddAssign for Vector3<T> {
    fn add_assign(&mut self, rhs: Self) {
        self.x += rhs.x;
        self.y += rhs.y;
        self.z += rhs.z;
    }
}

impl<T: ops::Sub<Output = T>> ops::Sub for Vector3<T> {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self::Output {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }
}

impl<T: ops::SubAssign> ops::SubAssign for Vector3<T> {
    fn sub_assign(&mut self, rhs: Self) {
        self.x -= rhs.x;
        self.y -= rhs.y;
        self.z -= rhs.z;
    }
}

impl<T: ops::Neg<Output = T>> ops::Neg for Vector3<T> {
    type Output = Self;
    fn neg(self) -> Self::Output {
        Self {
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }
}

impl<T: ops::Mul<Output = T> + Copy> ops::Mul<T> for Vector3<T> {
    type Output = Self;
    fn mul(self, rhs: T) -> Self::Output {
        Self {
            x: self.x * rhs,
            y: self.y * rhs,
            z: self.z * rhs,
        }
    }
}

impl<T: ops::MulAssign + Copy> ops::MulAssign<T> for Vector3<T> {
    fn mul_assign(&mut self, rhs: T) {
        self.x *= rhs;
        self.y *= rhs;
        self.z *= rhs;
    }
}

impl<T> Vector3<T> {
    pub fn new(x: T, y: T, z: T) -> Self {
        Self { x, y, z }
    }
}

macro_rules! impl_floats {
    ($($t:ty),*) => ($(
        impl std::ops::Add for &Vector3<$t> {
            type Output = Vector3<$t>;
            fn add(self, other: Self) -> Self::Output {
                Vector3 {
                    x: self.x + other.x,
                    y: self.y + other.y,
                    z: self.z + other.z,
                }
            }
        }
        impl Vector3<$t> {
            #[must_use]
            pub fn magnitude(&self) -> $t {
                <$t>::sqrt(self.x * self.x + self.y * self.y + self.z * self
.z)
            }
            #[must_use]
            pub fn squared_magnitude(&self) -> $t {
                self.x * self.x + self.y * self.y + self.z * self.z
            }
            #[must_use]
            pub fn normalize(&self) -> Self {
                let magnitude = self.magnitude() + <$t>::EPSILON;
                if !magnitude.is_finite() {panic!("Something went wrong very")}
                Self {
                    x: self.x / magnitude,
                    y: self.y / magnitude,
                    z: self.z / magnitude
                }
            }
            pub fn normalize_inp(&mut self) {
                let magnitude = self.magnitude();
                if magnitude <= <$t>::EPSILON{
                    self.x = 0.0;
                    self.y = 0.0;
                    self.z = 0.0;
                } else
                {
                    self.x /= magnitude;
                    self.y /= magnitude;
                    self.z /= magnitude;
                }
            }
        }
    )*)
}

impl_floats!(f32, f64);

macro_rules! impl_general {
    ($($t:ty),*) => ($(
        impl Vector3<$t> {
            #[must_use]
            pub fn add_scaled_vec(&self, other: &Self, scale: $t) -> Self {
                Self{
                    x: self.x + other.x * scale,
                    y: self.y + other.y * scale,
                    z: self.z + other.z * scale
                }
            }
            pub fn add_scaled_vec_inp(&mut self, other: &Self, scale: $t) {
                    self.x += other.x * scale;
                    self.y += other.y * scale;
                    self.z += other.z * scale;
            }
            #[must_use]
            pub fn component_prod(&self, other: &Self) -> Self {
                Self {
                    x: self.x * other.x,
                    y: self.y * other.y,
                    z: self.z * other.z
                }
            }
            pub fn component_prod_inp(&mut self, other: &Self) {
                    self.x *= other.x;
                    self.y *= other.y;
                    self.z *= other.z;
            }
            #[must_use]
            pub fn scalar_prod(&self, other: &Self) -> $t {
                self.x * other.x + self.y * other.y + self.z * other.z
            }
            #[must_use]
            pub fn cross_prod(&self, other: &Self) -> Self {
                Self {
                    x: self.y*other.z - self.z*other.y,
                    y: self.z*other.x - self.x*other.z,
                    z: self.x*other.y - self.y*other.x,
                }
            }
            pub fn cross_prod_inp(&mut self, other: &Self) {
                let vec = self.cross_prod(other);
                self.x = vec.x;
                self.y = vec.y;
                self.z = vec.z;
            }
        }
    )*)
}

impl_general!(f32, f64, usize, i32, i64, u32, u64);
