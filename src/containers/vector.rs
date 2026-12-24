use std::ops::{
    Add, AddAssign, Div, DivAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub, SubAssign,
};

macro_rules! vector_index {
    ($vector_name:ident, $type:ty) => {
        impl Index<usize> for $vector_name {
            type Output = $type;
            #[inline]
            fn index(&self, index: usize) -> &Self::Output {
                &self.data[index]
            }
        }
        impl IndexMut<usize> for $vector_name {
            #[inline]
            fn index_mut(&mut self, index: usize) -> &mut Self::Output {
                &mut self.data[index]
            }
        }
    };
}

macro_rules! vector_common_ops {
    ($vector_name:ident, $type:ty, $dim:literal) => {
        impl Add for $vector_name {
            type Output = Self;
            #[inline]
            fn add(self, rhs: Self) -> Self {
                Self {
                    data: std::array::from_fn(|index| self.data[index] + rhs.data[index]),
                }
            }
        }
        impl Sub for $vector_name {
            type Output = Self;
            #[inline]
            fn sub(self, rhs: Self) -> Self {
                Self {
                    data: std::array::from_fn(|index| self.data[index] - rhs.data[index]),
                }
            }
        }
        impl Mul for $vector_name {
            type Output = Self;
            #[inline]
            fn mul(self, rhs: Self) -> Self {
                Self {
                    data: std::array::from_fn(|index| self.data[index] * rhs.data[index]),
                }
            }
        }
        impl Add<$type> for $vector_name {
            type Output = Self;
            #[inline]
            fn add(self, rhs: $type) -> Self {
                Self {
                    data: self.data.map(|component| component + rhs),
                }
            }
        }
        impl Sub<$type> for $vector_name {
            type Output = Self;
            #[inline]
            fn sub(self, rhs: $type) -> Self {
                Self {
                    data: self.data.map(|component| component - rhs),
                }
            }
        }
        impl Mul<$type> for $vector_name {
            type Output = Self;
            #[inline]
            fn mul(self, rhs: $type) -> Self {
                Self {
                    data: self.data.map(|component| component * rhs),
                }
            }
        }
        impl AddAssign for $vector_name {
            #[inline]
            fn add_assign(&mut self, rhs: Self) {
                for index in 0..$dim {
                    self.data[index] += rhs.data[index];
                }
            }
        }
        impl SubAssign for $vector_name {
            #[inline]
            fn sub_assign(&mut self, rhs: Self) {
                for index in 0..$dim {
                    self.data[index] -= rhs.data[index];
                }
            }
        }
        impl MulAssign for $vector_name {
            #[inline]
            fn mul_assign(&mut self, rhs: Self) {
                for index in 0..$dim {
                    self.data[index] *= rhs.data[index];
                }
            }
        }
        impl AddAssign<$type> for $vector_name {
            #[inline]
            fn add_assign(&mut self, rhs: $type) {
                for component in &mut self.data {
                    *component += rhs;
                }
            }
        }
        impl SubAssign<$type> for $vector_name {
            #[inline]
            fn sub_assign(&mut self, rhs: $type) {
                for component in &mut self.data {
                    *component -= rhs;
                }
            }
        }
        impl MulAssign<$type> for $vector_name {
            #[inline]
            fn mul_assign(&mut self, rhs: $type) {
                for component in &mut self.data {
                    *component *= rhs;
                }
            }
        }
    };
}

macro_rules! vector_float_ops {
    ($vector_name:ident, $type:ty, $dim:literal) => {
        impl Div for $vector_name {
            type Output = Self;
            #[inline]
            fn div(self, rhs: Self) -> Self {
                Self {
                    data: std::array::from_fn(|index| self.data[index] / rhs.data[index]),
                }
            }
        }
        impl Div<$type> for $vector_name {
            type Output = Self;
            #[inline]
            fn div(self, rhs: $type) -> Self {
                Self {
                    data: self.data.map(|component| component / rhs),
                }
            }
        }
        impl DivAssign for $vector_name {
            #[inline]
            fn div_assign(&mut self, rhs: Self) {
                for index in 0..$dim {
                    self.data[index] /= rhs.data[index];
                }
            }
        }
        impl DivAssign<$type> for $vector_name {
            #[inline]
            fn div_assign(&mut self, rhs: $type) {
                for component in &mut self.data {
                    *component /= rhs;
                }
            }
        }
    };
}

macro_rules! vector_neg {
    ($vector_name:ident) => {
        impl Neg for $vector_name {
            type Output = Self;
            #[inline]
            fn neg(self) -> Self {
                Self {
                    data: self.data.map(|component| -component),
                }
            }
        }
    };
}

macro_rules! vector_struct {
    ($dim:literal, $($prefix:ident)?, $type:ty, $($component:ident),+) => {
        paste::paste! {
            #[derive(Clone, Copy, Debug, Default, PartialEq)]
            pub struct [<$($prefix)? Vec $dim>] {
                pub data: [$type; $dim],
            }
            impl [<$($prefix)? Vec $dim>] {
                pub const ZERO: Self = Self { data: [0.0; $dim] };
                pub const ONE: Self = Self { data: [1.0; $dim] };
                #[inline]
                pub const fn new($($component: $type),+) -> Self {
                    Self { data: [$($component),+] }
                }
                #[inline]
                pub const fn to_array(self) -> [$type; $dim] {
                    self.data
                }
                #[inline]
                pub const fn from_array(data: [$type; $dim]) -> Self {
                    Self { data }
                }
                #[inline]
                pub fn to_slice(&self) -> &[$type] {
                    &self.data
                }
                #[inline]
                pub fn from_slice(slice: &[$type]) -> Self {
                    assert_eq!(slice.len(), $dim);
                    let mut data = [0.0; $dim];
                    data.copy_from_slice(slice);
                    Self { data }
                }
                #[inline]
                pub fn floor(self) -> Self {
                    Self {
                        data: self.data.map(|component| component.floor()),
                    }
                }
                #[inline]
                pub fn lerp(self, rhs: Self, t: $type) -> Self {
                    self + (rhs - self) * t
                }
                #[inline]
                pub fn dot(self, rhs: Self) -> $type {
                    let mut result = 0.0;
                    for index in 0..$dim {
                        result += self.data[index] * rhs.data[index];
                    }
                    result
                }
                #[inline]
                pub fn length_squared(self) -> $type {
                    self.dot(self)
                }
                #[inline]
                pub fn length(self) -> $type {
                    self.length_squared().sqrt()
                }
                #[inline]
                pub fn normalize(self) -> Self {
                    self / self.length()
                }
            }
            vector_index!([<$($prefix)? Vec $dim>], $type);
            vector_common_ops!([<$($prefix)? Vec $dim>], $type, $dim);
            vector_float_ops!([<$($prefix)? Vec $dim>], $type, $dim);
            vector_neg!([<$($prefix)? Vec $dim>]);
        }
    };
}

macro_rules! i_vector_struct {
    ($dim:literal, $($prefix:ident)?, $type:ty, $($component:ident),+) => {
        paste::paste! {
            #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
            pub struct [<$($prefix)? Vec $dim>] {
                pub data: [$type; $dim],
            }
            impl [<$($prefix)? Vec $dim>] {
                pub const ZERO: Self = Self { data: [0; $dim] };
                pub const ONE: Self = Self { data: [1; $dim] };
                #[inline]
                pub const fn new($($component: $type),+) -> Self {
                    Self { data: [$($component),+] }
                }
                #[inline]
                pub const fn to_array(self) -> [$type; $dim] {
                    self.data
                }
                #[inline]
                pub const fn from_array(data: [$type; $dim]) -> Self {
                    Self { data }
                }
                #[inline]
                pub fn to_slice(&self) -> &[$type] {
                    &self.data
                }
                #[inline]
                pub fn from_slice(slice: &[$type]) -> Self {
                    assert_eq!(slice.len(), $dim);
                    let mut data = [0; $dim];
                    data.copy_from_slice(slice);
                    Self { data }
                }
                #[inline]
                pub fn dot(self, rhs: Self) -> $type {
                    let mut result = 0;
                    for index in 0..$dim {
                        result += self.data[index] * rhs.data[index];
                    }
                    result
                }
                #[inline]
                pub fn length_squared(self) -> $type {
                    self.dot(self)
                }
                #[inline]
                pub fn length(self) -> f32 {
                    self.data.iter().map(|&component| (component as f64).powi(2)).sum::<f64>().sqrt() as f32
                }
            }
            vector_index!([<$($prefix)? Vec $dim>], $type);
            vector_common_ops!([<$($prefix)? Vec $dim>], $type, $dim);
        }
    };
}

vector_struct!(2, , f32, x, y);
vector_struct!(3, , f32, x, y, z);
vector_struct!(4, , f32, x, y, z, w);
vector_struct!(2, D, f64, x, y);
vector_struct!(3, D, f64, x, y, z);
vector_struct!(4, D, f64, x, y, z, w);
i_vector_struct!(2, I, i32, x, y);
i_vector_struct!(3, I, i32, x, y, z);
i_vector_struct!(4, I, i32, x, y, z, w);
i_vector_struct!(3, U, u32, x, y, z);
i_vector_struct!(4, U, u32, x, y, z, w);
vector_neg!(IVec2);
vector_neg!(IVec3);
vector_neg!(IVec4);
