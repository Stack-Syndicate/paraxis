use std::{
    ops::{Deref, DerefMut},
    sync::{RwLock, RwLockReadGuard, RwLockWriteGuard},
};

use num_traits::Float;

// TODO: Add documentation

#[derive(Debug, Clone, PartialEq)]
pub struct NodeData<D> {
    pub inner: Option<D>,
}
impl<D> Deref for NodeData<D> {
    type Target = Option<D>;
    fn deref(&self) -> &Self::Target {
        &self.inner
    }
}
impl<D> DerefMut for NodeData<D> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.inner
    }
}

#[derive(Debug)]
pub struct Node<P, D> {
    pub position: P,
    pub bounds: Option<(P, P)>,
    pub next: usize,
    pub prev: usize,
    inner: RwLock<NodeData<D>>,
}
impl<P: Clone, D: Clone> Clone for Node<P, D> {
    fn clone(&self) -> Self {
        let inner = self.inner.read().unwrap().inner.clone();
        Self {
            position: self.position.clone(),
            bounds: self.bounds.clone(),
            inner: RwLock::new(NodeData { inner }),
            prev: self.prev,
            next: self.next,
        }
    }
}
impl<P, D> Node<P, D> {
    pub fn new(position: P, data: Option<D>) -> Self {
        Self {
            position,
            bounds: None,
            inner: RwLock::new(NodeData { inner: data }),
            next: usize::MAX,
            prev: usize::MAX,
        }
    }
    pub fn new_bounded(position: P, bounds: (P, P), data: Option<D>) -> Self {
        Self {
            position,
            bounds: Some(bounds),
            inner: RwLock::new(NodeData { inner: data }),
            next: usize::MAX,
            prev: usize::MAX,
        }
    }
    pub fn write(&self) -> RwLockWriteGuard<'_, NodeData<D>> {
        self.inner.write().unwrap()
    }
    pub fn read(&self) -> RwLockReadGuard<'_, NodeData<D>> {
        self.inner.read().unwrap()
    }
}

pub struct Ray<T, const N: usize> {
    pub origin: [T; N],
    pub direction: [T; N],
    pub inv_direction: [T; N],
}
impl<T: Float, const N: usize> Ray<T, N> {
    pub fn new(origin: [T; N], direction: [T; N]) -> Self {
        let mut inv_direction = [T::zero(); N];
        for i in 0..N {
            inv_direction[i] = T::one() / direction[i];
        }
        Self {
            origin,
            direction,
            inv_direction,
        }
    }
}
