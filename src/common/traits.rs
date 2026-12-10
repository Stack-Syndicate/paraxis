use std::sync::{RwLockReadGuard, RwLockWriteGuard};

use crate::common::{
    errors::ParaxisError,
    structs::{Node, NodeData},
};

// TODO: Add documentation

pub trait Grid<P, D> {
    fn new(size: &P) -> Result<Self, ParaxisError>
    where
        Self: Sized;
    fn insert(&mut self, data: D, position: &P) -> Result<(), ParaxisError>;
    fn remove(&mut self, position: &P) -> Result<Node<P, D>, ParaxisError>;
    fn get(&self, position: &P) -> Result<&Node<P, D>, ParaxisError>;
    fn get_mut(&mut self, position: &P) -> Result<&mut Node<P, D>, ParaxisError>;
    fn read(&self, position: &P) -> Result<RwLockReadGuard<'_, NodeData<D>>, ParaxisError>;
    fn write(&self, position: &P) -> Result<RwLockWriteGuard<'_, NodeData<D>>, ParaxisError>;
    fn in_grid_bounds(&self, position: &P) -> bool;
}

pub trait Tree<N, P, D> {
    fn new(raw_data: Vec<(P, D)>) -> Self;
    fn add(&mut self, position: &P, data: D);
    fn rebalance(&mut self);
    fn k_nearest_neighbours(&self, position: &P, k: usize) -> Result<Vec<&N>, ParaxisError>;
}
