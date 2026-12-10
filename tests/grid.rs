use paraxis::common::{errors::ParaxisError, traits::Grid};
use paraxis::containers::grid::{ContinuousGrid, DenseGrid, SparseGrid};

#[test]
fn continuous_grid_basics() {
    let mut grid = ContinuousGrid::<[f32; 2], i32>::new(&[4.0, 4.0]).unwrap();

    let a = [1.25, 2.5];
    let b = [1.0, 2.001];

    grid.insert(10, &a).unwrap();
    grid.insert(20, &b).unwrap();
    grid.insert(99, &a).unwrap();

    assert_eq!(grid.read(&a).unwrap().inner, Some(10));
    assert_eq!(grid.read(&b).unwrap().inner, Some(20));

    grid.write(&a).unwrap().inner = Some(42);
    assert_eq!(grid.read(&a).unwrap().inner, Some(42));

    assert!(matches!(
        ContinuousGrid::<[f32; 2], i32>::new(&[-1.0, 2.0]),
        Err(ParaxisError::NegativeSize)
    ));
}

#[test]
fn dense_grid_basics() {
    let mut grid = DenseGrid::<[i32; 2], i32>::new(&[2, 3]).unwrap();

    // Every position exists and starts empty.
    for x in 0..2 {
        for y in 0..3 {
            assert_eq!(grid.read(&[x, y]).unwrap().inner, None);
        }
    }

    let position = [1, 2];

    grid.insert(10, &position).unwrap();
    assert_eq!(grid.read(&position).unwrap().inner, Some(10));

    grid.insert(20, &position).unwrap();
    assert_eq!(grid.read(&position).unwrap().inner, Some(20));

    grid.write(&position).unwrap().inner = Some(42);
    assert_eq!(grid.read(&position).unwrap().inner, Some(42));

    assert!(matches!(
        DenseGrid::<[i32; 2], i32>::new(&[-1, 2]),
        Err(ParaxisError::NegativeSize)
    ));
}

#[test]
fn sparse_grid_basics() {
    let mut grid = SparseGrid::<[i32; 2], i32>::new(&[4, 4]).unwrap();

    let a = [1, 2];
    let b = [1, 3];

    assert!(matches!(grid.get(&a), Err(ParaxisError::UnintNode)));

    grid.insert(10, &a).unwrap();
    grid.insert(20, &b).unwrap();

    assert_eq!(grid.read(&a).unwrap().inner, Some(10));
    assert_eq!(grid.read(&b).unwrap().inner, Some(20));

    grid.insert(99, &a).unwrap();
    assert_eq!(grid.read(&a).unwrap().inner, Some(99));

    grid.write(&b).unwrap().inner = Some(42);
    assert_eq!(grid.read(&b).unwrap().inner, Some(42));

    assert!(matches!(
        SparseGrid::<[i32; 2], i32>::new(&[-1, 2]),
        Err(ParaxisError::NegativeSize)
    ));
}

#[test]
fn grid_bounds_are_half_open() {
    let continuous = ContinuousGrid::<[f32; 2], i32>::new(&[2.0, 3.0]).unwrap();
    let dense = DenseGrid::<[i32; 2], i32>::new(&[2, 3]).unwrap();
    let sparse = SparseGrid::<[i32; 2], i32>::new(&[2, 3]).unwrap();

    assert!(continuous.in_grid_bounds(&[0.0, 0.0]));
    assert!(continuous.in_grid_bounds(&[1.999, 2.999]));
    assert!(!continuous.in_grid_bounds(&[-0.001, 0.0]));
    assert!(!continuous.in_grid_bounds(&[2.0, 0.0]));

    assert!(dense.in_grid_bounds(&[0, 0]));
    assert!(dense.in_grid_bounds(&[1, 2]));
    assert!(!dense.in_grid_bounds(&[-1, 0]));
    assert!(!dense.in_grid_bounds(&[2, 0]));
    assert!(!dense.in_grid_bounds(&[0, 3]));

    assert!(sparse.in_grid_bounds(&[0, 0]));
    assert!(sparse.in_grid_bounds(&[1, 2]));
    assert!(!sparse.in_grid_bounds(&[-1, 0]));
    assert!(!sparse.in_grid_bounds(&[2, 0]));
    assert!(!sparse.in_grid_bounds(&[0, 3]));
}

#[test]
fn remove_returns_node_and_clears_value() {
    let position = [1, 2];

    let mut dense = DenseGrid::<[i32; 2], i32>::new(&[4, 4]).unwrap();
    dense.insert(42, &position).unwrap();

    let removed = dense.remove(&position).unwrap();
    assert_eq!(removed.read().inner, Some(42));
    assert_eq!(dense.read(&position).unwrap().inner, None);

    let mut sparse = SparseGrid::<[i32; 2], i32>::new(&[4, 4]).unwrap();
    sparse.insert(42, &position).unwrap();

    let removed = sparse.remove(&position).unwrap();
    assert_eq!(removed.read().inner, Some(42));
    assert_eq!(sparse.read(&position).unwrap().inner, None);

    let mut continuous = ContinuousGrid::<[f32; 2], i32>::new(&[4.0, 4.0]).unwrap();
    let position = [1.0, 2.0];
    continuous.insert(42, &position).unwrap();

    let removed = continuous.remove(&position).unwrap();
    assert_eq!(removed.read().inner, Some(42));
    assert_eq!(continuous.read(&position).unwrap().inner, None);
}

#[test]
fn out_of_bounds_operations_return_errors() {
    let position = [4, 1];

    let mut dense = DenseGrid::<[i32; 2], i32>::new(&[4, 4]).unwrap();
    let mut sparse = SparseGrid::<[i32; 2], i32>::new(&[4, 4]).unwrap();

    assert!(matches!(
        dense.insert(1, &position),
        Err(ParaxisError::OutOfBounds)
    ));
    assert!(matches!(
        dense.get(&position),
        Err(ParaxisError::OutOfBounds)
    ));
    assert!(matches!(
        dense.remove(&position),
        Err(ParaxisError::OutOfBounds)
    ));

    assert!(matches!(
        sparse.insert(1, &position),
        Err(ParaxisError::OutOfBounds)
    ));
    assert!(matches!(
        sparse.get(&position),
        Err(ParaxisError::OutOfBounds)
    ));
    assert!(matches!(
        sparse.remove(&position),
        Err(ParaxisError::OutOfBounds)
    ));

    let mut continuous = ContinuousGrid::<[f32; 2], i32>::new(&[4.0, 4.0]).unwrap();
    let position = [4.0, 1.0];

    assert!(matches!(
        continuous.insert(1, &position),
        Err(ParaxisError::OutOfBounds)
    ));
    assert!(matches!(
        continuous.get(&position),
        Err(ParaxisError::OutOfBounds)
    ));
    assert!(matches!(
        continuous.remove(&position),
        Err(ParaxisError::OutOfBounds)
    ));
}
