use thiserror::Error;

// TODO: Make a better Error type

#[derive(Error, Debug)]
pub enum ParaxisError {
    #[error("Sizes cannot be negative")]
    NegativeSize,
    #[error("Position out of bounds")]
    OutOfBounds,
    #[error("Uninitialised node")]
    UnintNode,
    #[error("Invalid subdivision count")]
    InvalidSubdivisions,
}
