//! Reference frames and Earth Orientation Parameters.

pub mod eop;
pub mod frames;

pub use eop::{EopData, EopError, EopTable};
pub use frames::{gcrs_to_itrs, itrs_to_geodetic, Geodetic};
