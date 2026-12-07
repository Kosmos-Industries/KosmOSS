//! KosmOSS: a 6-DOF spacecraft simulation and GNC (guidance, navigation and control) stack.
//!
//! The crate is organised by domain:
//!
//! - [`physics`]: gravity, drag, attitude dynamics and the coupled equations of motion
//! - [`integrators`]: numerical integrators (fixed-step RK4)
//! - [`gnc`]: guidance laws and attitude controllers
//! - [`fsm`]: the spacecraft operational-mode state machine
//! - [`coordinates`]: reference frames and Earth Orientation Parameters
//! - [`mission`]: the end-to-end mission scenario that ties everything together

pub mod constants;
pub mod coordinates;
pub mod fsm;
pub mod gnc;
pub mod integrators;
pub mod mission;
pub mod models;
pub mod numerics;
pub mod physics;
