//! The logging facade of `osc_servo_core::log`, re-exported so call sites
//! use `crate::log::*`.

pub use osc_servo_core::log::{debug, error, info, trace, warn};
