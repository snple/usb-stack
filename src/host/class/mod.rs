//! The classes that drive a device through the host stack.
//!
//! This mirrors [`crate::device::class`], which holds the classes that serve a
//! host instead.
//!
//! | Class | Interface |
//! |---|---|
//! | [`hid::Keyboard`] | HID boot-protocol keyboard |
//! | [`hub::Hub`] | USB 2.0 hub |

pub mod hid;
pub mod hub;
