#![no_std]
#![no_main]
#![doc = include_str!("../../README.md")]

extern crate alloc;

use alloc::{borrow::ToOwned, vec::Vec};

#[cfg(feature = "rknpu")]
pub const CMDLINE: &[&str] = &["/bin/bash", "-c", include_str!("init.sh")];

#[cfg(not(feature = "rknpu"))]
pub const CMDLINE: &[&str] = &["/bin/sh", "-c", include_str!("init-qemu.sh")];

#[unsafe(no_mangle)]
fn main() {
    let args = CMDLINE
        .iter()
        .copied()
        .map(str::to_owned)
        .collect::<Vec<_>>();
    let envs = [];

    starry_kernel::entry::init(&args, &envs);
}
