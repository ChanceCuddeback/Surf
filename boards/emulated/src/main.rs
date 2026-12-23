//! Runs riders on an emulated Cortex-M4F and checks what a computer cannot show. See the README.
#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(target_os = "none")]
mod chip;
#[cfg(target_os = "none")]
mod clock;

#[cfg(target_os = "none")]
use chip::interrupt;

#[cfg(not(target_os = "none"))]
fn main() {
    println!("This is for a chip. Use `cargo run --release --target thumbv7em-none-eabihf`.");
}
