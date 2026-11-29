#![no_std]
#![no_main]

pub mod ads1256;
mod ads1256_settings;
pub mod ble;
mod capture_control;
mod capture_stream;
mod command_rx;
pub mod isr_capture;
pub mod network;
pub mod stream;

#[macro_export]
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write(($val));
        x
    }};
}
