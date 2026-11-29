//! Стенд одного канала ADC1. Диагностика выводится между окнами измерения.
#![no_std]
#![no_main]

use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::analog::adc::{
    Adc,
    AdcConfig,
    Attenuation,
};
use esp_hal::time::{
    Duration,
    Instant,
};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let mut config = AdcConfig::new();
    let mut input = config.enable_pin(peripherals.GPIO3, Attenuation::_0dB);
    let mut adc = Adc::new(peripherals.ADC1, config).expect("ADC1 GPIO3");

    loop {
        let mut samples = 0u32;
        let mut errors = 0u32;
        let mut minimum = u16::MAX;
        let mut maximum = 0;
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(1) {
            match adc.read_oneshot(&mut input) {
                Ok(raw) => {
                    samples += 1;
                    minimum = minimum.min(raw);
                    maximum = maximum.max(raw);
                }
                Err(nb::Error::WouldBlock) => {}
                Err(nb::Error::Other(_)) => errors += 1,
            }
        }
        let elapsed_us = start.elapsed().as_micros();
        if samples == 0 {
            println!(
                "ADC1 GPIO3: samples=0 errors={} elapsed_us={}",
                errors, elapsed_us
            );
        } else {
            println!(
                "ADC1 GPIO3: samples={} elapsed_us={} SPS={} min={} max={} errors={}",
                samples,
                elapsed_us,
                u64::from(samples) * 1_000_000 / elapsed_us,
                minimum,
                maximum,
                errors
            );
        }
    }
}
