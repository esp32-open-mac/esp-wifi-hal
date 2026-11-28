#![no_std]
#![no_main]
use embassy_executor::Spawner;
use esp_backtrace as _;
use esp_wifi_hal::async_driver::AsyncReceive;
use examples::{common_init, embassy_init, wifi_init};

esp_bootloader_esp_idf::esp_app_desc!();
#[esp_hal::main]
async fn main(_spawner: Spawner) {
    let peripherals = common_init();
    embassy_init(peripherals.TIMG0);
    let mut wifi = wifi_init(peripherals.WIFI);
    log::info!("Hello World!");
    wifi.set_filtered_address_types(0, false, false).unwrap();
    loop {
        let received = wifi.receive().await;
        log::info!("received"); 
    }
}
