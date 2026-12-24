#![no_std]
#![no_main]
use embassy_executor::Spawner;
use esp_backtrace as _;
use examples::{embassy_init, wifi_init};

esp_bootloader_esp_idf::esp_app_desc!();
#[esp_hal::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    embassy_init(peripherals.TIMG0);
    let _wifi = wifi_init(peripherals.WIFI);
}
