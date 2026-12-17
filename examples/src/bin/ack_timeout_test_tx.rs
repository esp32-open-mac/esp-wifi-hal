//! This tests, whether the timeout parameter actually configures the ACK timeout, by transmitting
//! an ACK in software well after one SIFS, so the default value would cause an ACK timeout.
//! SPOILER: It does...
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::Timer;
use esp_backtrace as _;
use esp_wifi_hal::prelude::*;
use examples::{
    AP_ADDRESS, STA_ADDRESS, embassy_init, get_test_channel, mk_static, setup_filters, wifi_init,
};
use ieee80211::{data_frame::builder::DataFrameBuilder, scroll::Pwrite};
use log::info;
esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    embassy_init(peripherals.TIMG0);
    let mut wifi = wifi_init(peripherals.WIFI);

    let _ = wifi.set_channel(get_test_channel());
    setup_filters(&mut wifi, AP_ADDRESS, AP_ADDRESS);

    let buf = mk_static!([u8; 1600], [0x00u8; 1600]);
    let written = buf
        .pwrite(
            DataFrameBuilder::new()
                .from_ds()
                .category_data()
                .payload([0x69u8; 5].as_slice())
                .destination_address(STA_ADDRESS.into())
                .source_address(AP_ADDRESS.into())
                .bssid(AP_ADDRESS.into())
                .build(),
            0,
        )
        .unwrap();
    loop {
        let res = wifi
            .transmit(
                0,
                &TxPlcpParameters {
                    rate: HrDsssRate::new(2, false).unwrap().into(),
                    ..Default::default()
                },
                &TxMacParameters {
                    wait_for_ack: true,
                    ..Default::default()
                },
                TxErrorBehaviour::RetryUntil(7.try_into().unwrap()),
                EdcaAccessCategory::Video.into(),
                &mut buf[..written],
            )
            .unwrap()
            .await;
        if let Err(err) = res {
            info!("TX error: {err:?}");
        } else {
            info!("Ack arrived in time.");
        }
        Timer::after_millis(500).await;
        wifi.clear_rx_queue();
    }
}
