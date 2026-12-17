#![no_std]
#![no_main]
use embassy_executor::Spawner;
use embassy_time::Timer;
use esp_backtrace as _;
use esp_wifi_hal::prelude::*;
use examples::{AP_ADDRESS, embassy_init, mk_static, wifi_init};
use ieee80211::{data_frame::builder::DataFrameBuilder, mac_parser::BROADCAST, scroll::Pwrite};
use log::info;

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    embassy_init(peripherals.TIMG0);
    let mut wifi = wifi_init(peripherals.WIFI);
    let buf = mk_static!([u8; 300], [0x00u8; 300]);
    let written = buf
        .pwrite(
            DataFrameBuilder::new()
                .from_ds()
                .category_data()
                .payload([0x69u8; 5].as_slice())
                .destination_address(BROADCAST)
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
                &TxPlcpParameters::default(),
                &TxMacParameters {
                    wait_for_ack: true,
                    override_seq_num: true,
                    ..Default::default()
                },
                TxErrorBehaviour::Drop,
                HardwareTxQueue::Edcaf(EdcaAccessCategory::Voice),
                &mut buf[..written],
            )
            .unwrap()
            .await;
        match res {
            Ok(_) => info!("TX success"),
            Err(TxError::ChannelAccess(ChannelAccessError::Timeout)) => info!("TX timeout"),
            Err(TxError::ChannelAccess(ChannelAccessError::Collision)) => info!("TX collision"),
            err => info!("{err:?}"),
        }
        Timer::after_millis(500).await;
        wifi.clear_rx_queue();
    }
}
