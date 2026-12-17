#![no_std]
#![no_main]
use embassy_executor::Spawner;
use embassy_time::Timer;
use esp_backtrace as _;
use esp_wifi_hal::prelude::*;
use examples::{
    AP_ADDRESS, GTK, GTK_KEY_SLOT, PTK, PTK_KEY_SLOT, STA_ADDRESS, embassy_init, get_test_channel,
    insert_key, setup_filters, wifi_init,
};

use ieee80211::{
    crypto::{CryptoHeader, MicState},
    data_frame::{DataFrame, builder::DataFrameBuilder},
    mac_parser::MACAddress,
    scroll::Pwrite,
};
use log::info;

const PAYLOAD: &[u8] = &[0x69; 2];

const GROUP_ADDRESSED_TEMPLATE: DataFrame<'static, &[u8]> = DataFrameBuilder::new()
    .from_ds()
    .protected()
    .category_data()
    .payload(PAYLOAD)
    .destination_address(MACAddress([0x01, 0x00, 0x5e, 0x00, 0x00, 0x16]))
    .source_address(MACAddress(AP_ADDRESS))
    .bssid(MACAddress(AP_ADDRESS))
    .build();
const PAIRWISE_TEMPLATE: DataFrame<'static, &[u8]> = DataFrameBuilder::new()
    .from_ds()
    .protected()
    .category_data()
    .payload(PAYLOAD)
    .destination_address(MACAddress(STA_ADDRESS))
    .source_address(MACAddress(AP_ADDRESS))
    .bssid(MACAddress(AP_ADDRESS))
    .build();

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    embassy_init(peripherals.TIMG0);
    let mut wifi = wifi_init(peripherals.WIFI);

    info!("TX");
    let _ = wifi.set_channel(get_test_channel());
    setup_filters(&mut wifi, AP_ADDRESS, AP_ADDRESS);

    insert_key(&mut wifi, &GTK, KeyType::Group, AP_ADDRESS, GTK_KEY_SLOT);
    insert_key(
        &mut wifi,
        &PTK,
        KeyType::Pairwise,
        STA_ADDRESS,
        PTK_KEY_SLOT,
    );

    for pn in 0.. {
        let (frame, key_slot) = if pn % 2 == 0 {
            (GROUP_ADDRESSED_TEMPLATE, GTK_KEY_SLOT)
        } else {
            (PAIRWISE_TEMPLATE, PTK_KEY_SLOT)
        };
        let frame = frame.crypto_wrap(CryptoHeader::new(pn, 0).unwrap(), MicState::Short);
        let mut buf = [0x00u8; 300];
        let len = buf.pwrite(frame, 0).unwrap();
        let _ = wifi
            .transmit_oneshot(
                0,
                &TxPlcpParameters::default(),
                &TxMacParameters {
                    wait_for_ack: true,
                    override_seq_num: true,
                    key_slot_index: Some(key_slot as u8),
                    ..Default::default()
                },
                EdcaAccessCategory::DEFAULT_MANAGEMENT_QUEUE,
                &mut buf[..len],
            )
            .unwrap()
            .await;
        Timer::after_secs(1).await;
    }
}
