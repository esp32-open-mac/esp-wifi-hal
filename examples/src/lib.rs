//! Test parameters for the individual examples.
#![no_std]

use esp_hal::{
    Blocking,
    peripherals::{FROM_CPU_INTR0, Peripherals, TIMG0, WIFI},
    timer::timg::TimerGroup,
    uart::UartTx,
};
use esp_sync::NonReentrantMutex;
use esp_wifi_hal::prelude::*;
use ieee80211::mac_parser::MACAddress;
use log::info;
use static_cell::StaticCell;

// These are some common defaults.

pub const STA_ADDRESS: [u8; 6] = [0x00, 0x80, 0x41, 0x13, 0x37, 0x42];
pub const AP_ADDRESS: [u8; 6] = [0x00, 0x80, 0x41, 0x13, 0x37, 0x69];

pub const KEY_ID: u8 = 0;
pub const GTK: [u8; 16] = [0xbb; 16];
pub const GTK_KEY_SLOT: usize = 0;
pub const PTK: [u8; 16] = [0xaa; 16];
pub const PTK_KEY_SLOT: usize = 1;

pub struct SharedUartTx {
    inner: &'static NonReentrantMutex<UartTx<'static, Blocking>>,
}
impl SharedUartTx {
    pub const fn new(inner: &'static NonReentrantMutex<UartTx<'static, Blocking>>) -> Self {
        Self { inner }
    }
}
impl embedded_io::ErrorType for SharedUartTx {
    type Error = esp_hal::uart::TxError;
}
impl core::fmt::Write for SharedUartTx {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.inner.with(|uart_tx| uart_tx.write_str(s))
    }
}
impl embedded_io::Write for SharedUartTx {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        self.inner.with(|uart_tx| uart_tx.write(buf))
    }
    fn flush(&mut self) -> Result<(), Self::Error> {
        self.inner.with(UartTx::flush)
    }
}

/// Returns the channel used for testing.
pub fn get_test_channel() -> u8 {
    option_env!("CHANNEL")
        .map(str::parse::<u8>)
        .and_then(Result::ok)
        .unwrap_or(1)
}
/// Utility to print a key.
pub fn print_key<'buf>(key: &[u8; 16], buf: &'buf mut [u8; 32]) -> &'buf str {
    for (key_byte, mut buf_chunk) in key.iter().copied().zip(buf.chunks_mut(2)) {
        use embedded_io::Write;
        let _ = core::write!(buf_chunk, "{key_byte:02x}");
    }
    core::str::from_utf8(buf.as_slice()).unwrap()
}
/// Utility to set and enable the filters.
pub fn setup_filters(wifi: &mut WiFi, ra: [u8; 6], bssid: [u8; 6]) {
    let _ = wifi.set_filter(0, RxFilterBank::ReceiverAddress, ra);
    let _ = wifi.set_filter(0, RxFilterBank::Bssid, bssid);
}
/// Utility to set a key, with some basic parameters.
pub fn insert_key(
    wifi: &mut WiFi,
    key: &[u8; 16],
    key_type: KeyType,
    address: [u8; 6],
    key_slot: usize,
) {
    let cipher_parameters = CipherParameters::Ccmp(AesCipherParameters {
        key: MultiLengthKey::Short(key),
        key_type,
        mfp_enabled: false,
        spp_enabled: false,
    });
    wifi.set_key(key_slot, 0, KEY_ID, address, cipher_parameters)
        .unwrap();
    let mut buf = [0x00u8; 32];
    info!(
        "Using \'{}\' as {} for {}.",
        print_key(key, &mut buf),
        if key_type == KeyType::Group {
            "GTK"
        } else {
            "PTK"
        },
        MACAddress(address)
    );
}
pub fn embassy_init(timg0: TIMG0<'static>) {
    let timg0 = TimerGroup::<'static>::new(timg0);
    esp_rtos::start(timg0.timer0);
}
#[inline(never)]
pub fn wifi_init<'a>(wifi: WIFI<'a>) -> WiFi<'a> {
    static WIFI_RESOURCES: StaticCell<WiFiResources<10>> = StaticCell::new();
    WiFi::new(wifi, WIFI_RESOURCES.init(WiFiResources::new()))
}

#[macro_export]
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        #[unsafe(link_section = "dram2_uninit")]
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.init_with(|| ($val));
        x
    }};
}
