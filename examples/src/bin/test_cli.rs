#![no_std]
#![no_main]
use core::{
    fmt::Write,
    iter::repeat,
    marker::PhantomData,
    str::{self, FromStr},
};

use alloc::{
    collections::btree_set::BTreeSet,
    string::{String, ToString},
};
use embassy_executor::Spawner;
use embassy_futures::{
    select::{Either, select},
    yield_now,
};
use embassy_time::{Duration, Instant, Ticker};
use esp_backtrace as _;
use esp_hal::{
    Async, Blocking,
    efuse::base_mac_address,
    uart::{Config, RxConfig, Uart, UartRx, UartTx},
};
use esp_sync::NonReentrantMutex;
use esp_wifi_hal::{ll::LowLevelDriver, prelude::*};
use examples::{SharedUartTx, embassy_init, mk_static, wifi_init};
use ieee80211::{
    GenericFrame,
    common::{CapabilitiesInformation, TU},
    element_chain,
    elements::{
        DSSSParameterSetElement, SSIDElement,
        tim::{StaticBitmap, TIMBitmap, TIMElement},
    },
    mac_parser::{BROADCAST, MACAddress},
    match_frames,
    mgmt_frame::{BeaconFrame, ManagementFrameHeader, body::BeaconBody},
    scroll::Pwrite,
    supported_rates,
};
extern crate alloc;
use esp_alloc::{self as _, heap_allocator};

const QUIT_SIGNAL: u8 = b'q';

async fn wait_for_quit(uart_rx: &mut UartRx<'_, Async>) {
    loop {
        let mut buf = [0x0u8];
        let _ = uart_rx.read_async(buf.as_mut_slice()).await;
        if buf[0] == QUIT_SIGNAL {
            break;
        }
    }
}
fn channel_cmd<'a>(
    wifi: &mut WiFi,
    uart0_tx: &mut impl embedded_io::Write,
    mut args: impl Iterator<Item = &'a str> + 'a,
) {
    match args.next() {
        Some("set") => {
            let Some(channel_number) = args.next() else {
                let _ = writeln!(uart0_tx, "Missing argument channel number.");
                return;
            };
            let Ok(channel_number) = channel_number.trim().parse() else {
                let _ = writeln!(uart0_tx, "Argument channel number wasn't a number.");
                return;
            };
            if wifi.set_channel(channel_number).is_ok() {
                let _ = writeln!(
                    uart0_tx,
                    "Successfully switched to channel {channel_number}"
                );
            } else {
                let _ = writeln!(uart0_tx, "Invalid channel {channel_number}.");
            }
        }
        Some("get") => {
            let _ = writeln!(uart0_tx, "Current channel: {}", wifi.get_channel());
        }
        None => {
            let _ = writeln!(uart0_tx, "Missing operand. Valid operands are: set,get");
        }
        Some(operand) => {
            let _ = writeln!(
                uart0_tx,
                "Unknown operand: {operand}, valid operands are: set,get"
            );
        }
    }
}
async fn scan_on_channel(
    wifi: &mut WiFi<'_>,
    uart0_tx: &mut impl embedded_io::Write,
    known_aps: &mut BTreeSet<String>,
) {
    loop {
        let received = wifi.receive().await;
        let mpdu_buffer = received.mpdu_buffer();
        let _ = match_frames! {
            mpdu_buffer,
            beacon_frame = BeaconFrame => {
                let Some(ssid) = beacon_frame.ssid() else {
                    continue;
                };
                if ssid.trim().is_empty() {
                    continue;
                }
                if !known_aps.contains(ssid) {
                    known_aps.insert(ssid.to_string());
                    let _ = writeln!(uart0_tx, "Found AP with SSID: {ssid} on channel: {}", wifi.get_channel());
                }
            }
        };
    }
}
async fn scan_command<'a>(
    wifi: &mut WiFi<'_>,
    uart0_tx: &mut impl embedded_io::Write,
    mut args: impl Iterator<Item = &'a str> + 'a,
) {
    let scanning_mode = match args.next() {
        Some("beacons") => ScanningMode::BeaconsOnly,
        Some("all") => ScanningMode::ManagementAndData,
        _ => {
            let _ = writeln!(uart0_tx, "Invalid scan mode, valid modes are beacons, all.");
            return;
        }
    };
    let _ = wifi.set_scanning_mode(0, scanning_mode);
    let mut known_aps = BTreeSet::new();
    let mode = args.next();
    match mode {
        Some("hop") => {
            let mut hop_interval = Ticker::every(Duration::from_millis(200));
            let mut hop_sequence = repeat(1..=14).flatten();
            loop {
                if let Either::First(_) = select(
                    hop_interval.next(),
                    scan_on_channel(wifi, uart0_tx, &mut known_aps),
                )
                .await
                {
                    let _ = wifi.set_channel(hop_sequence.next().unwrap());
                }
                yield_now().await;
            }
        }
        None => scan_on_channel(wifi, uart0_tx, &mut known_aps).await,
        Some(operand) => {
            let _ = writeln!(
                uart0_tx,
                "Unknown operand: {operand}, valid operands are: hop"
            );
        }
    }
}
async fn beacon_command<'a>(
    wifi: &mut WiFi<'_>,
    uart0_tx: &mut impl embedded_io::Write,
    mut args: impl Iterator<Item = &'a str> + 'a,
) {
    let Some(ssid) = args.next() else {
        let _ = writeln!(uart0_tx, "Missing SSID.");
        return;
    };
    let channel_number = if let Some(channel_number) = args.next() {
        let Ok(channel_number) = channel_number.parse() else {
            let _ = writeln!(uart0_tx, "Channel number wasn't a number.");
            return;
        };
        if wifi.set_channel(channel_number).is_err() {
            let _ = writeln!(uart0_tx, "Invalid channel number {channel_number}");
            return;
        }
        channel_number
    } else {
        wifi.get_channel()
    };
    let _ = writeln!(
        uart0_tx,
        "Transmitting beacons with SSID: {ssid} on channel {channel_number}."
    );
    let mac_address = MACAddress::new(base_mac_address().as_bytes().try_into().unwrap());
    let mut beacon_template = BeaconFrame {
        header: ManagementFrameHeader {
            bssid: mac_address,
            transmitter_address: mac_address,
            receiver_address: BROADCAST,
            ..Default::default()
        },
        body: BeaconBody {
            capabilities_info: CapabilitiesInformation::new().with_is_ess(true),
            timestamp: 0,
            beacon_interval: 100,
            elements: element_chain! {
                SSIDElement::new(ssid).unwrap(),
                supported_rates![
                        1 B,
                        2 B,
                        5.5 B,
                        11 B,
                        6,
                        9,
                        12,
                        18
                    ],
                DSSSParameterSetElement {
                    current_channel: channel_number,
                },
                TIMElement {
                    dtim_count: 1,
                    dtim_period: 2,
                    bitmap: None::<TIMBitmap<StaticBitmap>>,
                    _phantom: PhantomData
                }
            },
            _phantom: PhantomData,
        },
    };
    let start_timestamp = Instant::now();
    let mut beacon_interval = Ticker::every(Duration::from_micros(100 * TU.as_micros() as u64));
    for i in 0.. {
        let mut buf = [0x00; 200];
        beacon_template.body.timestamp = start_timestamp.elapsed().as_micros();
        beacon_template.elements.next.next.next.inner.dtim_count = i % 2;
        let written = buf.pwrite(beacon_template, 0).unwrap();
        wifi.transmit_oneshot(
            1,
            &TxPlcpParameters {
                rate: TxPhyRate::Ht(HtRate::new(7, true, false).unwrap()),
                ..Default::default()
            },
            &TxMacParameters {
                override_seq_num: true,
                ..Default::default()
            },
            HardwareTxQueue::Beacon,
            &mut buf[..written],
        )
        .unwrap()
        .await
        .unwrap();
        beacon_interval.next().await;
    }
}
fn dump_command(wifi: &mut WiFi, uart0_tx: &mut impl embedded_io::Write) {
    let _ = writeln!(uart0_tx, "Current channel: {}", wifi.get_channel());
    #[cfg(feature = "esp32")]
    {
        unsafe extern "C" {
            fn ram_phy_get_noisefloor() -> i32;
        }
        let nf_qdbm = unsafe { ram_phy_get_noisefloor() };
        let decimal_nf = (nf_qdbm & 0b11) * 25;
        let integer_nf = (nf_qdbm & !0b11) / 4;
        let _ = writeln!(uart0_tx, "Noise floor: {integer_nf}.{decimal_nf} dBm");
    }
}
fn parse_mac(mac_str: &str) -> Option<MACAddress> {
    let mut mac = [0x00u8; 6];
    let mut octet_iter = mac_str
        .split(':')
        .map(|octet| u8::from_str_radix(octet, 0x10).ok());
    for octet in mac.iter_mut() {
        *octet = octet_iter.next()??;
    }
    Some(MACAddress::new(mac))
}
fn parse_interface(
    interface: Option<&str>,
    uart0_tx: &mut impl embedded_io::Write,
) -> Option<usize> {
    match interface.map(str::parse::<usize>) {
        Some(Ok(interface)) if WiFi::validate_interface(interface).is_ok() => Some(interface),
        _ => {
            let _ = writeln!(
                uart0_tx,
                "Expected argument [interface], valid banks are 0-{}",
                INTERFACE_COUNT
            );
            None
        }
    }
}
fn filter_command<'a>(
    wifi: &mut WiFi,
    uart0_tx: &mut impl embedded_io::Write,
    mut args: impl Iterator<Item = &'a str> + 'a,
) {
    let bank = match args.next() {
        Some("BSSID") => RxFilterBank::Bssid,
        Some("RA") => RxFilterBank::ReceiverAddress,
        _ => {
            let _ = writeln!(
                uart0_tx,
                "Expected argument [bank], valid banks are BSSID, RA"
            );
            return;
        }
    };
    let Some(interface) = parse_interface(args.next(), uart0_tx) else {
        return;
    };
    match args.next() {
        Some("set") => {
            let Some(mac_address) = args.next() else {
                let _ = writeln!(uart0_tx, "A MAC address is required.");
                return;
            };
            let Some(mac_address) = parse_mac(mac_address) else {
                let _ = writeln!(uart0_tx, "The provided MAC address was invalid.");
                return;
            };
            let _ = wifi.set_filter(interface, bank, *mac_address);
        }
        Some("clear") => {
            let _ = wifi.clear_filter(interface, bank);
        }
        None => {
            let _ = writeln!(uart0_tx, "Missing operand, valid operands are: set,clear");
        }
        Some(operand) => {
            let _ = writeln!(
                uart0_tx,
                "Invalid operand {operand}, valid operands are: set,clear"
            );
        }
    }
}
async fn sniff_command(
    wifi: &mut WiFi<'_>,
    uart0_tx: &mut impl embedded_io::Write,
    mut args: impl Iterator<Item = &str> + '_,
) {
    wifi.clear_rx_queue();
    if args.next() == Some("all") {
        unsafe {
            wifi.ll_driver_ref()
                .set_filtered_address_types(3, false, false);
            wifi.ll_driver_ref()
                .set_control_frame_filter(3, &ControlFrameFilterConfig::all());

            wifi.set_filter_bssid_check(3, false).unwrap();
        }
    }
    loop {
        let received = wifi.receive().await;
        let mut interfaces = [0; 4];
        let if_count = received
            .interface_iterator()
            .enumerate()
            .map(|(i, interface)| interfaces[i] = interface)
            .count();

        let buffer = received.mpdu_buffer();

        let Ok(generic_frame) = GenericFrame::new(buffer, false) else {
            continue;
        };
        let Some(phy_rate) = received.phy_rate() else {
            continue;
        };
        let _ = write!(
            uart0_tx,
            "RSSI: {:03} dBm RX end state: {} Airtime: {} ns Interfaces: {:?} PHY Rate: {:?} Mbit/s Address 1: {}",
            received.rssi(),
            received.rx_state(),
            phy_rate.airtime(received.unpadded_buffer_len()),
            &interfaces[..if_count],
            phy_rate.data_rate() / 1_000_000,
            generic_frame.address_1()
        );
        if let Some(address_2) = generic_frame.address_2() {
            let _ = write!(uart0_tx, " Address 2: {address_2}");
            if let Some(address_3) = generic_frame.address_3() {
                let _ = write!(uart0_tx, " Address 3: {address_3}");
            }
        }
        let _ = writeln!(
            uart0_tx,
            " Type: {:?}",
            generic_frame.frame_control_field().frame_type()
        );
    }
}
fn scanning_mode_command<'a>(
    wifi: &mut WiFi,
    uart0_tx: &mut impl embedded_io::Write,
    mut args: impl Iterator<Item = &'a str> + 'a,
) {
    let Some(interface) = parse_interface(args.next(), uart0_tx) else {
        let _ = writeln!(uart0_tx, "Expected interface 0-3");
        return;
    };
    let scanning_mode = match args.next() {
        Some("management_and_data") => ScanningMode::ManagementAndData,
        Some("beacons_only") => ScanningMode::BeaconsOnly,
        Some("disabled") => ScanningMode::Disabled,
        _ => {
            let _ = writeln!(
                uart0_tx,
                "Expected argument [management_and_data|beacons_only|disabled]."
            );
            return;
        }
    };
    let _ = wifi.set_scanning_mode(interface, scanning_mode);
}
async fn s_pol_command<'a>(
    _wifi: &mut WiFi<'_>,
    uart0_tx: &mut impl embedded_io::Write,
    mut args: impl Iterator<Item = &'a str> + 'a,
) {
    let Some(interface) = args.next() else {
        let _ = writeln!(uart0_tx, "Missing interface parameter.");
        return;
    };
    let Ok(interface) = interface.parse::<usize>() else {
        let _ = writeln!(uart0_tx, "Couldn't parse interface.");
        return;
    };
    if WiFi::validate_interface(interface).is_err() {
        let _ = writeln!(uart0_tx, "Invalid interface.");
        return;
    }
    let Some(rx_policy) = args.next() else {
        let _ = writeln!(uart0_tx, "Missing RX policy parameter.");
        return;
    };
    let Ok(rx_policy) = u32::from_str_radix(rx_policy, 16) else {
        let _ = writeln!(uart0_tx, "Couldn't parse RX policy.");
        return;
    };
    let regs = unsafe { LowLevelDriver::<()>::regs() };
    let _ = writeln!(
        uart0_tx,
        "Previous RX policy: {:#08x}",
        regs.filter_control(interface).read().bits()
    );
    let _ = regs
        .filter_control(interface)
        .write(|w| unsafe { w.bits(rx_policy) });
    let _ = writeln!(uart0_tx, "New RX policy: {rx_policy:#08x}");
}
#[derive(PartialEq, Eq)]
enum MemoryOperation {
    Read,
    Write,
    And,
    Or,
    Xor,
}
impl FromStr for MemoryOperation {
    type Err = ();
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Ok(match s {
            "r" => Self::Read,
            "w" => Self::Write,
            "&" => Self::And,
            "|" => Self::Or,
            // I hate typing ^
            "x" => Self::Xor,
            _ => return Err(()),
        })
    }
}
fn m_mod<'a>(uart0_tx: &mut impl embedded_io::Write, mut args: impl Iterator<Item = &'a str> + 'a) {
    let Some(operation) = args.next() else {
        let _ = writeln!(uart0_tx, "Missing operation.");
        return;
    };
    let Ok(operation) = MemoryOperation::from_str(operation) else {
        let _ = writeln!(uart0_tx, "Invalid operation.");
        return;
    };
    let Some(offset_or_address) = args.next() else {
        let _ = writeln!(uart0_tx, "Missing offset from peripheral.");
        return;
    };
    let address = if let Some(address) = offset_or_address.strip_prefix('r') {
        let Ok(offset) = usize::from_str_radix(address, 16) else {
            let _ = writeln!(uart0_tx, "Invalid offset.");
            return;
        };
        if offset & 0b11 != 0 {
            let _ = writeln!(uart0_tx, "Misaligned offset.");
            return;
        }
        unsafe { esp_hal::peripherals::WIFI::PTR.byte_add(offset) as *mut u32 }
    } else {
        let Ok(address) = usize::from_str_radix(offset_or_address, 16) else {
            let _ = writeln!(uart0_tx, "Invalid address.");
            return;
        };
        if !address.is_multiple_of(4) {
            let _ = writeln!(uart0_tx, "Unaligned load.");
            return;
        }
        address as *mut u32
    };
    let previous = unsafe { address.read_volatile() };
    if operation == MemoryOperation::Read {
        let _ = writeln!(uart0_tx, "Read {address:08x?}:{previous:08x}");
        return;
    }

    let Some(value) = args.next() else {
        let _ = writeln!(uart0_tx, "Missing value.");
        return;
    };
    let maybe_stripped_value = value.strip_prefix("!");
    let invert_value = maybe_stripped_value.is_some();
    let Ok(mut value) = u32::from_str_radix(maybe_stripped_value.unwrap_or(value), 16) else {
        let _ = writeln!(uart0_tx, "Invalid value.");
        return;
    };
    if invert_value {
        value = !value;
    }
    let new_value = match operation {
        MemoryOperation::Read => unreachable!(),
        MemoryOperation::Write => value,
        MemoryOperation::And => previous & value,
        MemoryOperation::Or => previous | value,
        MemoryOperation::Xor => previous ^ value,
    };
    unsafe {
        address.write_volatile(new_value);
    }
    let _ = writeln!(uart0_tx, "{address:08x?}:{new_value:08x}");
}
async fn run_command<'a>(
    wifi: &mut WiFi<'_>,
    uart0_tx: &mut impl embedded_io::Write,
    command: &str,
    args: impl Iterator<Item = &'a str> + 'a,
) {
    match command.trim() {
        "help" => {
            let _ = writeln!(
                uart0_tx,
                "\
                ESP32-OPEN-MAC TEST CLI\n\n\
                Enter the command you wish to execute and hit enter.\n\
                If you want to terminate the currently executing command type 'q'.\n\n\
                Available commands:\n\n\
                channel [get|set] <CHANNEL_NUMBER> - Get or set the current channel.\n\
                scan [all|beacons] [hop] - Look for available access points.\n\
                beacon [SSID] <CHANNEL_NUMBER> - Transmit a beacon every 100 TUs.\n\
                dump - Dump status information.\n\
                filter [BSSID|RA] [0-3] [set|clear] <FILTER_ADDRESS> - Set filter status.\n\
                sniff [all] - Logs frames with rough info.\n\
                scanning_mode INTERFACE [management_and_data|beacons_only|disabled] - Set the scanning mode.\n\
                s_pol INTERFACE REGISTER_VALUE - Set the RX policy register for the given interface. \n\
                m_mod [r|w|&|||x] ADDRESS_OR_OFFSET <VALUE> - Modify raw memory. If you prefix the address with an `r`, it will be treated as an offset relative to the Wi-Fi peripheral base.
            "
            );
        }
        "channel" => {
            channel_cmd(wifi, uart0_tx, args);
        }
        "scan" => {
            scan_command(wifi, uart0_tx, args).await;
        }
        "beacon" => {
            beacon_command(wifi, uart0_tx, args).await;
        }
        "dump" => {
            dump_command(wifi, uart0_tx);
        }
        "filter" => {
            filter_command(wifi, uart0_tx, args);
        }
        "sniff" => sniff_command(wifi, uart0_tx, args).await,
        "scanning_mode" => scanning_mode_command(wifi, uart0_tx, args),
        "s_pol" => s_pol_command(wifi, uart0_tx, args).await,
        "m_mod" => m_mod(uart0_tx, args),
        _ => {
            let _ = writeln!(uart0_tx, "Unknown command {command}");
        }
    }
}
/*
fn find_last_codepoint(bytes: &[u8]) -> usize {
    for (i, byte) in bytes.iter().enumerate().rev() {
        if !check_bit!(*byte, bit!(7)) {
            return i;
        }
    }
    0
}
*/
esp_bootloader_esp_idf::esp_app_desc!();
#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    heap_allocator!(size: 32 * 1024);

    let peripherals = esp_hal::init(esp_hal::Config::default());
    embassy_init(peripherals.TIMG0);
    let mut wifi = wifi_init(peripherals.WIFI);

    #[cfg(feature = "esp32")]
    let (rx_pin, tx_pin) = (peripherals.GPIO3, peripherals.GPIO1);
    #[cfg(feature = "esp32s2")]
    let (rx_pin, tx_pin) = (peripherals.GPIO44, peripherals.GPIO43);

    let (uart0_rx, uart0_tx) = Uart::new(
        peripherals.UART0,
        Config::default().with_rx(RxConfig::default().with_fifo_full_threshold(64)),
    )
    .unwrap()
    .with_rx(rx_pin)
    .with_tx(tx_pin)
    .split();
    let mut uart0_rx = uart0_rx.into_async();
    let uart0_tx_mutex = mk_static!(
        NonReentrantMutex<UartTx<'static, Blocking>>,
        NonReentrantMutex::new(uart0_tx)
    );
    esp_log::init(mk_static!(SharedUartTx, SharedUartTx::new(uart0_tx_mutex)));
    let mut uart0_tx = SharedUartTx::new(uart0_tx_mutex);
    let _ = writeln!(&mut uart0_tx, "READY");

    let _ = <SharedUartTx as embedded_io::Write>::flush(&mut uart0_tx);

    loop {
        let _ = write!(&mut uart0_tx, "> ");
        let mut buf = [0x00u8; 0xff];
        let mut current_offset = 0;
        loop {
            let Ok(received) = uart0_rx.read_async(&mut buf[current_offset..]).await else {
                break;
            };
            match &buf[current_offset..][..received] {
                // Prevent the user from going up or down.
                b"\x1b[A" | b"\x1b[B" => continue,
                // Handle the user hitting enter.
                b"\x0d" => {
                    let _ = writeln!(uart0_tx,);
                    break;
                }
                _ => {}
            }
            // Increase the offset.
            current_offset += received;
            if current_offset > buf.len() {
                let _ = writeln!(&mut uart0_tx, "Command length exceed buffer limit.");
                break;
            }
            // Handle backspaces.
            if buf[current_offset - 1] == 0x08 {
                if current_offset == 1 {
                    current_offset = 0;
                } else {
                    current_offset -= received + 1;
                    let _ = uart0_tx.write_str("\x08\x1bd \x08");
                }
                continue;
            }
            // Return the new data to the console.
            let _ = <SharedUartTx as embedded_io::Write>::write(
                &mut uart0_tx,
                &buf[(current_offset - received)..current_offset],
            );
        }
        let mut cmd_with_args = str::from_utf8(&buf[..current_offset])
            .unwrap()
            .split_whitespace();
        let Some(cmd) = cmd_with_args.next() else {
            continue;
        };
        select(
            wait_for_quit(&mut uart0_rx),
            run_command(&mut wifi, &mut uart0_tx, cmd, cmd_with_args),
        )
        .await;
    }
}
