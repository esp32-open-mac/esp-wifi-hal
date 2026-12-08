use core::{cell::RefCell, num::NonZeroUsize, ops::Range, pin::Pin};
use futures_util::{FutureExt, future::Fuse};
use portable_atomic::{AtomicU8, AtomicU16, Ordering};

use crate::{
    async_driver::private::{
        AsyncTransmitExt, HasDmaList, NonExhaustive, ReceiveFutureInternal, TransmitFutureInternal,
        TransmitRetryFutureInternal,
    },
    borrowed_buffer::BorrowedBuffer,
    crypto::CipherParameters,
    dma_list::DmaBufferSlab,
    ll::{
        ChannelAccessError, ControlFrameFilterConfig, HardwareTxQueue, HardwareTxQueueStatus,
        INTERFACE_COUNT, KEY_SLOT_COUNT, KeySlotParameters, LowLevelDriver, LowLevelDriverRef,
        MacProtocolError, RxFilterBank, WiFiInterrupt,
    },
    rates::TxPhyRate,
};
use embassy_sync::blocking_mutex;
use esp_hal::{
    dma::{DmaDescriptor, Owner},
    handler,
    peripherals::WIFI,
    ram,
};
use macro_bits::{bit, check_bit};

use crate::{
    DefaultRawMutex,
    dma_list::DmaList,
    sync::{HardwareTxResultSignal, SignalQueue},
};

#[handler]
#[cfg_attr(feature = "isr_in_ram", ram)]
fn mac_handler() {
    let ll_driver = unsafe { LowLevelDriverRef::conjure() };
    let cause = unsafe { ll_driver.get_and_clear_mac_interrupt_cause() };
    if cause.is_empty() {
        return;
    }
    #[cfg(esp32)]
    if cause.watchdog_panic() {
        use crate::ffi::wdev_process_panic_watchdog;
        #[cfg(feature = "wdt_debug")]
        error!("Wi-Fi watchdog panic!");
        // Bandaid solution, until we have mapped the relevant registers.
        unsafe {
            wdev_process_panic_watchdog();
        }
    }
    critical_section::with(|cs| {
        if cause.rx() {
            WIFI_RX_SIGNAL_QUEUE.put(cs);
        }
        let process_queue_closure = |queue: HardwareTxQueue, tx_queue_status| {
            HARDWARE_TX_RESULT_SIGNALS[queue.hardware_slot()].signal(cs, tx_queue_status);
            if tx_queue_status.is_err() {
                ll_driver.set_tx_queue_status(queue, HardwareTxQueueStatus::Disabled);
            }
        };
        if cause.tx_success() {
            let tx_queue_status = Ok(());
            ll_driver.process_tx_status(tx_queue_status, process_queue_closure);
        }
        if cause.tx_timeout() {
            let tx_queue_status = Err(ChannelAccessError::Timeout);
            ll_driver.process_tx_status(tx_queue_status, process_queue_closure);
        }
        if cause.tx_collision() {
            let tx_queue_status = Err(ChannelAccessError::Collision);
            ll_driver.process_tx_status(tx_queue_status, process_queue_closure);
        }
    })
}
#[cfg(pwr_interrupt_present)]
#[cfg_attr(feature = "isr_in_ram", ram)]
fn pwr_handler() {
    let _cause = unsafe { LowLevelDriverRef::conjure().get_and_clear_pwr_interrupt_cause() };
    // We don't do anything yet.
}

/// Tracks the number of frames, that are still in the RX queue.
static WIFI_RX_SIGNAL_QUEUE: SignalQueue = SignalQueue::new();

/// These are for knowing, when transmission has finished, and with which result.
static HARDWARE_TX_RESULT_SIGNALS: [HardwareTxResultSignal; 5] =
    [const { HardwareTxResultSignal::new() }; 5];

// We run tx_pwctrl_background every four transmissions.
static FRAMES_SINCE_LAST_TXPWR_CTRL: AtomicU8 = AtomicU8::new(0);

const RX_BUFFER_SIZE: usize = 1600;

/// Resources for the Wi-Fi peripheral.
///
/// `BUFFER_COUNT` has to be at least 2.
pub struct WiFiResources<const RX_BUFFER_COUNT: usize> {
    /// Slab of DMA buffers and descriptors.
    buffer_slab: DmaBufferSlab<RX_BUFFER_COUNT, RX_BUFFER_SIZE>,
    /// Storage for the DMA list.
    dma_list: Option<blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>>>,
    /// Storage for the LL driver.
    ll_driver: Option<LowLevelDriver>,
    /// DMA descriptors for all TX slots.
    tx_dma_descriptors: Option<[DmaDescriptor; 5]>,
}
impl<const RX_BUFFER_COUNT: usize> WiFiResources<RX_BUFFER_COUNT> {
    /// Create new DMA resources.
    pub const fn new() -> Self {
        assert!(RX_BUFFER_COUNT >= 2, "BUFFER_COUNT has to be >= 2.");
        Self {
            buffer_slab: DmaBufferSlab::new(),
            dma_list: None,
            ll_driver: None,
            tx_dma_descriptors: None,
        }
    }
    /// Initialize the DMA resources.
    ///
    /// SAFETY:
    /// You must ensure, that this is only called once, and that everything that is returned is
    /// used only while the resources are still alive.
    pub(crate) unsafe fn init(
        &mut self,
        ll_driver: LowLevelDriver,
    ) -> (
        &blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>>,
        LowLevelDriverRef<'_>,
        &mut [DmaDescriptor; 5],
    ) {
        let (base_ptr, last_ptr) = unsafe {
            core::mem::transmute::<
                &mut DmaBufferSlab<RX_BUFFER_COUNT, RX_BUFFER_SIZE>,
                &'static mut DmaBufferSlab<RX_BUFFER_COUNT, RX_BUFFER_SIZE>,
            >(&mut self.buffer_slab)
            .init()
        };
        let ll_driver = self.ll_driver.insert(ll_driver);
        // # Safety
        // The DMA list is guaranteed to have the same lifetime as the LL driver, since they're
        // both contained in the [WiFiResources] struct, so they'll have the same lifetime.
        // This just avoids self referential structs.
        let dma_list = self
            .dma_list
            .insert(blocking_mutex::Mutex::new(RefCell::new(DmaList::new(
                base_ptr,
                last_ptr,
                // # Safety
                // We initialized the LL driver a few lines above, and the DMA list won't
                // outlive the driver. Thus the invariants are upheld.
                unsafe { LowLevelDriverRef::conjure() },
            ))));
        let tx_dma_descriptors = self.tx_dma_descriptors.insert([DmaDescriptor::EMPTY; 5]);
        (dma_list, ll_driver.get_ref(), tx_dma_descriptors)
    }
}

impl<const BUFFER_COUNT: usize> Default for WiFiResources<BUFFER_COUNT> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
/// This determines what frames bypass the RX filter.
pub enum ScanningMode {
    #[default]
    /// No frames can bypass the MAC filter.
    Disabled,
    /// Only beacons and probe response frames bypass the MAC filter.
    BeaconsOnly,
    /// Management and data frames bypass the MAC filter.
    ManagementAndData,
}

/// A trait giving access to the [LowLevelDriverRef] of a struct.
pub trait HasLowLevelDriver {
    /// Get the [LowLevelDriverRef].
    ///
    /// # Safety
    /// Honestly, here be dragons. Use this at your own risk. This is only intended for debugging
    /// or pushing the hardware beyond, what we implement. Read the docs of the [LowLevelDriver]
    /// carefully, if you want a shot at sleeping soundly when using this.
    ///
    /// (The author would like to note, that he also managed to shoot himself in the foot numerous
    /// times, with the LL driver.)
    unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'_>;

    /// Get the current MAC time.
    fn mac_time(&self) -> esp_hal::time::Instant {
        // # Safety
        // The LL driver will be alive for 'res, which is at least as long, as the existance of
        // this struct.
        unsafe { self.ll_driver_ref() }.mac_time()
    }

    /// Returns the current channel.
    fn get_channel(&self) -> u8 {
        CURRENT_CHANNEL.load(Ordering::Relaxed)
    }
}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
/// Errors related to the crypto APIs.
pub enum CryptoError {
    /// The interface, key slot or key ID were out of bounds.
    OutOfBounds,
    /// The multicast bit of the MAC address was set.
    MulticastBitSet,
}
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
/// The requested channel is invalid.
pub struct InvalidChannelError;
/// Provides control over the channel.
pub trait ChannelControl: HasLowLevelDriver {
    /// Set the channel on which to operate.
    ///
    /// NOTE: This uses the proprietary blob.
    ///
    /// It also accepts channel 14, which is only allowed in Japan with the DSSS PHY. However, the
    /// word "allowed" is used very deliberately here. Make of that what you will...
    fn set_channel(&mut self, channel_number: u8) -> Result<(), InvalidChannelError> {
        if !(1..=14).contains(&channel_number) {
            return Err(InvalidChannelError);
        }
        trace!("Changing channel to {}.", channel_number);
        unsafe { self.ll_driver_ref() }.set_channel(channel_number);
        CURRENT_CHANNEL.store(channel_number, Ordering::Relaxed);
        Ok(())
    }
}
/// Provides control over hardware key slots.
pub trait CryptoControl: HasLowLevelDriver {
    /// Check if the key slot is active.
    ///
    /// If `key_slot` is larger than or equal to [KEY_SLOT_COUNT], an error will be returned.
    fn key_slot_in_use(&self, key_slot: usize) -> Result<bool, OutOfBounds> {
        WiFi::validate_key_slot(key_slot)
            .map(|_| unsafe { self.ll_driver_ref() }.key_slot_enabled(key_slot))
    }
    /// Set a cryptographic key.
    ///
    /// This is equivalent to MLME-SETKEYS.request with one key descriptor.
    /// An error will be returned, if the key slot, key ID or interface are out of bounds, or the
    /// address is multicast. If the key slot is currently in use, this will overwrite the current
    /// entry.
    fn set_key(
        &mut self,
        key_slot: usize,
        interface: usize,
        key_id: u8,
        address: [u8; 6],
        cipher_parameters: CipherParameters<'_>,
    ) -> Result<(), CryptoError> {
        // If anyone wonders about all of the asserts here, I got bored and optimized the shit out
        // of this function. Sadly the compiler still fails to prove some other stuff.

        let key = cipher_parameters.key();

        let ll_driver = unsafe { self.ll_driver_ref() };

        WiFi::validate_key_slot(key_slot).map_err(|_| CryptoError::OutOfBounds)?;
        WiFi::validate_interface(interface).map_err(|_| CryptoError::OutOfBounds)?;
        if key_id >= 4 {
            return Err(CryptoError::OutOfBounds);
        }

        if check_bit!(address[0], bit!(0)) {
            return Err(CryptoError::MulticastBitSet);
        }

        ll_driver.set_key_slot_parameters(
            key_slot,
            &KeySlotParameters {
                address,
                key_id,
                interface: interface as u8,
                pairwise: cipher_parameters.is_pairwise(),
                group: cipher_parameters.is_group(),
                algorithm: cipher_parameters.algorithm(),
                wep_104: cipher_parameters.is_wep_104(),
            },
        );
        ll_driver.set_key(key_slot, key);
        ll_driver.set_key_slot_enable(key_slot, true);

        let (protect_management_frames, protect_signaling_and_payload) =
            if let Some(aes_cipher_parameters) = cipher_parameters.aes_cipher_parameters() {
                (
                    aes_cipher_parameters.mfp_enabled,
                    aes_cipher_parameters.spp_enabled,
                )
            } else {
                (false, false)
            };
        ll_driver.set_interface_crypto_parameters(
            interface,
            protect_management_frames,
            protect_signaling_and_payload,
            cipher_parameters.is_aead(),
        );
        // Currently, we do not support WAPI. What a shame...
        ll_driver.set_sms4_status(false);

        Ok(())
    }
    /// Delete a cryptographic key.
    ///
    /// This is equivalent to MLME-DELETEKEYS.request with one key descriptor.
    fn delete_key(&mut self, key_slot: usize) -> Result<(), OutOfBounds> {
        WiFi::validate_key_slot(key_slot).map(|_| {
            let ll_driver = unsafe { self.ll_driver_ref() };
            ll_driver.set_key_slot_enable(key_slot, false);
            ll_driver.clear_key_slot(key_slot);
        })
    }
    /// Dump the entire contents of a key slot.
    fn dump_key_slot(&self, key_slot: usize) -> Result<(), OutOfBounds> {
        WiFi::validate_key_slot(key_slot)?;

        let wifi = WIFI::regs();
        let crypto_key_slot = wifi.crypto_key_slot(key_slot);

        let mut key_bytes = [0x00u8; 32];
        for (buffer_chunk, key_word) in key_bytes
            .chunks_mut(4)
            .zip(crypto_key_slot.key_value_iter())
        {
            buffer_chunk.copy_from_slice(key_word.read().bits().to_le_bytes().as_slice());
        }
        let mut address = [0x00u8; 6];
        address[..4].copy_from_slice(
            crypto_key_slot
                .addr_low()
                .read()
                .bits()
                .to_le_bytes()
                .as_slice(),
        );
        address[4..].copy_from_slice(
            crypto_key_slot
                .addr_high()
                .read()
                .addr()
                .bits()
                .to_le_bytes()
                .as_slice(),
        );

        let control = crypto_key_slot.addr_high().read().bits() >> 16;

        cfg_select! {
            feature = "defmt" => {
                info!(
                    "Key Slot: {} Address: {=[u8]:02x} Key: {=[u8]:02x} Control Reg: {:04x}",
                    key_slot, address, key_bytes, control
                );
            }
            _ => {
                info!(
                    "Key Slot: {} Address: {:02x?} Key: {:02x?} Control Reg: {:04x}",
                    key_slot, address, key_bytes, control
                );
            }
        }

        Ok(())
    }
    /// Dump the values of the crypto control registers.
    fn dump_crypto_config(&self) {
        let wifi = WIFI::regs();
        for (i, interface_crypto_control) in wifi
            .crypto_control()
            .interface_crypto_control_iter()
            .enumerate()
        {
            info!(
                "Interface: {} Crypto Control Reg: {:08x}",
                i,
                interface_crypto_control.read().bits()
            );
        }
        info!(
            "General Crypto Control Reg: {:08x}",
            wifi.crypto_control().general_crypto_control().read().bits()
        );
        let mut enabled_key_slots = [0x00u8; 32];
        let enabled_slot_count = wifi
            .crypto_control()
            .crypto_key_slot_state()
            .read()
            .key_slot_enable_iter()
            .enumerate()
            .filter_map(|(i, enabled)| enabled.bit().then_some(i))
            .zip(enabled_key_slots.iter_mut())
            .map(|(key_slot, k)| *k = key_slot as u8)
            .count();
        info!(
            "Enabled Key Slots: {:?}",
            &enabled_key_slots[..enabled_slot_count]
        );
    }
}
/// Controls the cryptographic hardware of the Wi-Fi peripheral.
pub struct CryptoController<'res> {
    /// The low level driver.
    ll_driver: LowLevelDriverRef<'res>,
}
impl<'res> HasLowLevelDriver for CryptoController<'res> {
    unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'res> {
        self.ll_driver
    }
}
impl CryptoControl for CryptoController<'_> {}

/// Controls the filtering of a single RX interface.
pub struct RxInterfaceController<'res> {
    /// The low level driver.
    ll_driver: LowLevelDriverRef<'res>,
    /// The RX interface this corresponds to.
    interface: usize,
}
impl RxInterfaceController<'_> {
    /// Specifiy whether the BSSID is checked or not.
    ///
    /// This is used to control a special behaviour of the hardware. If the RA filter is enabled,
    /// but the BSSID is disabled, it will assume that `BSSID == RA`. However setting this to
    /// `false` will stop this behaviour.
    pub fn set_filter_bssid_check(&self, enabled: bool) {
        self.ll_driver
            .set_bssid_check_enable(self.interface, enabled);
    }
    /// Configure a filter.
    ///
    /// This will default the mask to an all ones mask, and enable the filter.
    pub fn set_filter(&self, filter_bank: RxFilterBank, address: [u8; 6]) {
        self.ll_driver
            .set_filter_address(self.interface, filter_bank, &address);
        self.ll_driver
            .set_filter_mask(self.interface, filter_bank, &[0xff; 6]);
        self.ll_driver
            .set_filter_enable(self.interface, filter_bank, true);
    }
    /// Override the mask of a filter.
    ///
    /// This doesn't check, if the filter is actually enabled.
    pub fn override_filter_mask(&self, filter_bank: RxFilterBank, mask: [u8; 6]) {
        self.ll_driver
            .set_filter_mask(self.interface, filter_bank, &mask)
    }

    /// Clear and disable a filter for a bank.
    ///
    /// This will return the filter into its default state.
    pub fn clear_filter(&self, filter_bank: RxFilterBank) {
        self.ll_driver.clear_filter(self.interface, filter_bank);
    }
    /// Enable or disable scanning mode.
    pub fn set_scanning_mode(&self, scanning_mode: ScanningMode) {
        self.ll_driver.set_scanning_mode_parameters(
            self.interface,
            scanning_mode == ScanningMode::BeaconsOnly,
            scanning_mode == ScanningMode::ManagementAndData,
        );
    }
    /// Set the type of addresses that should be filtered.
    ///
    /// If an address type is unfiltered, frames with RAs matching that address type will pass the
    /// filter unconditionally. Otherwise the frame will be filtered as usual.
    pub fn set_filtered_address_types(&self, unicast: bool, multicast: bool) {
        self.ll_driver
            .set_filtered_address_types(self.interface, unicast, multicast);
    }
    /// Configure which control frames pass the filter.
    pub fn set_control_frame_filter(&self, config: &ControlFrameFilterConfig) {
        self.ll_driver
            .set_control_frame_filter(self.interface, config);
    }
    /// Get the index of the RX interface, this is associated with.
    pub const fn interface(&self) -> usize {
        self.interface
    }
}
impl HasLowLevelDriver for RxInterfaceController<'_> {
    unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'_> {
        self.ll_driver
    }
}

/// The channel, we're currently on.
///
/// We initialize this to one, as we also go to channel one during init, so this is valid the first
/// time it's accessed.
static CURRENT_CHANNEL: AtomicU8 = AtomicU8::new(1);

/// Controls all characeristics of the Wi-Fi peripheral, that can't reasonably be split up.
pub struct ChannelController<'res> {
    ll_driver: LowLevelDriverRef<'res>,
}
impl HasLowLevelDriver for ChannelController<'_> {
    unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'_> {
        self.ll_driver
    }
}
impl ChannelControl for ChannelController<'_> {}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
/// What should be done, if an error occurs, while transmitting.
pub enum TxErrorBehaviour<'a> {
    /// Retry as many times, as specified.
    ///
    /// With the same rate.
    RetryUntil(NonZeroUsize),
    /// Retry with the specified rates.
    ///
    /// Rate control algorithms like this.
    MultiRateRetry(&'a [TxPhyRate]),
    /// Drop the MPDU.
    #[default]
    Drop,
}
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
/// Physical Layer Convergence Protocol (PLCP) parameters
///
/// These parameters influence actual physical parameters of the transmission, like the data rate
/// or medium access.
pub struct TxPlcpParameters {
    /// The transmission data rate.
    pub rate: TxPhyRate,
    /// Requires using `..Default::default()` initialization, to ensure future backwards
    /// compatibility.
    pub _ne: NonExhaustive,
}
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
/// Parameters to override Enhance Distributed Channel Access (EDCA) defaults.
pub struct EdcaParameters {
    /// Range of allowed contention window exponents.
    ///
    /// The default is `4..=10`, which is equal to a minimum CW of 15 and a maximum of 1023.
    pub contention_window_exponent_range: Option<Range<u8>>,
    /// Override the queue default AIFSN.
    pub aifsn: Option<u8>,
}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
/// How to handle RTS
pub enum RtsStrategy {
    #[default]
    /// The driver decides when to use RTS/CTS.
    ///
    /// Effectively, RTS/CTS get used for unicast frames only.
    DriverControlled,
    /// Forcefully enable or disable RTS/CTS.
    Forced(bool),
}
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
/// Parameters for the MAC.
///
/// These parameters control the MAC peripherals handling of the frame, like wait-for-ACK, frame
/// encryption, transmission retries etc.
pub struct TxMacParameters {
    /// Which key slot should be used for encrypting the transmission.
    ///
    /// If the frame shouldn't be encrypted set this to [None].
    pub key_slot_index: Option<u8>,
    /// Is an ACK expected for the transmission.
    ///
    /// The ACK is expected to be addressed to the interface specified during transmission.
    pub wait_for_ack: bool,
    /// How to handle RTS/CTS protection.
    ///
    /// Usually you do not have to touch this.
    pub rts_strategy: RtsStrategy,
    /// Should the sequence number be replaced, with one tracked by the driver.
    ///
    /// Usually you want this to be enabled, however it's not the default, as it may not be the
    /// expected behaviour for the driver to change your buffers.
    ///
    /// NOTE: This will change the buffer!
    pub override_seq_num: bool,
    /// Parameters for Enhance Distributed Channel Access (EDCA).
    ///
    /// Under normal circumstances, you should never have to deviate from the default here.
    pub edca_parameters: EdcaParameters,
    /// Requires using `..Default::default()` initialization, to ensure future backwards
    /// compatibility.
    pub _ne: NonExhaustive,
}

/// Endpoint for a hardware transmit queue.
///
/// This allows you to transmit frames on the queue this corresponds to.
pub struct TxQueueEndpoint<'res> {
    ll_driver: LowLevelDriverRef<'res>,
    /// The hardware TX queue corresponding to this endpoint.
    queue: HardwareTxQueue,
    /// TX DMA descriptor used for the slot.
    dma_descriptor: &'res mut DmaDescriptor,
}
impl TxQueueEndpoint<'_> {
    /// Transmit a frame.
    ///
    /// Returns the amount of retries.
    ///
    /// The buffer doesn't need to have room for an FCS, even though the hardware requires this.
    /// This limitation is bypassed, by just adding 4 to the length passed to the hardware, since
    /// we're 99% sure, the hardware never reads those bytes.
    /// The reason a mutable reference is required, is because for retransmissions, we need to set
    /// an extra bit in the FCS flags and may have to override the sequence number. This also
    /// means, that the buffer will be different afterwards.
    ///
    /// You must set a [TxErrorBehaviour], so the driver knows what to do in case of a TX error.
    /// The advantage of using this instead of bit banging a higher layer fix is, that we don't
    /// have to reacquire a TX slot every time TX fails.
    pub fn transmit<'a>(
        &'a mut self,
        interface: usize,
        plcp_parameters: &'a TxPlcpParameters,
        mac_parameters: &'a TxMacParameters,
        error_behaviour: TxErrorBehaviour<'a>,
        mpdu_buf: &'a mut [u8],
    ) -> Result<TransmitRetryFuture<'a>, TxValidationError> {
        self.ll_driver.transmit_with_retry(
            interface,
            plcp_parameters,
            mac_parameters,
            error_behaviour,
            self.queue,
            Pin::new(self.dma_descriptor),
            mpdu_buf,
        )
    }
    /// Transmit a frame and don't attempt to retransmit it.
    ///
    /// Unlike [Self::transmit], this will only try to transmit the frame once, and start the
    /// transmission, before the future is returned. This makes it more suited for transmitting
    /// frames in "real-time", since the time difference, between calling [Self::transmit_oneshot]
    /// and the hardware being configured with the frame, is very small and close to constant. The
    /// asynchronous part solely performs the waiting.
    pub fn transmit_oneshot<'a>(
        &'a mut self,
        interface: usize,
        plcp_parameters: &'a TxPlcpParameters,
        mac_parameters: &'a TxMacParameters,
        mpdu_buf: &'a mut [u8],
    ) -> Result<TransmitFuture<'a>, TxValidationError> {
        self.ll_driver.transmit_oneshot(
            interface,
            plcp_parameters,
            mac_parameters,
            self.queue,
            Pin::new(self.dma_descriptor),
            mpdu_buf,
        )
    }
    /// The hardware TX queue, to which this endpoint responds.
    pub const fn hardware_tx_queue(&self) -> HardwareTxQueue {
        self.queue
    }
}
impl HasLowLevelDriver for TxQueueEndpoint<'_> {
    unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'_> {
        self.ll_driver
    }
}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
/// Errors that can occur in the context of transmissions.
pub enum TxError {
    /// Errors related to accessing the channel in the first place.
    ChannelAccess(ChannelAccessError),
    /// Errors with the protocol of the MAC.
    MacProtocol(MacProtocolError),
}
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
/// Errors that occur when validating TX parameters.
pub enum TxValidationError {
    /// The provided buffer is too short.
    ///
    /// NOTE: This can happen, if you want to transmit a control frame, but enable
    /// [TxMacParameters::override_seq_num], since control frames do not have a sequence number.
    BufferTooShort,
    /// The provided key slot is disabled.
    DisabledKeySlot,
    /// The provided interface or key slot is out of bounds.
    OutOfBounds,
    /// The provided EDCA parameters were invalid.
    ///
    /// Currently this only happens, if [EdcaParameters::contention_window_exponent_range] is empty.
    InvalidEdcaParameters,
}
/// The current sequence number tracked by the driver.
static CURRENT_SEQUENCE_NUMBER: AtomicU16 = AtomicU16::new(0);

/// Fused future for transmit without retry.
pub type TransmitFuture<'a> = Fuse<TransmitFutureInternal<'a>>;
/// Fused future for transmit with retry.
pub type TransmitRetryFuture<'a> = Fuse<TransmitRetryFutureInternal<'a>>;

#[derive(Clone, Copy, Debug)]
pub(crate) struct ExtractedParameters {
    duration: u16,
    is_unicast: bool,
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct EdcaTxParameters {
    aifsn: u8,
    backoff_slots: u16,
}
/// Transmit a frame and wait for the transmission to be completed.
///
/// No retransmissions are performed here.
fn transmit_raw<'a>(
    ll_driver: LowLevelDriverRef<'a>,
    interface: usize,
    rate: TxPhyRate,
    mac_parameters: &TxMacParameters,
    queue: HardwareTxQueue,
    dma_descriptor: Pin<&DmaDescriptor>,
    extracted_parameters: ExtractedParameters,
    edca_tx_parameters: EdcaTxParameters,
) -> TransmitFuture<'a> {
    // Resetting the signal before TX is required, because if a previous transmission
    // finished, but the future was dropped, the signal wouldn't be reset. This causes
    // the future returned by this invocation to finish early.
    critical_section::with(|cs| HARDWARE_TX_RESULT_SIGNALS[queue.hardware_slot()].reset(cs));

    // To setup a frame for transmission, we have to do a few things with the hardware.
    // 1. Configure channel access parameters, like the medium access timeout (unsure), as
    //    well as the number of AIFS and backoff slots.
    // 2. Give it a pointer to our DMA descriptor.
    // 3. Give it a bunch of parameters, like data rate, frame length, interface, key slot
    //    and whether it should wait for an ACK.
    // 4. Optionally configure parameters for HT frames. (This will need to be extended for
    //    HE and VHT.)

    let rts_enabled = if let RtsStrategy::Forced(rts_enabled) = mac_parameters.rts_strategy {
        rts_enabled
    } else {
        extracted_parameters.is_unicast
    };

    ll_driver.set_channel_access_parameters(
        queue,
        10,
        edca_tx_parameters.backoff_slots as usize,
        edca_tx_parameters.aifsn as usize,
    );
    ll_driver.set_plcp0(
        queue,
        dma_descriptor,
        mac_parameters.wait_for_ack,
        rts_enabled,
    );
    ll_driver.set_plcp1(
        queue,
        rate,
        dma_descriptor.len(),
        interface,
        mac_parameters.key_slot_index,
    );
    ll_driver.set_plcp2(queue);
    ll_driver.set_duration(queue, extracted_parameters.duration);

    if let TxPhyRate::Ht(ht_rate) = rate {
        ll_driver.set_ht_parameters(queue, ht_rate, dma_descriptor.len());
    }

    ll_driver.start_tx_queue(queue);

    // This weird construction ensures, that the transmission gets setup and started
    // basically in real-time, and only the waiting is actually done in async.
    TransmitFutureInternal::new(queue, ll_driver)
}
fn reconfigure_rate(
    ll_driver: LowLevelDriverRef<'_>,
    queue: HardwareTxQueue,
    rate: TxPhyRate,
    dma_len: usize,
) {
    ll_driver.modify_plcp1_rate(queue, rate);
    if let TxPhyRate::Ht(ht_rate) = rate {
        ll_driver.set_ht_parameters(queue, ht_rate, dma_len);
    }
}
/// Extract some necessary parameters from the frame.
fn extract_frame_parameters(
    ll_driver: LowLevelDriverRef<'_>,
    interface: usize,
    mac_parameters: &TxMacParameters,
    mpdu_buf: &mut [u8],
) -> Result<ExtractedParameters, TxValidationError> {
    if mpdu_buf.len() < 4 {
        return Err(TxValidationError::BufferTooShort);
    }
    let duration = u16::from_le_bytes(mpdu_buf[2..4].try_into().unwrap());
    // Checks the first bit of the destination MAC address.
    let is_unicast = mpdu_buf[4] & 1 == 0;

    if mac_parameters.override_seq_num {
        let seq_num = CURRENT_SEQUENCE_NUMBER.fetch_add(1, Ordering::Relaxed);
        if let Some(sequence_number) = mpdu_buf.get_mut(22..24) {
            sequence_number.copy_from_slice((seq_num << 4).to_le_bytes().as_slice());
        } else {
            return Err(TxValidationError::BufferTooShort);
        }
    }
    if let Some(key_slot_index) = mac_parameters.key_slot_index {
        WiFi::validate_key_slot(key_slot_index as usize)
            .map_err(|_| TxValidationError::OutOfBounds)?;
        if !ll_driver.key_slot_enabled(key_slot_index as usize) {
            return Err(TxValidationError::DisabledKeySlot);
        }
    }
    WiFi::validate_interface(interface).map_err(|_| TxValidationError::OutOfBounds)?;

    Ok(ExtractedParameters {
        duration,
        is_unicast,
    })
}
fn prepare_dma_descriptor_for_tx(mpdu_buf: &mut [u8], dma_descriptor: &mut DmaDescriptor) {
    // Attach length for FCS.
    let frame_length = mpdu_buf.len() + 4;

    // We create and pin the DMA descriptor on the stack.
    dma_descriptor.set_size(frame_length);
    dma_descriptor.set_length(frame_length);
    dma_descriptor.set_owner(Owner::Dma);
    dma_descriptor.set_suc_eof(true);
    dma_descriptor.buffer = mpdu_buf.as_mut_ptr();
}
fn is_rx_frame_valid(dma_descriptor: &mut DmaDescriptor) -> bool {
    let dma_len = dma_descriptor.len();
    // Just to be safe.
    if RX_BUFFER_SIZE < dma_len
        || !dma_descriptor.buffer.is_aligned()
        || dma_len < BorrowedBuffer::RX_CONTROL_HEADER_LENGTH
    {
        return false;
    }

    // SAFETY: We validated, that the buffer has enough space for an RX header, and that the pointer is aligned.
    let raw_header = unsafe {
        (dma_descriptor.buffer as *mut crate::esp_wifi_sys::include::wifi_pkt_rx_ctrl_t).as_ref()
    };
    if let Some(raw_header) = raw_header {
        // This is ok, because the length of the MIC and FCS, which are removed by the HW, are shorter,
        // than the RX control header.
        if raw_header.sig_len() as usize >= dma_len {
            return false;
        }
    } else {
        return false;
    }

    true
}
// Access to the DMA list, shouldn't really be public.
mod private {
    use core::{
        cell::RefCell, future::Future, num::NonZeroUsize, ops::DerefMut, pin::Pin, ptr::null_mut,
        sync::atomic::Ordering, task::Poll,
    };

    use embassy_sync::blocking_mutex;
    use esp_hal::dma::{DmaDescriptor, Owner};
    use futures_util::FutureExt;
    use macro_bits::bit;

    use crate::{
        DefaultRawMutex,
        async_driver::{
            EdcaTxParameters, FRAMES_SINCE_LAST_TXPWR_CTRL, HARDWARE_TX_RESULT_SIGNALS,
            HasLowLevelDriver, TransmitFuture, TransmitRetryFuture, TxError, TxMacParameters,
            TxPlcpParameters, TxValidationError, WIFI_RX_SIGNAL_QUEUE, extract_frame_parameters,
            is_rx_frame_valid, prepare_dma_descriptor_for_tx, reconfigure_rate, transmit_raw,
        },
        borrowed_buffer::BorrowedBuffer,
        dma_list::DmaList,
        edca::EdcaContentionState,
        ll::{HardwareTxQueue, LowLevelDriver, LowLevelDriverRef, MacProtocolError},
        prelude::TxErrorBehaviour,
    };

    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
    /// Forces a struct to be initialized with `..Default::default()`.
    pub struct NonExhaustive;

    /// Grants access to the DMA list.
    pub trait HasDmaList<'res> {
        /// Get the DMA list.
        fn dma_list_ref(&self) -> &'res blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>>;
    }
    #[must_use = "futures do nothing unless you `.await` or poll them"]
    /// Unfused future for transmit without retry.
    pub struct TransmitFutureInternal<'a> {
        queue: HardwareTxQueue,
        ll_driver: LowLevelDriverRef<'a>,
    }
    impl<'a> TransmitFutureInternal<'a> {
        /// Create a [RawTransmitFuture].
        ///
        /// Note that this implicitly fuses the future.
        pub fn new(queue: HardwareTxQueue, ll_driver: LowLevelDriverRef<'a>) -> TransmitFuture<'a> {
            (Self { queue, ll_driver }).fuse()
        }
    }
    impl Future for TransmitFutureInternal<'_> {
        type Output = Result<(), TxError>;
        #[cfg_attr(
            all(feature = "never_inline_poll", not(feature = "poll_in_ram")),
            inline(never)
        )]
        #[cfg_attr(feature = "poll_in_ram", esp_hal::ram)]
        fn poll(
            self: Pin<&mut Self>,
            cx: &mut core::task::Context<'_>,
        ) -> core::task::Poll<Self::Output> {
            // We poll the signal and then handle any errors that may arise.
            let Poll::Ready(result) = critical_section::with(|cs| {
                HARDWARE_TX_RESULT_SIGNALS[self.queue.hardware_slot()].poll(cs, cx)
            }) else {
                return Poll::Pending;
            };

            if let Err(error) = result {
                return Poll::Ready(Err(TxError::ChannelAccess(error)));
            }
            // We should only run power control, if the TX actually happened.
            if FRAMES_SINCE_LAST_TXPWR_CTRL.fetch_add(1, Ordering::Relaxed) == 4 {
                self.ll_driver.run_power_control();
                FRAMES_SINCE_LAST_TXPWR_CTRL.store(0, Ordering::Relaxed);
            }

            Poll::Ready(
                self.ll_driver
                    .get_tx_mac_protocol_result(self.queue)
                    .map_err(TxError::MacProtocol),
            )
        }
    }
    impl Drop for TransmitFutureInternal<'_> {
        fn drop(&mut self) {
            self.ll_driver.tx_done(self.queue);
            critical_section::with(|cs| {
                HARDWARE_TX_RESULT_SIGNALS[self.queue.hardware_slot()].reset(cs);
            });
        }
    }
    #[must_use = "futures do nothing unless you `.await` or poll them"]
    /// Unfused future for handling retransmissions.
    ///
    /// The first attempt will have already started, when this future is constructed.
    /// Subsequent attempts only change the data rate and backoff slots, while the remaining
    /// parameters are left in the registers.
    pub struct TransmitRetryFutureInternal<'a> {
        /// Queue for the transmission.
        queue: HardwareTxQueue,
        /// DMA descriptor for the buffer.
        dma_descriptor: Pin<&'a mut DmaDescriptor>,
        /// State of EDCA contention.
        ///
        /// This actually matters for retransmissions, whereas it only serves
        /// as a fancy RNG for oneshot transmissions.
        edca_contention_state: Option<EdcaContentionState>,
        /// What to do in case transmission fails.
        error_behaviour: TxErrorBehaviour<'a>,
        /// How often the transmissions was already attempted.
        ///
        /// Starts at one, as this future is constructed after initiating the first transmission.
        attempts: u8,

        /// Future for the current transmit attempt.
        current_tx_future: TransmitFuture<'a>,

        ll_driver: LowLevelDriverRef<'a>,
    }
    impl<'a> TransmitRetryFutureInternal<'a> {
        /// Create a new [TransmitRetryFuture].
        pub fn new(
            ll_driver: LowLevelDriverRef<'a>,
            queue: HardwareTxQueue,
            dma_descriptor: Pin<&'a mut DmaDescriptor>,
            edca_contention_state: Option<EdcaContentionState>,
            error_behaviour: TxErrorBehaviour<'a>,
            current_tx_future: TransmitFuture<'a>,
        ) -> TransmitRetryFuture<'a> {
            Self {
                queue,
                dma_descriptor,
                edca_contention_state,
                error_behaviour,
                attempts: 1,
                current_tx_future,
                ll_driver,
            }
            .fuse()
        }
        /// Get the buffer associated with the DMA descriptor.
        ///
        /// # Safety
        /// [DmaDescriptor::buffer] has to be a valid aligned pointer to a buffer
        /// that is not otherwise aliased. Ownership of the buffer must be with the CPU.
        unsafe fn buffer(&mut self) -> &mut [u8] {
            unsafe {
                core::slice::from_raw_parts_mut(
                    self.dma_descriptor.buffer,
                    self.dma_descriptor.size(),
                )
            }
        }
    }
    impl Future for TransmitRetryFutureInternal<'_> {
        type Output = Result<u8, TxError>;
        #[cfg_attr(
            all(feature = "never_inline_poll", not(feature = "poll_in_ram")),
            inline(never)
        )]
        #[cfg_attr(feature = "poll_in_ram", esp_hal::ram)]
        fn poll(mut self: Pin<&mut Self>, cx: &mut core::task::Context<'_>) -> Poll<Self::Output> {
            let Poll::Ready(result) = self.current_tx_future.poll_unpin(cx) else {
                return Poll::Pending;
            };
            self.attempts += 1;
            // Take ownership of the buffer from the DMA engine.
            self.dma_descriptor.set_owner(Owner::Cpu);

            // The transmit future finished, but an error occured.
            if let Err(error) = result {
                // We process the error and do some EDCA handling if necessary.
                match error {
                    // If an ACK timeout occured, we set the retry bit and increment the LRC.
                    TxError::MacProtocol(MacProtocolError::AckTimeout) => {
                        // Set the retry bit.
                        unsafe {
                            self.buffer()[1] |= bit!(3);
                        }
                        if let Some(ref mut edca_contention_state) = self.edca_contention_state {
                            trace!("TX: Incremented LRC");
                            edca_contention_state.increment_lrc();
                            edca_contention_state.reset_src();
                        }
                    }
                    // If any other MAC error occured, we have to increment the SRC.
                    TxError::MacProtocol(_)
                        if let Some(ref mut edca_contention_state) = self.edca_contention_state =>
                    {
                        trace!("TX: Incremented SRC");
                        edca_contention_state.increment_src();
                    }
                    // Otherwise we perform a silent retransmission.
                    _ => {}
                }
                // Hand the buffer back to the hardware, as we don't modify it anymore.
                self.dma_descriptor.reset_for_tx(true);

                // Actually do the retransmission.
                'do_retransmission: {
                    // Decide if we have to retransmit.
                    match self.error_behaviour {
                        // Update the TX rate, if another one is available.
                        TxErrorBehaviour::MultiRateRetry(ref mut rates)
                            if let Some(rate) = rates.first().copied() =>
                        {
                            if rates.len() > 1 {
                                *rates = &rates[1..];
                            } else {
                                self.error_behaviour = TxErrorBehaviour::Drop;
                            }
                            reconfigure_rate(
                                self.ll_driver,
                                self.queue,
                                rate,
                                self.dma_descriptor.len(),
                            );
                        }
                        TxErrorBehaviour::RetryUntil(ref mut remaining_retransmits) => {
                            if remaining_retransmits.get() != 1 {
                                *remaining_retransmits =
                                    NonZeroUsize::new(remaining_retransmits.get() - 1).unwrap();
                            } else {
                                self.error_behaviour = TxErrorBehaviour::Drop;
                            }
                        }
                        // If no retransmit is intended, we return.
                        _ => {
                            trace!("TX: MPDU TX failed");
                            break 'do_retransmission;
                        }
                    }

                    // Update the backoff slots if we're using EDCA.
                    if let Some(ref mut edca_contention_state) = self.edca_contention_state {
                        let backoff_slots = edca_contention_state.random_backoff_slot_count();
                        self.ll_driver
                            .modify_backoff_slots(self.queue, backoff_slots);
                    }

                    // We register the waker before starting TX to ensure ordering.
                    critical_section::with(|cs| {
                        HARDWARE_TX_RESULT_SIGNALS[self.queue.hardware_slot()]
                            .register_waker(cs, cx.waker());
                    });

                    // And at long last, start the TX queue again.
                    self.current_tx_future =
                        TransmitFutureInternal::new(self.queue, self.ll_driver);
                    self.ll_driver.start_tx_queue(self.queue);

                    return Poll::Pending;
                }
            }

            // Clear the retry bit.
            unsafe {
                self.buffer()[1] &= bit!(3);
            }

            // Reset the buffer pointer in the DMA descriptor.
            self.dma_descriptor.buffer = null_mut();

            Poll::Ready(result.map(|_| self.attempts))
        }
    }
    /// Extends the low level driver with the asynchronous transmission system.
    pub trait AsyncTransmitExt: HasLowLevelDriver {
        /// Transmit without retry
        fn transmit_oneshot<'a>(
            &'a self,
            interface: usize,
            plcp_parameters: &'a TxPlcpParameters,
            mac_parameters: &'a TxMacParameters,
            queue: HardwareTxQueue,
            mut dma_descriptor: Pin<&'a mut DmaDescriptor>,
            mpdu_buf: &'a mut [u8],
        ) -> Result<TransmitFuture<'a>, TxValidationError> {
            let ll_driver = unsafe { self.ll_driver_ref() };

            let extracted_parameters =
                extract_frame_parameters(ll_driver, interface, mac_parameters, mpdu_buf)?;
            prepare_dma_descriptor_for_tx(mpdu_buf, dma_descriptor.deref_mut());

            let aifsn = mac_parameters
                .edca_parameters
                .aifsn
                .unwrap_or(queue.default_aifsn());
            let backoff_slots = if let HardwareTxQueue::Edcaf(edca_ac) = queue {
                EdcaContentionState::new(
                    mac_parameters
                        .edca_parameters
                        .contention_window_exponent_range
                        .clone()
                        .unwrap_or(edca_ac.default_cw_exponent_range()),
                )
                .ok_or(TxValidationError::InvalidEdcaParameters)?
                .random_backoff_slot_count()
            } else {
                1
            };
            let edca_tx_parameters = EdcaTxParameters {
                aifsn,
                backoff_slots: backoff_slots as u16,
            };

            Ok(transmit_raw(
                ll_driver,
                interface,
                plcp_parameters.rate,
                mac_parameters,
                queue,
                dma_descriptor.into_ref(),
                extracted_parameters,
                edca_tx_parameters,
            ))
        }
        #[allow(clippy::too_many_arguments)]
        /// Transmit a frame and correctly handle errors.
        ///
        /// This will also read the duration from the buffer and configure the hardware with it.
        fn transmit_with_retry<'a>(
            &'a self,
            interface: usize,
            plcp_parameters: &'a TxPlcpParameters,
            mac_parameters: &'a TxMacParameters,
            error_behaviour: TxErrorBehaviour<'a>,
            queue: HardwareTxQueue,
            mut dma_descriptor: Pin<&'a mut DmaDescriptor>,
            mpdu_buf: &mut [u8],
        ) -> Result<TransmitRetryFuture<'a>, TxValidationError> {
            let ll_driver = unsafe { self.ll_driver_ref() };

            let extracted_parameters =
                extract_frame_parameters(ll_driver, interface, mac_parameters, mpdu_buf)?;
            prepare_dma_descriptor_for_tx(mpdu_buf, dma_descriptor.deref_mut());

            let edca_contention_state = if let HardwareTxQueue::Edcaf(edca_ac) = queue {
                EdcaContentionState::new(
                    mac_parameters
                        .edca_parameters
                        .contention_window_exponent_range
                        .clone()
                        .unwrap_or(edca_ac.default_cw_exponent_range()),
                )
            } else {
                None
            };

            let aifsn = mac_parameters
                .edca_parameters
                .aifsn
                .unwrap_or(queue.default_aifsn());
            let backoff_slots = edca_contention_state
                .as_ref()
                .map(EdcaContentionState::random_backoff_slot_count)
                .unwrap_or(1);
            let current_tx_future = transmit_raw(
                ll_driver,
                interface,
                plcp_parameters.rate,
                mac_parameters,
                queue,
                dma_descriptor.as_ref(),
                extracted_parameters,
                EdcaTxParameters {
                    aifsn,
                    backoff_slots: backoff_slots as u16,
                },
            );
            Ok(TransmitRetryFutureInternal::new(
                ll_driver,
                queue,
                dma_descriptor,
                edca_contention_state,
                error_behaviour,
                current_tx_future,
            ))
        }
    }
    // Yeah this is a little weird, I know.
    impl<PhyInitGuard> HasLowLevelDriver for LowLevelDriver<PhyInitGuard> {
        unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'_> {
            self.get_ref()
        }
    }
    impl<PhyInitGuard> AsyncTransmitExt for LowLevelDriver<PhyInitGuard> {}

    pub struct ReceiveFutureInternal<'res> {
        dma_list: &'res blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>>,
    }
    impl<'res> ReceiveFutureInternal<'res> {
        pub const fn new(
            dma_list: &'res blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>>,
        ) -> Self {
            Self { dma_list }
        }
    }
    impl<'res> Future for ReceiveFutureInternal<'res> {
        type Output = BorrowedBuffer<'res>;
        #[cfg_attr(
            all(feature = "never_inline_poll", not(feature = "poll_in_ram")),
            inline(never)
        )]
        #[cfg_attr(feature = "poll_in_ram", esp_hal::ram)]
        fn poll(self: Pin<&mut Self>, cx: &mut core::task::Context<'_>) -> Poll<Self::Output> {
            critical_section::with(|cs| {
                // Using named blocks prevents a ton of nesting here.
                'no_frame_available: {
                    // Check if a new frame was signalled.
                    if WIFI_RX_SIGNAL_QUEUE.try_take(cs).is_none() {
                        break 'no_frame_available;
                    }
                    // Try getting a received frame from the DMA list.
                    let Some(dma_descriptor) = self
                        .dma_list
                        .lock(|dma_list| dma_list.borrow_mut().take_first())
                    else {
                        // If the DMA list is empty, we reset the signal queue.
                        WIFI_RX_SIGNAL_QUEUE.reset(cs);
                        break 'no_frame_available;
                    };
                    // Discard invalid frames.
                    if is_rx_frame_valid(dma_descriptor) {
                        trace!("RX: Received MPDU. DMA len {}", dma_descriptor.len());
                        return Poll::Ready(BorrowedBuffer {
                            dma_list: self.dma_list,
                            dma_descriptor,
                        });
                    } else {
                        trace!("RX: Discarding presumably invalid frame.");
                        self.dma_list
                            .lock(|dma_list| dma_list.borrow_mut().recycle(dma_descriptor));
                    }
                }
                WIFI_RX_SIGNAL_QUEUE.register_waker(cs, cx.waker());
                Poll::Pending
            })
        }
    }
}
/// Future returned by [AsyncReceive::receive].
pub type ReceiveFuture<'res> = Fuse<ReceiveFutureInternal<'res>>;
/// A trait implemented by structs, that allow asynchronously receiving frames.
pub trait AsyncReceive<'res>: HasDmaList<'res> + HasLowLevelDriver {
    /// Receive a frame.
    ///
    /// Since this always returns a buffer, it will block until one is available. This includes, if
    /// RX is stopped.
    ///
    /// NOTE: The received frame will not contain an FCS or MIC.
    fn receive(&mut self) -> ReceiveFuture<'res> {
        ReceiveFutureInternal::new(self.dma_list_ref()).fuse()
    }
    /// Clear all currently pending frames in the RX queue.
    fn clear_rx_queue(&mut self) {
        self.dma_list_ref()
            .lock(|rx_dma_list| rx_dma_list.borrow_mut().clear());

        // If we don't reset the RX signal queue, we might get a bunch of false alarms the next
        // time RX is called.
        critical_section::with(|cs| WIFI_RX_SIGNAL_QUEUE.reset(cs));
    }
    /// Temporarily pause RX, or resume it.
    ///
    /// If you call this with `false`, RX will be paused, until you call this again with `true`.
    ///
    /// DEVELOPER'S NOTE: I'm 99% sure, that resuming RX this way should work just fine, even if
    /// the RX DMA list was completely empty when pausing RX. My tests seem to confirm that, but if
    /// you see any weird behavior, please open an issue.
    fn set_rx_status(&mut self, enabled: bool) {
        unsafe { self.ll_driver_ref().set_rx_enable(enabled) };
    }
    /// Log stats about the DMA list.
    fn log_dma_list_stats(&self) {
        self.dma_list_ref()
            .lock(|dma_list| dma_list.borrow().log_stats())
    }
}

/// Shovels received frames out of the hardware asynchronously.
pub struct AsyncRxEndpoint<'res> {
    dma_list: &'res blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>>,
    ll_driver: LowLevelDriverRef<'res>,
}
impl<'res> HasDmaList<'res> for AsyncRxEndpoint<'res> {
    fn dma_list_ref(&self) -> &'res blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>> {
        self.dma_list
    }
}
impl HasLowLevelDriver for AsyncRxEndpoint<'_> {
    unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'_> {
        self.ll_driver
    }
}
impl<'res> AsyncReceive<'res> for AsyncRxEndpoint<'res> {}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
/// The provided key slot or interface was out of bounds.
pub struct OutOfBounds;

/// Split up components of the Wi-Fi driver.
///
/// This allows safely managing control over the hardware, by letting certain aspects only be
/// controlled by the code, that has a reference to the entity controlling those aspects.
/// For example, an [RxInterfaceController] can only control the RX interface, that it represents,
/// so it can be passed to other code, with the guarantee, that it can only modify its own
/// interface.
///
/// NOTE: Most of the structs only contain one or two references, so the extra space needed is fairly
/// manageable.
pub struct SplitDriverComponents<'res> {
    /// Provides control over the RX interfaces.
    pub rx_interface_controllers: [RxInterfaceController<'res>; INTERFACE_COUNT],
    /// Endpoint for receiving frames.
    pub rx_endpoint: AsyncRxEndpoint<'res>,
    /// Controllers for all hardware transmit queues.
    ///
    /// These are in the order of: `Beacon`, `Background`, `Best Effort`, `Video` and `Voice`.
    pub tx_queue_endpoints: [TxQueueEndpoint<'res>; 5],
    /// Controls the channel, on which the Wi-Fi peripheral operates.
    pub channel_controller: ChannelController<'res>,
    /// Controls the cryptographic hardware.
    pub crypto_controller: CryptoController<'res>,
}

/// Driver for the Wi-Fi peripheral.
///
/// WARNING: Currently dropping the driver is not properly implemented.
pub struct WiFi<'res> {
    dma_list: &'res blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>>,
    ll_driver: LowLevelDriverRef<'res>,
    tx_dma_descriptors: &'res mut [DmaDescriptor; 5],
}
impl<'res> WiFi<'res> {
    /// Initialize the WiFi peripheral.
    pub fn new<const BUFFER_COUNT: usize>(
        wifi: WIFI<'res>,
        wifi_resources: &'res mut WiFiResources<BUFFER_COUNT>,
    ) -> Self {
        trace!("Initializing WiFi.");
        let ll_driver = LowLevelDriver::<()>::new(wifi);

        ll_driver.configure_interrupt(WiFiInterrupt::Mac, mac_handler);

        #[cfg(pwr_interrupt_present)]
        ll_driver.configure_interrupt(WiFiInterrupt::Pwr, pwr_handler);

        let (dma_list, ll_driver, tx_dma_descriptors) = unsafe { wifi_resources.init(ll_driver) };

        let mut temp = Self {
            ll_driver,
            dma_list,
            tx_dma_descriptors,
        };
        temp.set_channel(1).unwrap();
        temp
    }
    /// Split the driver into logical units, that can safely control their portion of the hardware.
    pub fn split(self) -> SplitDriverComponents<'res> {
        let mut i = 0;
        let tx_queue_endpoints = self.tx_dma_descriptors.each_mut().map(|dma_descriptor| {
            i += 1;
            TxQueueEndpoint {
                ll_driver: self.ll_driver,
                queue: HardwareTxQueue::from_hardware_slot(i - 1).unwrap(),
                dma_descriptor,
            }
        });
        SplitDriverComponents {
            rx_interface_controllers: core::array::from_fn(|i| RxInterfaceController {
                ll_driver: self.ll_driver,
                interface: i,
            }),
            channel_controller: ChannelController {
                ll_driver: self.ll_driver,
            },
            rx_endpoint: AsyncRxEndpoint {
                dma_list: self.dma_list,
                ll_driver: self.ll_driver,
            },
            tx_queue_endpoints,
            crypto_controller: CryptoController {
                ll_driver: self.ll_driver,
            },
        }
    }
    /// Transmit a frame.
    ///
    /// Returns the amount of retries.
    ///
    /// The buffer doesn't need to have room for an FCS, even though the hardware requires this.
    /// This limitation is bypassed, by just adding 4 to the length passed to the hardware, since
    /// we're 99% sure, the hardware never reads those bytes.
    /// The reason a mutable reference is required, is because for retransmissions, we need to set
    /// an extra bit in the FCS flags and may have to override the sequence number. This also
    /// means, that the buffer will be different afterwards.
    ///
    /// You must set a [TxErrorBehaviour], so the driver knows what to do in case of a TX error.
    /// The advantage of using this instead of bit banging a higher layer fix is, that we don't
    /// have to reacquire a TX slot every time TX fails.
    pub fn transmit<'a>(
        &'a mut self,
        interface: usize,
        plcp_parameters: &'a TxPlcpParameters,
        mac_parameters: &'a TxMacParameters,
        error_behaviour: TxErrorBehaviour<'a>,
        queue: HardwareTxQueue,
        mpdu_buf: &'a mut [u8],
    ) -> Result<TransmitRetryFuture<'a>, TxValidationError> {
        self.ll_driver.transmit_with_retry(
            interface,
            plcp_parameters,
            mac_parameters,
            error_behaviour,
            queue,
            Pin::new(&mut self.tx_dma_descriptors[queue.hardware_slot()]),
            mpdu_buf,
        )
    }
    /// Transmit a frame and don't attempt to retransmit it.
    ///
    /// Unlike [WiFi::transmit], this will only try to transmit the frame once.
    ///
    /// # Timing
    /// The transmission is set up and started, before returning the future, which only performs
    /// the waiting. Thus the time between calling this function and the hardware being handed the
    /// frame is essentially constant (except for very minor variations, with different TX
    /// parameters).
    ///
    pub fn transmit_oneshot<'a>(
        &'a mut self,
        interface: usize,
        plcp_parameters: &'a TxPlcpParameters,
        mac_parameters: &'a TxMacParameters,
        queue: HardwareTxQueue,
        mpdu_buf: &'a mut [u8],
    ) -> Result<TransmitFuture<'a>, TxValidationError> {
        self.ll_driver.transmit_oneshot(
            interface,
            plcp_parameters,
            mac_parameters,
            queue,
            Pin::new(&mut self.tx_dma_descriptors[queue.hardware_slot()]),
            mpdu_buf,
        )
    }
    /// Check if that interface is valid.
    pub const fn validate_interface(interface: usize) -> Result<(), OutOfBounds> {
        if interface < INTERFACE_COUNT {
            Ok(())
        } else {
            Err(OutOfBounds)
        }
    }
    /// Specifiy whether the BSSID is checked or not.
    ///
    /// This is used to control a special behaviour of the hardware. If the RA filter is enabled,
    /// but the BSSID is disabled, it will assume that `BSSID == RA`. However setting this to
    /// `false` will stop this behaviour.
    pub fn set_filter_bssid_check(
        &mut self,
        interface: usize,
        enabled: bool,
    ) -> Result<(), OutOfBounds> {
        Self::validate_interface(interface)
            .inspect(|_| self.ll_driver.set_bssid_check_enable(interface, enabled))
    }
    /// Configure a filter.
    ///
    /// This will default the mask to an all ones mask, and enable the filter.
    pub fn set_filter(
        &mut self,
        interface: usize,
        filter_bank: RxFilterBank,
        address: [u8; 6],
    ) -> Result<(), OutOfBounds> {
        Self::validate_interface(interface).inspect(|_| {
            self.ll_driver
                .set_filter_address(interface, filter_bank, &address);
            self.ll_driver
                .set_filter_mask(interface, filter_bank, &[0xff; 6]);
            self.ll_driver
                .set_filter_enable(interface, filter_bank, true);
        })
    }
    /// Override the mask of a filter.
    ///
    /// This doesn't check, if the filter is actually enabled.
    pub fn override_filter_mask(
        &mut self,
        interface: usize,
        filter_bank: RxFilterBank,
        mask: [u8; 6],
    ) -> Result<(), OutOfBounds> {
        Self::validate_interface(interface).inspect(|_| {
            self.ll_driver
                .set_filter_mask(interface, filter_bank, &mask)
        })
    }

    /// Clear and disable a filter for an interface and bank.
    ///
    /// This will return the filter into its default state.
    pub fn clear_filter(
        &mut self,
        interface: usize,
        filter_bank: RxFilterBank,
    ) -> Result<(), OutOfBounds> {
        Self::validate_interface(interface)
            .inspect(|_| self.ll_driver.clear_filter(interface, filter_bank))
    }
    /// Enable or disable scanning mode.
    pub fn set_scanning_mode(
        &mut self,
        interface: usize,
        scanning_mode: ScanningMode,
    ) -> Result<(), OutOfBounds> {
        Self::validate_interface(interface).inspect(|_| {
            self.ll_driver.set_scanning_mode_parameters(
                interface,
                scanning_mode == ScanningMode::BeaconsOnly,
                scanning_mode == ScanningMode::ManagementAndData,
            );
        })
    }
    /// Set the type of addresses that should be filtered.
    ///
    /// If an address type is unfiltered, frames with RAs matching that address type will pass the
    /// filter unconditionally. Otherwise the frame will be filtered as usual.
    pub fn set_filtered_address_types(
        &self,
        interface: usize,
        unicast: bool,
        multicast: bool,
    ) -> Result<(), OutOfBounds> {
        Self::validate_interface(interface).inspect(|_| {
            self.ll_driver
                .set_filtered_address_types(interface, unicast, multicast);
        })
    }
    /// Configure which control frames pass the filter.
    pub fn set_control_frame_filter(
        &self,
        interface: usize,
        config: &ControlFrameFilterConfig,
    ) -> Result<(), OutOfBounds> {
        Self::validate_interface(interface).inspect(|_| {
            self.ll_driver.set_control_frame_filter(interface, config);
        })
    }
    /// Check if they key slot is valid.
    pub const fn validate_key_slot(key_slot: usize) -> Result<(), OutOfBounds> {
        if key_slot < KEY_SLOT_COUNT {
            Ok(())
        } else {
            Err(OutOfBounds)
        }
    }
}
impl HasLowLevelDriver for WiFi<'_> {
    unsafe fn ll_driver_ref(&self) -> LowLevelDriverRef<'_> {
        self.ll_driver
    }
}
impl ChannelControl for WiFi<'_> {}
impl CryptoControl for WiFi<'_> {}

impl<'res> HasDmaList<'res> for WiFi<'res> {
    fn dma_list_ref(&self) -> &'res blocking_mutex::Mutex<DefaultRawMutex, RefCell<DmaList>> {
        self.dma_list
    }
}
impl AsyncTransmitExt for WiFi<'_> {}
impl<'res> AsyncReceive<'res> for WiFi<'res> {}
