/// Length in bytes of a WEP-40 key.
pub const WEP40_KEY_LENGTH: usize = 5;
/// Length in bytes of a WEP-104 key.
pub const WEP104_KEY_LENGTH: usize = 13;
/// Length in bytes of a TKIP temporal key (two 128-bit TKIP keys).
pub const TKIP_KEY_LENGTH: usize = 32;
/// Length in bytes of an AES-128 key.
pub const AES_128_KEY_LENGTH: usize = 16;
/// Length in bytes of an AES-256 key.
pub const AES_256_KEY_LENGTH: usize = 32;
/// Number of key slots reserved for group keys.
///
/// The key-entry logic classifies a non-WEP key by its slot index:
/// slots `0..GROUP_KEY_SLOT_COUNT` are group keys, all higher slots are
/// pairwise keys. This threshold is independent of the requested [`KeyType`].
pub const GROUP_KEY_SLOT_COUNT: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// A key with two possible lengths.
pub enum MultiLengthKey<'a, const SHORT: usize, const LONG: usize> {
    /// Short key variant.
    Short(&'a [u8; SHORT]),
    /// Long key variant.
    Long(&'a [u8; LONG]),
}
impl<const SHORT: usize, const LONG: usize> MultiLengthKey<'_, SHORT, LONG> {
    /// Get the key length.
    pub const fn key_length(&self) -> usize {
        if let Self::Short(_) = self {
            SHORT
        } else {
            LONG
        }
    }
    /// Get a slice of the key.
    pub const fn key(&self) -> &[u8] {
        match self {
            Self::Short(key) => key.as_slice(),
            Self::Long(key) => key.as_slice(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// The type of the key.
///
/// NOTE: The hardware does not use this value to classify a key slot. It
/// derives the pairwise/group bits from the key slot index and the algorithm
/// instead (see [`CipherParameters::key_slot_type`]).
pub enum KeyType {
    /// A key for use between two stations.
    Pairwise,
    /// A key used for group addressed traffic.
    Group,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Pairwise/group classification of a key slot.
///
/// These are the bits written to the `addr_high` register of a key slot.
/// The key-entry logic derives them from the algorithm and the slot index,
/// not from a key type supplied by the caller.
pub struct KeySlotType {
    /// `pairwise_key` (bit 21): the key is used for pairwise addressed frames.
    pub pairwise: bool,
    /// `group_key` (bit 23): the key is used for group addressed frames.
    pub group: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Parameters for AES based ciphers.
pub struct AesCipherParameters<'a> {
    /// The key for the cipher.
    ///
    /// WARNING: Only 128 bit keys work correctly.
    pub key: MultiLengthKey<'a, AES_128_KEY_LENGTH, AES_256_KEY_LENGTH>,
    /// The type of the key.
    pub key_type: KeyType,
    /// Enable management frame protection.
    pub mfp_enabled: bool,
    /// Enable signalling and payload protection for A-MSDUs.
    pub spp_enabled: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Parameters for all supported ciphers.
///
/// Only CCMP has been tested. GCMP is not exposed because it does not work on
/// the ESP32 and ESP32-S2.
pub enum CipherParameters<'a> {
    /// Wired Equivalent Privacy (WEP)
    ///
    /// WARNING: WEP is broken and must not be used for anything.
    Wep(MultiLengthKey<'a, WEP40_KEY_LENGTH, WEP104_KEY_LENGTH>),
    /// Temporal Key Integrity Protocol (TKIP)
    ///
    /// WARNING: TKIP is also broken and must not be used.
    Tkip(&'a [u8; TKIP_KEY_LENGTH], KeyType),
    /// AES CTR/CBC-MAC Mode Protocol (CCMP)
    Ccmp(AesCipherParameters<'a>),
}
impl CipherParameters<'_> {
    /// Get the [AesCipherParameters] if any.
    pub const fn aes_cipher_parameters(&self) -> Option<&AesCipherParameters<'_>> {
        match self {
            CipherParameters::Ccmp(parameters) => Some(parameters),
            _ => None,
        }
    }
    /// Check if the key is a 256 bit hardware key.
    ///
    /// This mirrors the `addr_high.bits_256` flag written by
    /// key-entry logic: GCMP is not exposed by this API, so no supported
    /// cipher sets the flag – a 32 byte CCMP key does not either.
    pub fn is_256_bit_key(&self) -> bool {
        false
    }
    /// Check if the algorithm is WEP104.
    pub const fn is_wep_104(&self) -> bool {
        if let CipherParameters::Wep(key) = self {
            key.key_length() == WEP104_KEY_LENGTH
        } else {
            false
        }
    }
    /// Check if signalling and payload protection for A-MSDUs is enabled.
    pub fn is_spp_enabled(&self) -> bool {
        self.aes_cipher_parameters()
            .is_none_or(|aes_cipher_parameters| aes_cipher_parameters.spp_enabled)
    }
    /// Check if management frame protection (MFP) is enabled.
    pub fn is_mfp_enabled(&self) -> bool {
        self.aes_cipher_parameters()
            .is_none_or(|aes_cipher_parameters| aes_cipher_parameters.mfp_enabled)
    }
    /// Get the key type if any.
    pub fn key_type(&self) -> Option<KeyType> {
        self.aes_cipher_parameters()
            .map(|aes_cipher_parameters| aes_cipher_parameters.key_type)
            .or(if let CipherParameters::Tkip(_, key_type) = self {
                Some(*key_type)
            } else {
                None
            })
    }
    /// Get the key slice.
    pub const fn key(&self) -> &[u8] {
        match self {
            Self::Wep(key) => key.key(),
            Self::Tkip(key, _) => key.as_slice(),
            _ => self.aes_cipher_parameters().unwrap().key.key(),
        }
    }
    /// Check if the cipher uses the "AEAD" table entry.
    ///
    /// This mirrors bit 28 (`aead_cipher`) of `INTERFACE_CRYPTO_CONTROL`, which
    /// `hal_crypto_enable` sets for `(cipher & !4) == 1`, i.e. WEP and GCMP.
    /// GCMP is not exposed by this API, so only WEP returns `true`.
    ///
    /// NOTE: Despite the name and the hardware bit's name, WEP is *not* an
    /// authenticated encryption algorithm. It is grouped with GCMP here, so
    /// this predicate must not be read as a security property.
    pub const fn is_aead(&self) -> bool {
        matches!(self, Self::Wep(_))
    }
    /// Derive the pairwise/group bits of a key slot.
    ///
    /// The key-entry logic does not consult a caller supplied key type. It
    /// derives the bits from the algorithm and the slot index instead:
    ///
    /// - WEP (algorithm 1) sets both bits, because a WEP key can be used for
    ///   pairwise and group addressed frames.
    /// - Every other algorithm sets the group bit for slots below
    ///   [`GROUP_KEY_SLOT_COUNT`] and the pairwise bit for all other slots.
    ///
    /// Bit 22 (`unknown` in the PAC) is set by both paths and is handled by
    /// [`crate::ll::LowLevelDriver::set_key_slot_parameters`].
    pub const fn key_slot_type(&self, key_slot: usize) -> KeySlotType {
        if self.algorithm() == 1 {
            KeySlotType {
                pairwise: true,
                group: true,
            }
        } else if key_slot < GROUP_KEY_SLOT_COUNT {
            KeySlotType {
                pairwise: false,
                group: true,
            }
        } else {
            KeySlotType {
                pairwise: true,
                group: false,
            }
        }
    }
    /// Check if a key in `key_slot` is for pairwise addressed frames.
    ///
    /// Unlike [`Self::is_pairwise`], this takes the slot index into account.
    pub const fn is_pairwise_in_slot(&self, key_slot: usize) -> bool {
        self.key_slot_type(key_slot).pairwise
    }
    /// Check if a key in `key_slot` is for group addressed frames.
    ///
    /// Unlike [`Self::is_group`], this takes the slot index into account.
    pub const fn is_group_in_slot(&self, key_slot: usize) -> bool {
        self.key_slot_type(key_slot).group
    }
    /// Check if the key is for pairwise addressed frames.
    ///
    /// WARNING: This predicate is slot-unaware and only retained for source
    /// compatibility. The pairwise/group bit is derived from the key slot
    /// index and the algorithm. Use [`Self::key_slot_type`] or
    /// [`Self::is_pairwise_in_slot`] in new code.
    pub fn is_pairwise(&self) -> bool {
        if let Some(key_type) = self.key_type() {
            key_type == KeyType::Pairwise
        } else {
            // This means the cipher is WEP, for which the key is always pairwise and group.
            true
        }
    }
    /// Check if the key is for group addressed frames.
    ///
    /// WARNING: This predicate is slot-unaware and only retained for source
    /// compatibility. The pairwise/group bit is derived from the key slot
    /// index and the algorithm. Use [`Self::key_slot_type`] or
    /// [`Self::is_group_in_slot`] in new code.
    pub fn is_group(&self) -> bool {
        if let Some(key_type) = self.key_type() {
            key_type == KeyType::Group
        } else {
            // This means the cipher is WEP, for which the key is always pairwise and group.
            true
        }
    }
    /// The ID of the algorithm.
    pub const fn algorithm(&self) -> u8 {
        match self {
            Self::Wep(_) => 1,
            Self::Tkip(_, _) => 2,
            Self::Ccmp(_) => 3,
        }
    }
    /// Get the length of the MIC.
    ///
    /// Caveat: this returns the AES key length (`16` or `32` bytes), not the
    /// MIC/tag length (e.g. CCMP-128 has an 8-byte MIC). The method is not used
    /// inside this crate; callers must not rely on it as a MIC length.
    pub fn mic_length(&self) -> usize {
        self.aes_cipher_parameters()
            .map_or(0, |aes_cipher_parameters| {
                aes_cipher_parameters.key.key_length()
            })
    }
}

/// Bit 9 of `INTERFACE_CRYPTO_CONTROL`: SPP for A-MSDUs.
const INTERFACE_CRYPTO_SPP_ENABLE: u32 = 1 << 9;
/// Bit 17 of `INTERFACE_CRYPTO_CONTROL`: PMF disable.
const INTERFACE_CRYPTO_PMF_DISABLE: u32 = 1 << 17;
/// Bit 28 of `INTERFACE_CRYPTO_CONTROL`: AEAD cipher.
const INTERFACE_CRYPTO_AEAD_CIPHER: u32 = 1 << 28;
/// Bit 30 of `INTERFACE_CRYPTO_CONTROL`: cleared by `hal_crypto_enable`.
const INTERFACE_CRYPTO_UNKNOWN: u32 = 1 << 30;
/// Bit 31 of `INTERFACE_CRYPTO_CONTROL`: SMS4 cipher.
const INTERFACE_CRYPTO_SMS4: u32 = 1 << 31;
/// Base value of `INTERFACE_CRYPTO_CONTROL` on the ESP32 and ESP32-S2
/// (`hal_crypto_enable`): bits 16, 8, 1 and 0.
const INTERFACE_CRYPTO_BASE_ESP32: u32 = 0x0001_0103;

/// Build the full value for an interface's `INTERFACE_CRYPTO_CONTROL` register.
///
/// This mirrors the interface part of `hal_crypto_enable`. The register is
/// written in full, not read-modify-written:
///
/// - ESP32/ESP32-S2 base value: `0x0001_0103`, or `0x1001_0103` for WEP/GCMP
///   (`(algorithm & !4) == 1`). The latter adds the AEAD bit 28.
/// - Bit 9 is set when SPP is requested.
/// - Bit 30 is always cleared.
/// - Bit 31 is set for SMS4 (`algorithm == 4`).
///
/// The caller must pass the result to a single register write. In particular,
/// `protect_management_frames` retains the semantics of the Rust API
/// (`PMF_DISABLE = !protect_management_frames`).
pub const fn interface_crypto_control_value(
    algorithm: u8,
    protect_management_frames: bool,
    protect_signaling_and_payload: bool,
) -> u32 {
    let mut value = INTERFACE_CRYPTO_BASE_ESP32;
    // WEP and GCMP use the table entry with the AEAD bit set.
    if (algorithm & !4) == 1 {
        value |= INTERFACE_CRYPTO_AEAD_CIPHER;
    }
    if !protect_management_frames {
        value |= INTERFACE_CRYPTO_PMF_DISABLE;
    }
    if protect_signaling_and_payload {
        value |= INTERFACE_CRYPTO_SPP_ENABLE;
    }
    if algorithm == 4 {
        value |= INTERFACE_CRYPTO_SMS4;
    }
    // `hal_crypto_enable` always clears bit 30 (and bit 31 unless SMS4).
    value & !INTERFACE_CRYPTO_UNKNOWN
}
