//! USB Audio Class 2.0 (UAC 2.0).
//!
//! Implements "Universal Serial Bus Device Class Definition for Audio Devices",
//! Release 2.0: one AudioControl interface with a Clock Source, an Input
//! Terminal, an optional Feature Unit and an Output Terminal per direction, and
//! one AudioStreaming interface per stream whose alternate setting 1 carries the
//! isochronous endpoint.
//!
//! # What the host needs
//!
//! UAC 2.0 moved the sample-rate information out of the format descriptor: a
//! host asks the Clock Source for its range (`GET_RANGE` on
//! `SAM_FREQ_CONTROL`). This class answers with the discrete rates of the
//! stream configuration, and accepts `SET_CUR` only for those rates.
//!
//! Every terminal carries the ID of the clock that drives it (`bCSourceID`), so
//! a host can walk from the streaming interface to the clock and set the rate
//! there, as the Linux `snd-usb-audio` driver does.
//!
//! # Data path
//!
//! Like [`uac1`](crate::device::class::uac1), a transfer is one packet:
//! [`Uac2Class::read`] returns the packet the host sent to the playback
//! endpoint, [`Uac2Class::write`] hands one packet to the capture endpoint. The
//! application moves those packets to and from the codec.
//!
//! # Endpoint timing
//!
//! Both endpoints send one packet per millisecond by default. `bInterval` counts
//! milliseconds at full speed and powers of two microframes at high speed, so the
//! class derives the interval from
//! [`UsbBus::speed`] and sizes the packet from
//! the stream's byte rate: 96 bytes and `bInterval = 4` at high speed, 96 bytes
//! and `bInterval = 1` at full speed for mono 48 kHz. A host is free to send
//! less than the maximum packet size, which is how it follows the rate of its
//! own clock.
//!
//! # Example — mono speaker and microphone at 48 kHz
//!
//! ```ignore
//! use usb_stack::device::class::uac2::{Format, StreamConfig, TerminalType, Uac2ClassBuilder};
//!
//! static RATES: [u32; 1] = [48_000];
//!
//! let alloc = UsbBusAllocator::new(bus);
//! let mut audio = Uac2ClassBuilder::new()
//!     .playback(StreamConfig::new_discrete(Format::S16le, 1, &RATES, TerminalType::OutSpeaker).unwrap())
//!     .capture(StreamConfig::new_discrete(Format::S16le, 1, &RATES, TerminalType::InMicrophone).unwrap())
//!     .build(&alloc);
//!
//! let mut device = UsbDeviceBuilder::new(&alloc, 0x303a, 0x1002).product("USB Audio").build();
//!
//! loop {
//!     device.poll(&mut [&mut audio]);
//!     let mut packet = [0u8; 128];
//!     if let Ok(n) = audio.read(&mut packet) {
//!         // write `packet[..n]` to the DAC
//!     }
//!     let mic = [0u8; 96];
//!     let _ = audio.write(&mic);
//! }
//! ```

use crate::device::bus::{InterfaceNumber, UsbBus, UsbBusAllocator};
use crate::device::class::UsbClass;
pub use crate::device::class::uac1::TerminalType;
use crate::device::control::{ControlIn, ControlOut};
use crate::device::descriptor::DescriptorWriter;
use crate::device::endpoint::{EndpointIn, EndpointOut};
use crate::device::error::{UsbError, UsbResult};
use crate::endpoint::{EndpointAddress, IsoSynchronization, IsoUsage};
use crate::request::{Recipient, RequestType};

// ─── Class codes ─────────────────────────────────────────────────────────────

/// Audio interface class code.
pub const UAC_CLASS: u8 = 0x01;
/// AudioControl interface subclass.
pub const UAC_SUBCLASS_AUDIOCONTROL: u8 = 0x01;
/// AudioStreaming interface subclass.
pub const UAC_SUBCLASS_AUDIOSTREAMING: u8 = 0x02;
/// UAC 2.0 interface protocol (`bInterfaceProtocol`).
pub const UAC_PROTOCOL_20: u8 = 0x20;

/// Class-Specific Interface descriptor type (`CS_INTERFACE`).
const CS_INTERFACE: u8 = 0x24;
/// Class-Specific Endpoint descriptor type (`CS_ENDPOINT`).
const CS_ENDPOINT: u8 = 0x25;

// AC descriptor subtypes (UAC 2.0 §4.7).
const AC_HEADER: u8 = 0x01;
const AC_INPUT_TERMINAL: u8 = 0x02;
const AC_OUTPUT_TERMINAL: u8 = 0x03;
const AC_FEATURE_UNIT: u8 = 0x06;
const AC_CLOCK_SOURCE: u8 = 0x0A;

// AS descriptor subtypes (UAC 2.0 §4.9).
const AS_GENERAL: u8 = 0x01;
const AS_FORMAT_TYPE: u8 = 0x02;

// Class-Specific AS Endpoint descriptor subtype (§4.10).
const EP_GENERAL: u8 = 0x01;

/// `bmFormats` value for linear PCM.
const FORMAT_PCM: u32 = 1 << 0;
/// Format Type I code.
const FORMAT_TYPE_I: u8 = 0x01;

// Audio Class-Specific request codes (UAC 2.0 table 5-2).
const SET_CUR: u8 = 0x01;
const GET_CUR: u8 = 0x81;
const GET_RANGE: u8 = 0x82;
const GET_MIN: u8 = 0x84;
const GET_MAX: u8 = 0x85;
const GET_RES: u8 = 0x86;
const GET_LEN: u8 = 0x87;
const GET_INFO: u8 = 0x88;
const GET_DEF: u8 = 0x89;

// Audio control selectors (§5.2.2).
/// Clock Source: Sampling Frequency Control.
const CS_SAM_FREQ: u8 = 0x01;
/// Clock Source: Clock Validity Control.
const CS_CLOCK_VALID: u8 = 0x02;
/// Feature Unit: Mute Control.
const FU_MUTE: u8 = 0x01;
/// Feature Unit: Volume Control.
const FU_VOLUME: u8 = 0x02;

/// Capability byte for a read/write control (`GET_INFO`).
const INFO_READ_WRITE: u8 = 0x03;
/// Capability byte for a read-only control (`GET_INFO`).
const INFO_READ_ONLY: u8 = 0x01;

// Feature Unit control bitmaps. UAC 2.0 spends two bits per control: bit 2n
// is "readable", bit 2n+1 is "settable", so Mute + Volume read/write is 0x000F.
const FU_MUTE_SUPPORTED: u32 = 0b11;
const FU_VOLUME_SUPPORTED: u32 = 0b11 << 2;

// ─── Topology IDs ────────────────────────────────────────────────────────────
//
// Playback: IT(USB, 2) → FU(3) → OT(speaker, 4), clock 1
// Capture:  IT(mic, 5) → OT(USB, 6),           clock 1
const CLOCK_ID: u8 = 1;
const PLAYBACK_IN_TERMINAL: u8 = 2;
const PLAYBACK_FEATURE_UNIT: u8 = 3;
const PLAYBACK_OUT_TERMINAL: u8 = 4;
const CAPTURE_IN_TERMINAL: u8 = 5;
const CAPTURE_OUT_TERMINAL: u8 = 6;

/// Volume range reported to the host, in 1/256 dB.
///
/// Covers the full range of the ES8311 DAC (−95.5 dB … +32 dB), so the
/// application can map the host's value onto the codec register without
/// clamping.
const VOLUME_MIN: i16 = -24_448; // −95.5 dB
const VOLUME_MAX: i16 = 8_192; // +32 dB
/// Half a decibel, which is what the 8-bit codec register can resolve.
///
/// A finer step makes Linux warn about the unlikely size of the range.
const VOLUME_RES: i16 = 128;

/// Packet pacing of the playback endpoint, in microseconds.
const PLAYBACK_INTERVAL_US: u32 = 1_000;
/// Packet pacing of the capture endpoint, in microseconds.
const CAPTURE_INTERVAL_US: u32 = 1_000;

/// Largest isochronous packet at full speed (USB 2.0 §5.8.3).
const FS_MAX_ISO_PACKET: u16 = 1023;
/// Largest isochronous packet at high speed.
const HS_MAX_ISO_PACKET: u16 = 1024;

// ─── Format ──────────────────────────────────────────────────────────────────

/// Sample format of a stream.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Format {
    /// Signed 16-bit little-endian, two bytes per sample.
    S16le,
    /// Signed 24-bit little-endian, three bytes per sample.
    S24le,
}

impl Format {
    const fn bytes(self) -> u8 {
        match self {
            Format::S16le => 2,
            Format::S24le => 3,
        }
    }

    const fn bits(self) -> u8 {
        match self {
            Format::S16le => 16,
            Format::S24le => 24,
        }
    }
}

// ─── Rates ───────────────────────────────────────────────────────────────────

/// Sampling rates a stream accepts.
#[derive(Clone, Copy, Debug)]
pub enum Rates {
    /// One fixed set of frequencies.
    Discrete(&'static [u32]),
}

impl Rates {
    fn highest(&self) -> u32 {
        match self {
            Rates::Discrete(rates) => rates.iter().copied().max().unwrap_or(48_000),
        }
    }

    fn contains(&self, rate: u32) -> bool {
        match self {
            Rates::Discrete(rates) => rates.contains(&rate),
        }
    }
}

// ─── StreamConfig ────────────────────────────────────────────────────────────

/// Format, channel count and rate list of one stream.
#[derive(Clone, Copy, Debug)]
pub struct StreamConfig {
    /// Sample format on the wire.
    pub format: Format,
    /// Number of channels, 1 to 8.
    pub channels: u8,
    /// Accepted sampling rates.
    pub rates: Rates,
    /// Terminal type of the analog end of the stream.
    pub terminal_type: TerminalType,
}

impl StreamConfig {
    /// Create a configuration with a fixed list of sampling rates.
    pub fn new_discrete(
        format: Format,
        channels: u8,
        rates: &'static [u32],
        terminal_type: TerminalType,
    ) -> Result<Self, UsbError> {
        if channels == 0 || channels > 8 || rates.is_empty() {
            return Err(UsbError::InvalidState);
        }
        if rates.contains(&0) {
            return Err(UsbError::InvalidState);
        }
        Ok(Self {
            format,
            channels,
            rates: Rates::Discrete(rates),
            terminal_type,
        })
    }

    /// Bytes one millisecond of the highest rate occupies.
    fn bytes_per_ms(&self) -> u32 {
        let per_sample = u32::from(self.channels) * u32::from(self.format.bytes());
        self.rates.highest() * per_sample / 1000
    }

    fn channel_config(&self) -> u32 {
        match self.channels {
            1 => 0x0000_0001, // front left
            2 => 0x0000_0003, // front left + right
            4 => 0x0000_0033, // + rear left/right
            6 => 0x0000_003F, // + front centre, LFE
            8 => 0x0000_00FF, // + side left/right
            _ => 0x0000_0001,
        }
    }

    /// `wMaxPacketSize` and `bInterval` for one packet every `interval_us`.
    ///
    /// `bInterval` counts milliseconds at full speed and 2^(bInterval-1)
    /// microframes at high speed, so the value differs per bus. High speed is
    /// paced in whole microframes (125 us), full speed in whole milliseconds.
    fn endpoint_params<B: UsbBus>(&self, interval_us: u32) -> (u16, u8) {
        let high_speed = B::MAX_PACKET_SIZE >= 512;
        let limit = if high_speed {
            u32::from(HS_MAX_ISO_PACKET)
        } else {
            u32::from(FS_MAX_ISO_PACKET)
        };
        if high_speed {
            let microframes = interval_us.div_ceil(125).max(1);
            let microframes = microframes.next_power_of_two();
            let bytes = (self.bytes_per_ms() * microframes / 8).max(1).min(limit);
            let interval = (microframes.trailing_zeros() + 1) as u8;
            (bytes as u16, interval)
        } else {
            let frames = interval_us.div_ceil(1_000).max(1);
            let bytes = (self.bytes_per_ms() * frames).max(1).min(limit);
            (bytes as u16, frames as u8)
        }
    }
}

// ─── Builder ─────────────────────────────────────────────────────────────────

/// Builder for [`Uac2Class`].
///
/// At least one stream has to be configured; both may be.
#[derive(Default)]
pub struct Uac2ClassBuilder {
    playback: Option<StreamConfig>,
    capture: Option<StreamConfig>,
}

impl Uac2ClassBuilder {
    /// A builder with no streams.
    pub const fn new() -> Self {
        Self {
            playback: None,
            capture: None,
        }
    }

    /// Configure the host-to-device stream (speaker).
    pub fn playback(mut self, config: StreamConfig) -> Self {
        self.playback = Some(config);
        self
    }

    /// Configure the device-to-host stream (microphone).
    pub fn capture(mut self, config: StreamConfig) -> Self {
        self.capture = Some(config);
        self
    }

    /// Allocate interfaces and endpoints, and build the class.
    ///
    /// # Panics
    ///
    /// Panics when no stream was configured, or when the bus cannot allocate
    /// the endpoints.
    pub fn build<B: UsbBus>(self, alloc: &UsbBusAllocator<B>) -> Uac2Class<'_, B> {
        assert!(
            self.playback.is_some() || self.capture.is_some(),
            "Uac2Class needs at least one stream"
        );

        let control_iface = alloc.interface();

        let playback = self.playback.map(|config| {
            let iface = alloc.interface();
            let (mps, interval) = config.endpoint_params::<B>(PLAYBACK_INTERVAL_US);
            let ep = alloc.isochronous::<crate::endpoint::Out>(
                IsoSynchronization::None,
                IsoUsage::Data,
                mps,
                interval,
            );
            PlaybackStream {
                iface,
                ep,
                config,
                mps,
                interval,
            }
        });

        let capture = self.capture.map(|config| {
            let iface = alloc.interface();
            let (mps, interval) = config.endpoint_params::<B>(CAPTURE_INTERVAL_US);
            let ep = alloc.isochronous::<crate::endpoint::In>(
                IsoSynchronization::Asynchronous,
                IsoUsage::Data,
                mps,
                interval,
            );
            CaptureStream {
                iface,
                ep,
                config,
                mps,
                interval,
            }
        });

        Uac2Class {
            control_iface,
            playback,
            capture,
            configured: false,
            playback_alt: 0,
            capture_alt: 0,
            muted: false,
            volume: 0, // 0 dB until the host says otherwise
            control_changed: false,
        }
    }
}

// ─── Stream state ────────────────────────────────────────────────────────────

struct PlaybackStream<'a, B: UsbBus> {
    iface: InterfaceNumber,
    ep: EndpointOut<'a, B>,
    config: StreamConfig,
    mps: u16,
    interval: u8,
}

struct CaptureStream<'a, B: UsbBus> {
    iface: InterfaceNumber,
    ep: EndpointIn<'a, B>,
    config: StreamConfig,
    mps: u16,
    interval: u8,
}

/// A mute or volume change the host asked for.
///
/// Returned once by [`Uac2Class::take_control_change`], so the application can
/// push it into the codec without doing I2C work in the control handler.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ControlChange {
    /// Current mute state.
    pub muted: bool,
    /// Current volume in 1/256 dB.
    pub volume: i16,
}

// ─── Uac2Class ───────────────────────────────────────────────────────────────

/// USB Audio Class 2.0 device class.
///
/// The host activates a stream by selecting alternate setting 1 on its
/// AudioStreaming interface; alternate setting 0 shuts it down.
pub struct Uac2Class<'a, B: UsbBus> {
    control_iface: InterfaceNumber,
    playback: Option<PlaybackStream<'a, B>>,
    capture: Option<CaptureStream<'a, B>>,
    configured: bool,
    playback_alt: u8,
    capture_alt: u8,
    muted: bool,
    volume: i16,
    control_changed: bool,
}

impl<B: UsbBus> Uac2Class<'_, B> {
    // ── Data path ───────────────────────────────────────────────────────────

    /// Read one packet of the playback stream (host → device).
    ///
    /// [`UsbError::WouldBlock`] when
    /// the host has not sent a new packet yet,
    /// [`UsbError::InvalidState`]
    /// when the stream is not active.
    pub fn read(&self, buf: &mut [u8]) -> UsbResult<usize> {
        let stream = self.playback.as_ref().ok_or(UsbError::InvalidState)?;
        if !self.configured || self.playback_alt == 0 {
            return Err(UsbError::InvalidState);
        }
        stream.ep.read(buf)
    }

    /// Hand one packet to the capture stream (device → host).
    ///
    /// [`UsbError::WouldBlock`] when
    /// the previous packet has not left yet, and
    /// [`UsbError::BufferOverflow`] when `data` is longer than the endpoint's
    /// maximum packet size — an isochronous packet of the wrong length
    /// desynchronises the host's stream, so it is rejected rather than quietly
    /// shortened.
    pub fn write(&self, data: &[u8]) -> UsbResult<usize> {
        let stream = self.capture.as_ref().ok_or(UsbError::InvalidState)?;
        if !self.configured || self.capture_alt == 0 {
            return Err(UsbError::InvalidState);
        }
        if data.len() > stream.ep.max_packet_size() as usize {
            return Err(UsbError::BufferOverflow);
        }
        stream.ep.write(data)
    }

    /// Whether the device was configured by the host.
    pub fn is_configured(&self) -> bool {
        self.configured
    }

    /// Whether the playback stream (alternate setting 1) is active.
    pub fn playback_active(&self) -> bool {
        self.configured && self.playback.is_some() && self.playback_alt != 0
    }

    /// Whether the capture stream (alternate setting 1) is active.
    pub fn capture_active(&self) -> bool {
        self.configured && self.capture.is_some() && self.capture_alt != 0
    }

    /// Largest packet the host may send to the playback endpoint.
    pub fn playback_packet_size(&self) -> Option<u16> {
        self.playback.as_ref().map(|s| s.mps)
    }

    /// Largest packet the capture endpoint accepts.
    pub fn capture_packet_size(&self) -> Option<u16> {
        self.capture.as_ref().map(|s| s.mps)
    }

    // ── Controls ────────────────────────────────────────────────────────────

    /// Current mute state as requested by the host.
    pub fn muted(&self) -> bool {
        self.muted
    }

    /// Current volume in 1/256 dB as requested by the host.
    pub fn volume(&self) -> i16 {
        self.volume
    }

    /// Returns the current settings once after the host changed them.
    pub fn take_control_change(&mut self) -> Option<ControlChange> {
        if !self.control_changed {
            return None;
        }
        self.control_changed = false;
        Some(ControlChange {
            muted: self.muted,
            volume: self.volume,
        })
    }

    // ── Descriptor helpers ──────────────────────────────────────────────────

    fn stream_count(&self) -> u8 {
        u8::from(self.playback.is_some()) + u8::from(self.capture.is_some())
    }

    /// `wTotalLength` of the AudioControl interface: every class-specific
    /// descriptor inside it, including the two-byte header of each.
    fn ac_total_length(&self) -> u16 {
        // AC header: 9 bytes plus one interface number per stream.
        let mut total = 9 + u16::from(self.stream_count());
        // Clock source, shared by both directions.
        total += 8;
        if let Some(stream) = &self.playback {
            total += 17; // input terminal
            total += 10 + 4 * u16::from(stream.config.channels); // feature unit
            total += 12; // output terminal
        }
        if self.capture.is_some() {
            total += 17; // input terminal
            total += 12; // output terminal
        }
        total
    }

    fn write_ac_header(&self, w: &mut DescriptorWriter) -> UsbResult<()> {
        let total = self.ac_total_length();
        // Seven fixed bytes plus one interface number per stream.
        let mut body = [0u8; 7 + 8];
        body[0] = AC_HEADER;
        body[1] = 0x00; // bcdADC = 0x0200 (UAC 2.0)
        body[2] = 0x02;
        body[3] = 0x00; // bCategory: undefined
        body[4] = total as u8;
        body[5] = (total >> 8) as u8;
        body[6] = 0x00; // bmControls: no clock/interrupt controls at function level
        let mut used = 7;
        if let Some(stream) = &self.playback {
            body[used] = stream.iface.into();
            used += 1;
        }
        if let Some(stream) = &self.capture {
            body[used] = stream.iface.into();
            used += 1;
        }
        w.write(CS_INTERFACE, &body[..used])
    }

    fn write_clock_source(&self, w: &mut DescriptorWriter) -> UsbResult<()> {
        w.write(
            CS_INTERFACE,
            &[
                AC_CLOCK_SOURCE,
                CLOCK_ID,
                // Internal fixed clock, not locked to the USB frame timing.
                0x01,
                // Sampling Frequency Control: readable and settable.
                0x03,
                0x00, // bAssocTerminal
                0x00, // iClockSource
            ],
        )
    }

    fn write_input_terminal(
        &self,
        w: &mut DescriptorWriter,
        id: u8,
        terminal_type: TerminalType,
        cfg: &StreamConfig,
    ) -> UsbResult<()> {
        let tt: u16 = terminal_type.into();
        let cc = cfg.channel_config();
        w.write(
            CS_INTERFACE,
            &[
                AC_INPUT_TERMINAL,
                id,
                tt as u8,
                (tt >> 8) as u8,
                0x00, // bAssocTerminal
                CLOCK_ID,
                cfg.channels,
                cc as u8,
                (cc >> 8) as u8,
                (cc >> 16) as u8,
                (cc >> 24) as u8,
                0x00, // iChannelNames
                0x00, // bmControls: no copy/connector controls
                0x00,
                0x00, // iTerminal
            ],
        )
    }

    fn write_output_terminal(
        &self,
        w: &mut DescriptorWriter,
        id: u8,
        terminal_type: TerminalType,
        source_id: u8,
    ) -> UsbResult<()> {
        let tt: u16 = terminal_type.into();
        w.write(
            CS_INTERFACE,
            &[
                AC_OUTPUT_TERMINAL,
                id,
                tt as u8,
                (tt >> 8) as u8,
                0x00, // bAssocTerminal
                source_id,
                CLOCK_ID,
                0x00, // bmControls
                0x00,
                0x00, // iTerminal
            ],
        )
    }

    fn write_feature_unit(
        &self,
        w: &mut DescriptorWriter,
        id: u8,
        source_id: u8,
        channels: u8,
    ) -> UsbResult<()> {
        let mut body = [0u8; 42];
        body[0] = AC_FEATURE_UNIT;
        body[1] = id;
        body[2] = source_id;
        let master = FU_MUTE_SUPPORTED | FU_VOLUME_SUPPORTED;
        body[3..7].copy_from_slice(&master.to_le_bytes());
        // Per-channel controls stay at zero: the codec is mono and the master
        // control is enough.
        let used = 7 + 4 * usize::from(channels) + 1;
        body[used - 1] = 0x00; // iFeature
        w.write(CS_INTERFACE, &body[..used])
    }

    #[allow(clippy::too_many_arguments)]
    fn write_as_interface(
        &self,
        w: &mut DescriptorWriter,
        iface: InterfaceNumber,
        ep_address: EndpointAddress,
        mps: u16,
        interval: u8,
        cfg: &StreamConfig,
        terminal_link: u8,
        is_capture: bool,
    ) -> UsbResult<()> {
        // Alternate setting 0: no endpoint, the stream is idle.
        w.interface(
            iface,
            0,
            UAC_CLASS,
            UAC_SUBCLASS_AUDIOSTREAMING,
            UAC_PROTOCOL_20,
        )?;

        // Alternate setting 1: the isochronous data endpoint.
        w.interface_alt(
            iface,
            1,
            1,
            UAC_CLASS,
            UAC_SUBCLASS_AUDIOSTREAMING,
            UAC_PROTOCOL_20,
        )?;

        let cc = cfg.channel_config();

        // Class-Specific AS Interface descriptor (§4.9.2).
        w.write(
            CS_INTERFACE,
            &[
                AS_GENERAL,
                terminal_link,
                0x00, // bmControls: no active-alt-setting / valid-alt-settings control
                FORMAT_TYPE_I,
                FORMAT_PCM as u8,
                (FORMAT_PCM >> 8) as u8,
                (FORMAT_PCM >> 16) as u8,
                (FORMAT_PCM >> 24) as u8,
                cfg.channels,
                cc as u8,
                (cc >> 8) as u8,
                (cc >> 16) as u8,
                (cc >> 24) as u8,
                0x00, // iChannelNames
            ],
        )?;

        // Type I Format Type descriptor (§2.3.1.6).
        let Rates::Discrete(rates) = &cfg.rates;
        w.write_with(CS_INTERFACE, |buf| {
            if buf.len() < 5 {
                return Err(UsbError::BufferOverflow);
            }
            buf[0] = AS_FORMAT_TYPE;
            buf[1] = FORMAT_TYPE_I;
            buf[2] = cfg.format.bytes();
            buf[3] = cfg.format.bits();
            buf[4] = rates.len() as u8;
            let mut used = 5;
            for rate in *rates {
                if used + 3 > buf.len() {
                    return Err(UsbError::BufferOverflow);
                }
                buf[used] = *rate as u8;
                buf[used + 1] = (*rate >> 8) as u8;
                buf[used + 2] = (*rate >> 16) as u8;
                used += 3;
            }
            Ok(used)
        })?;

        // Standard endpoint descriptor.
        let ep_type = if is_capture {
            IsoSynchronization::Asynchronous
        } else {
            IsoSynchronization::None
        };
        w.endpoint(
            ep_address,
            crate::endpoint::EndpointType::Isochronous {
                synchronization: ep_type,
                usage: IsoUsage::Data,
            },
            mps,
            interval,
        )?;

        // Class-Specific AS Isochronous Audio Data Endpoint descriptor
        // (§4.10.1.2): usage type "data", no pitch/overrun controls.
        w.write(CS_ENDPOINT, &[EP_GENERAL, 0x00, 0x00, 0x00, 0x00, 0x00])
    }
}

// ─── UsbClass implementation ─────────────────────────────────────────────────

impl<B: UsbBus> UsbClass<B> for Uac2Class<'_, B> {
    fn configuration_descriptors(&self, w: &mut DescriptorWriter) -> UsbResult<()> {
        // No IAD by default: `DescriptorWriter::iad` only emits one when the
        // device was built with `composite_with_iads`.
        w.iad(
            self.control_iface,
            1 + self.stream_count(),
            UAC_CLASS,
            0x00,
            0x00,
        )?;

        // ── AudioControl interface ──────────────────────────────────────────
        w.interface(
            self.control_iface,
            0,
            UAC_CLASS,
            UAC_SUBCLASS_AUDIOCONTROL,
            UAC_PROTOCOL_20,
        )?;
        self.write_ac_header(w)?;
        self.write_clock_source(w)?;

        if let Some(stream) = &self.playback {
            self.write_input_terminal(
                w,
                PLAYBACK_IN_TERMINAL,
                TerminalType::UsbStreaming,
                &stream.config,
            )?;
            self.write_feature_unit(
                w,
                PLAYBACK_FEATURE_UNIT,
                PLAYBACK_IN_TERMINAL,
                stream.config.channels,
            )?;
            self.write_output_terminal(
                w,
                PLAYBACK_OUT_TERMINAL,
                stream.config.terminal_type,
                PLAYBACK_FEATURE_UNIT,
            )?;
        }

        if let Some(stream) = &self.capture {
            self.write_input_terminal(
                w,
                CAPTURE_IN_TERMINAL,
                stream.config.terminal_type,
                &stream.config,
            )?;
            self.write_output_terminal(
                w,
                CAPTURE_OUT_TERMINAL,
                TerminalType::UsbStreaming,
                CAPTURE_IN_TERMINAL,
            )?;
        }

        // ── AudioStreaming interfaces ───────────────────────────────────────
        if let Some(stream) = &self.playback {
            self.write_as_interface(
                w,
                stream.iface,
                stream.ep.address(),
                stream.mps,
                stream.interval,
                &stream.config,
                PLAYBACK_IN_TERMINAL,
                false,
            )?;
        }
        if let Some(stream) = &self.capture {
            self.write_as_interface(
                w,
                stream.iface,
                stream.ep.address(),
                stream.mps,
                stream.interval,
                &stream.config,
                CAPTURE_OUT_TERMINAL,
                true,
            )?;
        }

        Ok(())
    }

    fn control_in(&mut self, xfer: ControlIn<'_, B>) {
        let req = xfer.request();
        if req.request_type != RequestType::Class || req.recipient != Recipient::Interface {
            return;
        }

        // wIndex = (entity << 8) | interface, wValue = (selector << 8) | channel.
        let entity = (req.index >> 8) as u8;
        let selector = (req.value >> 8) as u8;
        // UAC 2.0 carries the direction in bmRequestType: a host asks for CUR
        // and RANGE with the same request code it uses to set them (0x01 and
        // 0x02), not with the UAC 1.0 `| 0x80` form. Accept both.
        let request = match req.request {
            0x01 if req.direction == crate::endpoint::Direction::In => GET_CUR,
            0x02 if req.direction == crate::endpoint::Direction::In => GET_RANGE,
            other => other,
        };

        match entity {
            CLOCK_ID => {
                let rate: u32 = self.clock_rate();
                match (request, selector) {
                    (GET_CUR, CS_SAM_FREQ) | (GET_DEF, CS_SAM_FREQ) => {
                        let _ = xfer.accept_with(&rate.to_le_bytes());
                    }
                    (GET_RANGE, CS_SAM_FREQ) => {
                        // One triplet: min, max, resolution (0 = discrete).
                        let mut data = [0u8; 14];
                        data[..2].copy_from_slice(&1u16.to_le_bytes());
                        data[2..6].copy_from_slice(&rate.to_le_bytes());
                        data[6..10].copy_from_slice(&rate.to_le_bytes());
                        data[10..14].copy_from_slice(&0u32.to_le_bytes());
                        let _ = xfer.accept_with(&data);
                    }
                    (GET_MIN, CS_SAM_FREQ) | (GET_MAX, CS_SAM_FREQ) => {
                        let _ = xfer.accept_with(&rate.to_le_bytes());
                    }
                    (GET_RES, CS_SAM_FREQ) => {
                        let _ = xfer.accept_with(&0u32.to_le_bytes());
                    }
                    (GET_LEN, CS_SAM_FREQ) => {
                        let _ = xfer.accept_with(&[4]);
                    }
                    (GET_INFO, CS_SAM_FREQ) => {
                        let _ = xfer.accept_with(&[INFO_READ_WRITE]);
                    }
                    (GET_CUR, CS_CLOCK_VALID) => {
                        // The clock is locked as long as the stream is running.
                        let _ = xfer.accept_with(&[0x01]);
                    }
                    (GET_INFO, CS_CLOCK_VALID) => {
                        let _ = xfer.accept_with(&[INFO_READ_ONLY]);
                    }
                    (GET_LEN, CS_CLOCK_VALID) => {
                        let _ = xfer.accept_with(&[1]);
                    }
                    _ => {
                        let _ = xfer.reject();
                    }
                }
            }
            PLAYBACK_FEATURE_UNIT => self.feature_unit_in(xfer, request, selector),
            _ => {}
        }
    }

    fn control_out(&mut self, xfer: ControlOut<'_, B>) {
        let req = xfer.request();
        if req.request_type != RequestType::Class || req.recipient != Recipient::Interface {
            return;
        }

        let entity = (req.index >> 8) as u8;
        let selector = (req.value >> 8) as u8;
        let channel = (req.value & 0xff) as u8;

        match entity {
            CLOCK_ID => {
                if req.request == SET_CUR && selector == CS_SAM_FREQ {
                    let data = xfer.data();
                    let rate = if data.len() >= 4 {
                        u32::from_le_bytes([data[0], data[1], data[2], data[3]])
                    } else {
                        0
                    };
                    if self.accepts_rate(rate) {
                        let _ = xfer.accept();
                    } else {
                        let _ = xfer.reject();
                    }
                } else {
                    let _ = xfer.reject();
                }
            }
            PLAYBACK_FEATURE_UNIT if req.request == SET_CUR && channel == 0 => {
                let data = xfer.data();
                match selector {
                    FU_MUTE if !data.is_empty() => {
                        self.muted = data[0] != 0;
                        self.control_changed = true;
                        let _ = xfer.accept();
                    }
                    FU_VOLUME if data.len() >= 2 => {
                        let raw = i16::from_le_bytes([data[0], data[1]]);
                        self.volume = raw.clamp(VOLUME_MIN, VOLUME_MAX);
                        self.control_changed = true;
                        let _ = xfer.accept();
                    }
                    _ => {
                        let _ = xfer.reject();
                    }
                }
            }
            _ => {}
        }
    }

    fn configure(&mut self) {
        self.configured = true;
    }

    fn deconfigure(&mut self) {
        self.configured = false;
        self.playback_alt = 0;
        self.capture_alt = 0;
    }

    fn reset(&mut self) {
        self.deconfigure();
    }

    fn alt_setting(&mut self, interface: InterfaceNumber) -> Option<u8> {
        if self.playback.as_ref().is_some_and(|s| s.iface == interface) {
            return Some(self.playback_alt);
        }
        if self.capture.as_ref().is_some_and(|s| s.iface == interface) {
            return Some(self.capture_alt);
        }
        None
    }

    fn set_alt_setting(&mut self, interface: InterfaceNumber, alt: u8) -> bool {
        if alt > 1 {
            return false;
        }
        if self.playback.as_ref().is_some_and(|s| s.iface == interface) {
            self.playback_alt = alt;
            return true;
        }
        if self.capture.as_ref().is_some_and(|s| s.iface == interface) {
            self.capture_alt = alt;
            return true;
        }
        false
    }
}

impl<B: UsbBus> Uac2Class<'_, B> {
    /// The sampling rate the host is told about.
    ///
    /// UAC 2.0 resolves a rate list through the Clock Source, so the clock
    /// answers with the (single) rate the streams run at. A stream list with
    /// more than one rate would need a clock per rate set; the streams here are
    /// configured with one rate.
    fn clock_rate(&self) -> u32 {
        self.playback
            .as_ref()
            .map(|s| s.config.rates.highest())
            .or_else(|| self.capture.as_ref().map(|s| s.config.rates.highest()))
            .unwrap_or(48_000)
    }

    fn accepts_rate(&self, rate: u32) -> bool {
        let playback_ok = self
            .playback
            .as_ref()
            .is_none_or(|s| s.config.rates.contains(rate));
        let capture_ok = self
            .capture
            .as_ref()
            .is_none_or(|s| s.config.rates.contains(rate));
        playback_ok && capture_ok
    }

    fn feature_unit_in(&self, xfer: ControlIn<'_, B>, request: u8, selector: u8) {
        let channel = (xfer.request().value & 0xff) as u8;
        // Only the master channel of the playback feature unit has controls.
        if channel != 0 {
            let _ = xfer.reject();
            return;
        }
        match (request, selector) {
            (GET_CUR, FU_MUTE) => {
                let _ = xfer.accept_with(&[u8::from(self.muted)]);
            }
            (GET_RANGE, FU_MUTE) => {
                // One triplet: min, max, resolution.
                let _ = xfer.accept_with(&[1, 0, 0, 1, 1]);
            }
            (GET_MIN, FU_MUTE) => {
                let _ = xfer.accept_with(&[0]);
            }
            (GET_MAX, FU_MUTE) => {
                let _ = xfer.accept_with(&[1]);
            }
            (GET_RES, FU_MUTE) => {
                let _ = xfer.accept_with(&[1]);
            }
            (GET_LEN, FU_MUTE) => {
                let _ = xfer.accept_with(&[1]);
            }
            (GET_INFO, FU_MUTE) => {
                let _ = xfer.accept_with(&[INFO_READ_WRITE]);
            }
            (GET_DEF, FU_MUTE) => {
                let _ = xfer.accept_with(&[0]);
            }
            (GET_CUR, FU_VOLUME) => {
                let _ = xfer.accept_with(&self.volume.to_le_bytes());
            }
            (GET_RANGE, FU_VOLUME) => {
                let mut data = [0u8; 8];
                data[..2].copy_from_slice(&1u16.to_le_bytes());
                data[2..4].copy_from_slice(&VOLUME_MIN.to_le_bytes());
                data[4..6].copy_from_slice(&VOLUME_MAX.to_le_bytes());
                data[6..8].copy_from_slice(&VOLUME_RES.to_le_bytes());
                let _ = xfer.accept_with(&data);
            }
            (GET_MIN, FU_VOLUME) => {
                let _ = xfer.accept_with(&VOLUME_MIN.to_le_bytes());
            }
            (GET_MAX, FU_VOLUME) => {
                let _ = xfer.accept_with(&VOLUME_MAX.to_le_bytes());
            }
            (GET_RES, FU_VOLUME) => {
                let _ = xfer.accept_with(&VOLUME_RES.to_le_bytes());
            }
            (GET_LEN, FU_VOLUME) => {
                let _ = xfer.accept_with(&[2]);
            }
            (GET_INFO, FU_VOLUME) => {
                let _ = xfer.accept_with(&[INFO_READ_WRITE]);
            }
            (GET_DEF, FU_VOLUME) => {
                let _ = xfer.accept_with(&VOLUME_MAX.to_le_bytes());
            }
            _ => {
                let _ = xfer.reject();
            }
        }
    }
}
