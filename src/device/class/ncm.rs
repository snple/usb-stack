//! CDC NCM (USB Communication Device Class – Network Control Model).
//!
//! Presents an Ethernet interface to the host. The host sends and receives
//! Ethernet frames inside NCM Transfer Blocks (NTBs); this class assembles and
//! validates the incoming blocks, hands the frames to the application, and
//! packs outgoing frames into NTB-16 blocks. The host-facing interface is the
//! same one `cdc_ncm` (Linux) and `usbncm.sys` (Windows 10/11) use, so no
//! driver installation is needed.
//!
//! # Layout
//!
//! ```text
//!   Communication interface ── notification endpoint (interrupt IN)
//!     Header / Union / Ethernet Networking / NCM descriptors
//!   Data interface alt 0 ───── no endpoints
//!   Data interface alt 1 ───── bulk IN + bulk OUT
//! ```
//!
//! The host selects alternate setting 1 on the data interface when it opens
//! the link; only then does the class move frames. Link-state changes are
//! reported with the NCM notifications (`NETWORK_CONNECTION` and
//! `CONNECTION_SPEED_CHANGE`).
//!
//! Windows binds its built-in NCM driver (`usbncm.sys`) when the function
//! advertises the `WINNCM` compatible ID. The class answers
//! `GET_DESCRIPTOR(BOS)` and the Microsoft OS 2.0 vendor request with that ID;
//! build the device with [`composite_with_iads`](crate::device::UsbDeviceBuilder::composite_with_iads)
//! so both interfaces are grouped into one function.
//!
//! # Buffers
//!
//! NTB buffers are caller-provided, like the DMA rings of a network driver, so
//! the amount of RAM this class costs is visible at the call site. Both
//! buffers must hold at least [`MIN_NTB_SIZE`] bytes, the smallest NTB size the
//! NCM specification lets a host select.
//!
//! # Example
//!
//! ```ignore
//! use my_hal_usb::{UsbBusAllocator, UsbDeviceBuilder};
//! use my_hal_usb::class::ncm::{Ncm, NcmBuffers, NcmConfig};
//!
//! static mut NCM_BUFFERS: NcmBuffers<2048, 2048> = NcmBuffers::new();
//!
//! let alloc = UsbBusAllocator::new(MyBus::new(/* peripheral */));
//! // SAFETY: the buffers are used only by this class, for the whole run.
//! let buffers = unsafe { &mut *core::ptr::addr_of_mut!(NCM_BUFFERS) };
//! let mut ncm = Ncm::new(&alloc, buffers, NcmConfig::default());
//! let mut dev = UsbDeviceBuilder::new(&alloc, 0x1234, 0x5678)
//!     .product("USB Ethernet")
//!     .composite_with_iads()
//!     .usb_rev(0x0210) // BOS descriptors are a USB 2.1 feature
//!     .build();
//!
//! loop {
//!     dev.poll(&mut [&mut ncm]);
//!     let mut frame = [0u8; 1514];
//!     if let Ok(n) = ncm.read(&mut frame) {
//!         ncm.write(&frame[..n]).ok();
//!     }
//! }
//! ```

use core::cmp::min;

use crate::descriptor::{
    cdc_descriptor, cdc_protocol, cdc_subclass, class_code, descriptor_type, lang_id,
};
use crate::device::bus::{InterfaceNumber, StringIndex, UsbBus, UsbBusAllocator};
use crate::device::class::UsbClass;
use crate::device::control::{ControlIn, ControlOut};
use crate::device::descriptor::DescriptorWriter;
use crate::device::endpoint::{EndpointIn, EndpointOut};
use crate::device::error::{UsbError, UsbResult};
use crate::endpoint::EndpointAddress;
use crate::request::{Recipient, RequestType, StandardRequest};

/// Smallest NTB buffer the NCM specification allows a host to select.
pub const MIN_NTB_SIZE: usize = 2048;

/// CDC NCM class-specific request codes (NCM 1.0 §6.2).
///
/// The full table is kept here even though some requests are not implemented
/// with the advertised capabilities.
#[allow(dead_code)]
mod req {
    pub const SET_ETHERNET_MULTICAST_FILTERS: u8 = 0x40;
    pub const SET_ETHERNET_POWER_MANAGEMENT_PATTERN_FILTER: u8 = 0x41;
    pub const GET_ETHERNET_POWER_MANAGEMENT_PATTERN_FILTER: u8 = 0x42;
    pub const SET_ETHERNET_PACKET_FILTER: u8 = 0x43;
    pub const GET_ETHERNET_STATISTIC: u8 = 0x44;
    pub const GET_NTB_PARAMETERS: u8 = 0x80;
    pub const GET_NET_ADDRESS: u8 = 0x81;
    pub const SET_NET_ADDRESS: u8 = 0x82;
    pub const GET_NTB_FORMAT: u8 = 0x83;
    pub const SET_NTB_FORMAT: u8 = 0x84;
    pub const GET_NTB_INPUT_SIZE: u8 = 0x85;
    pub const SET_NTB_INPUT_SIZE: u8 = 0x86;
    pub const GET_MAX_DATAGRAM_SIZE: u8 = 0x87;
    pub const SET_MAX_DATAGRAM_SIZE: u8 = 0x88;
    pub const GET_CRC_MODE: u8 = 0x89;
    pub const SET_CRC_MODE: u8 = 0x8A;
}

/// NCM notification codes (NCM 1.0 §6.3).
mod notif {
    pub const NETWORK_CONNECTION: u8 = 0x00;
    pub const CONNECTION_SPEED_CHANGE: u8 = 0x2A;
}

/// `bmNetworkCapabilities` bits of the NCM functional descriptor.
pub mod capabilities {
    /// The device accepts `SET_ETHERNET_PACKET_FILTER`.
    pub const ETHERNET_FILTER: u8 = 1 << 0;
    /// The device accepts `GET_NET_ADDRESS` / `SET_NET_ADDRESS`.
    pub const NET_ADDRESS: u8 = 1 << 1;
    /// The device accepts encapsulated commands.
    pub const ENCAPSULATED_COMMAND: u8 = 1 << 2;
    /// The device accepts `GET/SET_MAX_DATAGRAM_SIZE`.
    pub const MAX_DATAGRAM_SIZE: u8 = 1 << 3;
    /// The device accepts `GET/SET_CRC_MODE`.
    pub const CRC_MODE: u8 = 1 << 4;
    /// The device accepts `GET/SET_NTB_INPUT_SIZE`.
    pub const NTB_INPUT_SIZE: u8 = 1 << 5;
}

/// Capabilities this implementation answers.
const SUPPORTED_CAPABILITIES: u8 = capabilities::ETHERNET_FILTER | capabilities::NTB_INPUT_SIZE;

/// NTB-16 header signature (`"NCMH"` little-endian).
const NTH16_SIGNATURE: u32 = 0x484D_434E;
/// NDP-16 signature without a CRC (`"NCM0"` little-endian).
const NDP16_SIGNATURE_NO_CRC: u32 = 0x304D_434E;
/// NDP-16 signature with a CRC (`"NCM1"` little-endian).
const NDP16_SIGNATURE_CRC: u32 = 0x314D_434E;
/// Size of the NTB-16 header (signature, header length, sequence, block
/// length, NDP index).
const NTH16_LEN: usize = 12;
/// Size of an NDP-16 header (signature, length, next index).
const NDP16_LEN: usize = 8;
/// Size of one NDP-16 datagram pointer plus the terminator.
const NDP16_ENTRY_LEN: usize = 4;

/// Microsoft OS 2.0 descriptor-set length.
const MS_OS_20_LEN: usize = 178;
/// Vendor request that returns the Microsoft OS 2.0 descriptor set.
const MS_OS_20_VENDOR_CODE: u8 = 1;
/// `wIndex` selecting the Microsoft OS 2.0 descriptor set.
const MS_OS_20_DESCRIPTOR_INDEX: u16 = 7;

/// BOS descriptor with the Microsoft OS 2.0 platform capability.
///
/// Windows reads this to find the `WINNCM` compatible ID, which makes it load
/// its built-in NCM driver (`usbncm.sys`).
const BOS_DESCRIPTOR: [u8; 33] = [
    5,
    descriptor_type::BOS,
    33,
    0, // wTotalLength
    1, // bNumDeviceCaps
    // Platform capability, 28 bytes.
    28,
    descriptor_type::DEVICE_CAPABILITY,
    5, // PLATFORM
    0, // bReserved
    0xDF,
    0x60,
    0xDD,
    0xD8,
    0x89,
    0x45,
    0xC7,
    0x4C,
    0x9C,
    0xD2,
    0x65,
    0x9D,
    0x9E,
    0x64,
    0x8A,
    0x9F, // MS OS 2.0 UUID
    0x00,
    0x00,
    0x03,
    0x06, // dwWindowsVersion 6.3
    MS_OS_20_LEN as u8,
    (MS_OS_20_LEN >> 8) as u8,
    MS_OS_20_VENDOR_CODE,
    0, // bAltEnumCode
];

/// NCM configuration.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NcmConfig {
    /// MAC address advertised to the host.
    ///
    /// The default is the locally administered unicast address
    /// `02:00:00:00:00:01`.
    pub mac_address: [u8; 6],
    /// Largest Ethernet frame (header included, FCS excluded) the host may
    /// send or receive.
    pub max_segment_size: u16,
    /// `bmNetworkCapabilities` advertised in the NCM functional descriptor.
    ///
    /// Unsupported bits are masked out by [`Ncm::new`].
    pub capabilities: u8,
    /// Datagrams per NTB advertised in the NTB parameters.
    ///
    /// Used both for the NTBs the host sends and for the ones the device
    /// builds. The NCM headers must still fit in the caller's buffers.
    pub max_datagrams: u16,
}

impl Default for NcmConfig {
    fn default() -> Self {
        Self {
            mac_address: [0x02, 0x00, 0x00, 0x00, 0x00, 0x01],
            max_segment_size: 1514,
            capabilities: SUPPORTED_CAPABILITIES,
            max_datagrams: 8,
        }
    }
}

/// NTB buffers handed to [`Ncm`].
///
/// `RX` holds one incoming NTB while its datagrams are handed out; `TX` holds
/// one outgoing NTB while it is being transmitted. [`Ncm::new`] asserts that
/// both are at least [`MIN_NTB_SIZE`].
pub struct NcmBuffers<const RX: usize, const TX: usize> {
    rx: [u8; RX],
    tx: [u8; TX],
}

impl<const RX: usize, const TX: usize> NcmBuffers<RX, TX> {
    /// Zeroed buffers, usable in `static` initialisers.
    pub const fn new() -> Self {
        Self {
            rx: [0; RX],
            tx: [0; TX],
        }
    }
}

impl<const RX: usize, const TX: usize> Default for NcmBuffers<RX, TX> {
    fn default() -> Self {
        Self::new()
    }
}

/// Counters kept by [`Ncm`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NcmStats {
    /// Frames received from the host and returned by [`Ncm::read`].
    pub rx_frames: u32,
    /// Frames queued in an NTB for the host.
    pub tx_frames: u32,
    /// Incoming NTBs or NDPs that failed validation.
    pub rx_errors: u32,
    /// Outgoing NTBs abandoned because of a bus error or a configuration
    /// change.
    pub tx_dropped: u32,
}

/// CDC NCM Ethernet device class.
///
/// Construct with [`Ncm::new`] and register it with
/// [`UsbDeviceBuilder`](crate::device::UsbDeviceBuilder) like any other class.
/// The host sees an Ethernet interface after it selects alternate setting 1 on
/// the data interface.
pub struct Ncm<'a, B: UsbBus, const RX: usize = 2048, const TX: usize = 2048> {
    comm_if: InterfaceNumber,
    data_if: InterfaceNumber,
    notify: EndpointIn<'a, B>,
    bulk_in: EndpointIn<'a, B>,
    bulk_out: EndpointOut<'a, B>,

    mac: [u8; 6],
    mac_string: StringIndex,
    mac_text: [u8; 12],
    ms_os_20: [u8; MS_OS_20_LEN],
    max_segment_size: u16,
    capabilities: u8,
    link_bitrate: u32,

    configured: bool,
    data_alt: u8,
    packet_filter: u16,
    link_up: bool,

    /// Datagrams per NTB the host may put in one block (RX direction).
    max_datagrams: usize,
    /// Largest NTB the host may send us; bounded by `RX`.
    bounds: NtbBounds,
    /// Largest NTB we may build; the host can shrink it with
    /// `SET_NTB_INPUT_SIZE`.
    tx_max_size: usize,
    tx_max_datagrams: usize,

    rx: &'a mut [u8; RX],
    rx_len: usize,
    rx_ready: bool,
    rx_datagrams: usize,
    rx_index: usize,
    rx_ndp: usize,

    /// Limits from `SET_NTB_INPUT_SIZE` that arrive while a block is in
    /// flight; applied by [`Ncm::tx_reset`] once the endpoint is free.
    pending_limits: Option<(usize, usize)>,

    tx: &'a mut [u8; TX],
    tx_len: usize,
    tx_data_offset: usize,
    tx_datagrams: usize,
    tx_sequence: u16,
    tx_sending: bool,
    tx_offset: usize,
    /// A packet is loaded in the endpoint and its completion has not arrived.
    tx_packet_queued: bool,
    tx_zlp_sent: bool,

    notify_in_flight: bool,
    notify_speed: bool,
    notify_connection: bool,

    stats: NcmStats,
}

/// The slice of the NTB layout both directions share.
#[derive(Clone, Copy)]
struct NtbBounds {
    data_offset: usize,
    ndp_len: usize,
}

impl<B: UsbBus, const RX: usize, const TX: usize> Ncm<'_, B, RX, TX> {
    /// Build the NTB layout for `datagrams` pointers plus the terminator.
    fn bounds_for(datagrams: usize) -> NtbBounds {
        let ndp_len = NDP16_LEN + (datagrams + 1) * NDP16_ENTRY_LEN;
        NtbBounds {
            data_offset: NTH16_LEN + ndp_len,
            ndp_len,
        }
    }
}

impl<'a, B: UsbBus, const RX: usize, const TX: usize> Ncm<'a, B, RX, TX> {
    /// Create an NCM class and allocate its interfaces and endpoints.
    ///
    /// `buffers` must outlive the class; a `static mut` plus
    /// `core::ptr::addr_of_mut!` is the usual way to provide it.
    ///
    /// # Buffer size
    ///
    /// `RX` and `TX` must be at least [`MIN_NTB_SIZE`]; a smaller buffer fails
    /// to compile.
    pub fn new(
        alloc: &'a UsbBusAllocator<B>,
        buffers: &'a mut NcmBuffers<RX, TX>,
        config: NcmConfig,
    ) -> Self {
        const {
            assert!(
                RX >= MIN_NTB_SIZE,
                "NCM receive buffer must hold at least a 2048-byte NTB"
            );
            assert!(
                TX >= MIN_NTB_SIZE,
                "NCM transmit buffer must hold at least a 2048-byte NTB"
            );
        }

        let comm_if = alloc.interface();
        let data_if = alloc.interface();
        // bInterval is in milliseconds at full speed and in microframes at
        // high speed. 16 ms and 9 (32 ms) are the values hosts expect; using
        // the high-speed value on a full-speed bus would delay notifications
        // by seconds.
        let interval = if B::MAX_PACKET_SIZE > 64 { 9 } else { 16 };
        let notify = alloc.interrupt(16, interval);
        let bulk_size = B::MAX_PACKET_SIZE;
        let bulk_in = alloc.bulk(bulk_size);
        let bulk_out = alloc.bulk(bulk_size);
        let mac_string = alloc.string();

        let mac = config.mac_address;
        let max_datagrams = usize::from(config.max_datagrams.max(1));

        // The pointer array has to fit in the transmit buffer; reserve room
        // for the terminator and the headers.
        let tx_datagram_limit = (TX - NTH16_LEN - NDP16_LEN) / NDP16_ENTRY_LEN - 1;
        let tx_max_datagrams = max_datagrams.min(tx_datagram_limit).max(1);
        let bounds = Self::bounds_for(tx_max_datagrams);

        let NcmBuffers { rx, tx } = buffers;
        let mut this = Self {
            comm_if,
            data_if,
            notify,
            bulk_in,
            bulk_out,
            mac,
            mac_string,
            mac_text: mac_text(mac),
            ms_os_20: ms_os_20_descriptor(u8::from(comm_if)),
            max_segment_size: config.max_segment_size.max(1),
            capabilities: config.capabilities & SUPPORTED_CAPABILITIES,
            link_bitrate: if B::MAX_PACKET_SIZE > 64 {
                480_000_000
            } else {
                12_000_000
            },
            configured: false,
            data_alt: 0,
            packet_filter: 0,
            link_up: true,
            max_datagrams,
            bounds,
            tx_max_size: TX,
            tx_max_datagrams,
            rx,
            rx_len: 0,
            rx_ready: false,
            rx_datagrams: 0,
            rx_index: 0,
            rx_ndp: 0,
            pending_limits: None,
            tx,
            tx_len: 0,
            tx_data_offset: bounds.data_offset,
            tx_datagrams: 0,
            tx_sequence: 0,
            tx_sending: false,
            tx_offset: 0,
            tx_packet_queued: false,
            tx_zlp_sent: false,
            notify_in_flight: false,
            notify_speed: false,
            notify_connection: false,
            stats: NcmStats::default(),
        };
        this.tx_reset();
        this
    }

    // ── Public API ────────────────────────────────────────────────────────────

    /// The communication interface number.
    #[inline]
    pub fn communication_interface(&self) -> InterfaceNumber {
        self.comm_if
    }

    /// The data interface number.
    #[inline]
    pub fn data_interface(&self) -> InterfaceNumber {
        self.data_if
    }

    /// The interrupt IN endpoint used for link notifications.
    #[inline]
    pub fn notification_endpoint(&self) -> EndpointAddress {
        self.notify.address()
    }

    /// The bulk IN endpoint (device to host).
    #[inline]
    pub fn bulk_in_endpoint(&self) -> EndpointAddress {
        self.bulk_in.address()
    }

    /// The bulk OUT endpoint (host to device).
    #[inline]
    pub fn bulk_out_endpoint(&self) -> EndpointAddress {
        self.bulk_out.address()
    }

    /// The MAC address advertised to the host.
    #[inline]
    pub fn mac_address(&self) -> [u8; 6] {
        self.mac
    }

    /// `true` once the host has configured the device.
    #[inline]
    pub fn configured(&self) -> bool {
        self.configured
    }

    /// Current alternate setting of the data interface.
    #[inline]
    pub fn data_alt_setting(&self) -> u8 {
        self.data_alt
    }

    /// `true` when the host has selected the data interface's alternate
    /// setting 1, i.e. when frames can move.
    #[inline]
    pub fn link_active(&self) -> bool {
        self.configured && self.data_alt == 1
    }

    /// The packet filter requested by the host.
    ///
    /// The value is recorded for the application; the class itself sends every
    /// frame it is given and delivers every frame the host sends, because the
    /// caller owns the frame source and can filter there without the USB
    /// round-trip cost.
    #[inline]
    pub fn packet_filter(&self) -> u16 {
        self.packet_filter
    }

    /// `true` if the network link reported to the host is up.
    #[inline]
    pub fn link_up(&self) -> bool {
        self.link_up
    }

    /// Counters since the last reset.
    #[inline]
    pub fn stats(&self) -> NcmStats {
        self.stats
    }

    /// Tell the host whether the Ethernet link is up.
    ///
    /// Queues a `NETWORK_CONNECTION` notification when the value changes and
    /// the data interface is active.
    pub fn set_link_state(&mut self, up: bool) {
        if up == self.link_up {
            return;
        }
        self.link_up = up;
        self.notify_connection = true;
        self.notify_pump();
    }

    /// Read one Ethernet frame from the host.
    ///
    /// Frames arrive inside NTBs that may carry several datagrams; the next
    /// one is handed out on each call. Returns [`UsbError::WouldBlock`] when no
    /// frame is available, and [`UsbError::BufferOverflow`] when `buf` is too
    /// small for the next frame (the frame is kept, so a larger buffer can
    /// retry).
    pub fn read(&mut self, buf: &mut [u8]) -> UsbResult<usize> {
        if !self.link_active() {
            return Err(UsbError::InvalidState);
        }
        self.rx_pump();
        if !self.rx_ready {
            return Err(UsbError::WouldBlock);
        }

        // `rx_pump` only marks a block ready after the whole pointer array was
        // validated, so every index and length here is in bounds.
        let entry = self.rx_ndp + NDP16_LEN + self.rx_index * NDP16_ENTRY_LEN;
        let offset = get_u16(self.rx, entry) as usize;
        let len = get_u16(self.rx, entry + 2) as usize;
        if buf.len() < len {
            return Err(UsbError::BufferOverflow);
        }

        buf[..len].copy_from_slice(&self.rx[offset..offset + len]);
        self.rx_index += 1;
        self.stats.rx_frames = self.stats.rx_frames.wrapping_add(1);

        if self.rx_index >= self.rx_datagrams {
            self.rx_reset();
        }
        Ok(len)
    }

    /// Queue one Ethernet frame for the host and start its NTB immediately.
    ///
    /// This is the single-frame convenience wrapper around [`queue`](Self::queue)
    /// and [`flush`](Self::flush): use those directly to put several frames
    /// into one NTB. Returns [`UsbError::WouldBlock`] while the previous NTB is
    /// still in flight, and [`UsbError::BufferOverflow`] when the frame is
    /// larger than the configured segment size or does not fit the current NTB
    /// limit.
    pub fn write(&mut self, frame: &[u8]) -> UsbResult<usize> {
        let queued = self.queue(frame)?;
        self.tx_start();
        Ok(queued)
    }

    /// Append one Ethernet frame to the NTB under construction.
    ///
    /// The transfer is not started until [`flush`](Self::flush), so consecutive
    /// calls share one NTB and one host receive request. Returns
    /// [`UsbError::WouldBlock`] while a block is still in flight, and
    /// [`UsbError::BufferOverflow`] when the frame does not fit; the caller
    /// flushes the current block and retries the frame on the next pass.
    pub fn queue(&mut self, frame: &[u8]) -> UsbResult<usize> {
        if !self.link_active() {
            return Err(UsbError::InvalidState);
        }
        if frame.is_empty() || frame.len() > self.max_segment_size as usize {
            return Err(UsbError::BufferOverflow);
        }
        if self.tx_sending {
            // The previous NTB is still leaving; pump it so the caller can
            // retry as soon as it completes.
            self.tx_pump();
            if self.tx_sending {
                return Err(UsbError::WouldBlock);
            }
        }

        let aligned = align4(frame.len());
        if self.tx_len + aligned > self.tx_max_size || self.tx_datagrams >= self.tx_max_datagrams {
            return Err(UsbError::BufferOverflow);
        }

        let at = self.tx_len;
        self.tx[at..at + frame.len()].copy_from_slice(frame);
        self.tx[at + frame.len()..at + aligned].fill(0);

        let entry = NTH16_LEN + NDP16_LEN + self.tx_datagrams * NDP16_ENTRY_LEN;
        put_u16(self.tx, entry, at as u16);
        put_u16(self.tx, entry + 2, frame.len() as u16);
        self.tx_datagrams += 1;
        self.tx_len = at + aligned;
        put_u16(self.tx, 8, self.tx_len as u16);
        self.stats.tx_frames = self.stats.tx_frames.wrapping_add(1);

        Ok(frame.len())
    }

    /// Start transmitting the NTB built by [`queue`](Self::queue).
    ///
    /// [`write`](Self::write) already flushes a single frame; use this after
    /// queueing several frames, or when a partial block should go out.
    pub fn flush(&mut self) -> UsbResult<()> {
        if !self.link_active() {
            return Err(UsbError::InvalidState);
        }
        if self.tx_datagrams != 0 {
            self.tx_start();
        }
        Ok(())
    }

    // ── NTB helpers ───────────────────────────────────────────────────────────

    fn tx_reset(&mut self) {
        if let Some((size, datagrams)) = self.pending_limits.take() {
            self.apply_limits(size, datagrams);
        }
        self.tx_sequence = self.tx_sequence.wrapping_add(1);
        self.tx_len = self.tx_data_offset;
        self.tx_datagrams = 0;
        self.tx_sending = false;
        self.tx_offset = 0;
        self.tx_packet_queued = false;
        self.tx_zlp_sent = false;

        self.tx[..self.tx_data_offset].fill(0);
        put_u32(self.tx, 0, NTH16_SIGNATURE);
        put_u16(self.tx, 4, NTH16_LEN as u16);
        put_u16(self.tx, 6, self.tx_sequence);
        put_u16(self.tx, 8, self.tx_data_offset as u16);
        put_u16(self.tx, 10, NTH16_LEN as u16);
        put_u32(self.tx, NTH16_LEN, NDP16_SIGNATURE_NO_CRC);
        put_u16(self.tx, NTH16_LEN + 4, self.bounds.ndp_len as u16);
        put_u16(self.tx, NTH16_LEN + 6, 0);
    }

    fn tx_start(&mut self) {
        if !self.tx_sending {
            if self.tx_datagrams == 0 {
                return;
            }
            self.tx_sending = true;
            self.tx_offset = 0;
            self.tx_packet_queued = false;
            self.tx_zlp_sent = false;
        }
        self.tx_pump();
    }

    fn tx_pump(&mut self) {
        if !self.tx_sending || self.tx_packet_queued {
            return;
        }
        if !self.link_active() {
            self.tx_abort();
            return;
        }

        let max_packet = self.bulk_in.max_packet_size() as usize;
        if self.tx_offset < self.tx_len {
            // A backend that can keep the endpoint enabled across packets
            // takes the whole block in one transfer; the default bus returns
            // Unsupported and the loop below falls back to one packet at a
            // time.
            if self.tx_offset == 0 {
                match self.bulk_in.write_all(&self.tx[..self.tx_len]) {
                    Ok(n) if n == self.tx_len => {
                        self.tx_offset = n;
                        self.tx_packet_queued = true;
                        return;
                    }
                    Ok(_) => {
                        self.tx_abort();
                        return;
                    }
                    Err(UsbError::WouldBlock) => return,
                    Err(UsbError::Unsupported) | Err(UsbError::BufferOverflow) => {}
                    Err(_) => {
                        self.tx_abort();
                        return;
                    }
                }
            }
            let end = min(self.tx_offset + max_packet, self.tx_len);
            match self.bulk_in.write(&self.tx[self.tx_offset..end]) {
                Ok(n) if n != 0 => {
                    self.tx_offset += n;
                    self.tx_packet_queued = true;
                }
                // A bus that reports a zero-length packet for a non-empty
                // slice would never generate the completion this state
                // machine waits for, so abandon the block instead of hanging.
                Ok(_) => self.tx_abort(),
                Err(UsbError::WouldBlock) => {}
                Err(_) => self.tx_abort(),
            }
            return;
        }

        // Every byte left; the host only ends a bulk transfer on a short
        // packet, so a final full-size packet needs its zero-length terminator.
        if self.tx_len.is_multiple_of(max_packet) && !self.tx_zlp_sent {
            match self.bulk_in.write(&[]) {
                Ok(_) => {
                    self.tx_zlp_sent = true;
                    self.tx_packet_queued = true;
                }
                Err(UsbError::WouldBlock) => {}
                Err(_) => self.tx_abort(),
            }
            return;
        }

        // The last packet has completed and no terminator is needed.
        self.tx_reset();
    }

    fn tx_abort(&mut self) {
        self.stats.tx_dropped = self.stats.tx_dropped.wrapping_add(self.tx_datagrams as u32);
        self.tx_reset();
    }

    fn rx_reset(&mut self) {
        self.rx_len = 0;
        self.rx_ready = false;
        self.rx_datagrams = 0;
        self.rx_index = 0;
        self.rx_ndp = 0;
    }

    fn rx_pump(&mut self) {
        if !self.link_active() {
            return;
        }

        loop {
            // A complete NTB is waiting for the application; reception resumes
            // after the last datagram is read, so the endpoint backpressures
            // the host rather than overwriting frames.
            if self.rx_ready {
                return;
            }

            if self.rx_len >= NTH16_LEN {
                let sig = get_u32(self.rx, 0);
                let header_len = get_u16(self.rx, 4) as usize;
                let block_len = get_u16(self.rx, 8) as usize;
                if sig != NTH16_SIGNATURE
                    || header_len != NTH16_LEN
                    || block_len < NTH16_LEN + NDP16_LEN + 2 * NDP16_ENTRY_LEN
                    || block_len > RX
                {
                    self.stats.rx_errors = self.stats.rx_errors.wrapping_add(1);
                    self.rx_reset();
                    return;
                }
                if self.rx_len >= block_len {
                    self.rx_parse(block_len);
                    return;
                }
            }

            if self.rx_len >= RX {
                self.stats.rx_errors = self.stats.rx_errors.wrapping_add(1);
                self.rx_reset();
                return;
            }

            // The packet can never be longer than what is left: a valid NTB
            // ends at `block_len <= RX`, and its last packet is short.
            match self.bulk_out.read(&mut self.rx[self.rx_len..]) {
                // A zero-length packet is the terminator of a full-size NTB
                // transfer; in the middle of an NTB it means the host aborted.
                Ok(0) => {
                    if self.rx_len != 0 {
                        self.rx_reset();
                    }
                    return;
                }
                Ok(n) => self.rx_len += n,
                Err(UsbError::WouldBlock) => return,
                Err(_) => {
                    self.stats.rx_errors = self.stats.rx_errors.wrapping_add(1);
                    self.rx_reset();
                    return;
                }
            }
        }
    }

    /// Validate the NDP of a complete NTB and make its datagrams readable.
    fn rx_parse(&mut self, block_len: usize) {
        let ndp = get_u16(self.rx, 10) as usize;
        let ndp_len = if ndp + NDP16_LEN <= block_len {
            get_u16(self.rx, ndp + 4) as usize
        } else {
            0
        };
        let valid = ndp >= NTH16_LEN
            && ndp + NDP16_LEN <= block_len
            && ndp_len >= NDP16_LEN + 2 * NDP16_ENTRY_LEN
            && ndp + ndp_len <= block_len
            && get_u16(self.rx, ndp + 6) == 0
            && matches!(
                get_u32(self.rx, ndp),
                NDP16_SIGNATURE_NO_CRC | NDP16_SIGNATURE_CRC
            );

        if !valid {
            self.stats.rx_errors = self.stats.rx_errors.wrapping_add(1);
            self.rx_reset();
            return;
        }

        let entries = (ndp_len - NDP16_LEN) / NDP16_ENTRY_LEN;
        let data_start = ndp + ndp_len;
        let mut count = 0usize;
        let mut terminated = false;

        for index in 0..entries {
            let at = ndp + NDP16_LEN + index * NDP16_ENTRY_LEN;
            let offset = get_u16(self.rx, at) as usize;
            let len = get_u16(self.rx, at + 2) as usize;
            if offset == 0 && len == 0 {
                terminated = true;
                break;
            }
            if len == 0
                || len > self.max_segment_size as usize
                || offset < data_start
                || offset.checked_add(len).is_none_or(|end| end > block_len)
            {
                self.stats.rx_errors = self.stats.rx_errors.wrapping_add(1);
                self.rx_reset();
                return;
            }
            count += 1;
        }

        if !terminated {
            self.stats.rx_errors = self.stats.rx_errors.wrapping_add(1);
            self.rx_reset();
            return;
        }
        if count == 0 {
            // A legal but empty block; nothing to hand out.
            self.rx_reset();
            return;
        }

        self.rx_ndp = ndp;
        self.rx_datagrams = count;
        self.rx_index = 0;
        self.rx_ready = true;
    }

    // ── Notifications ─────────────────────────────────────────────────────────

    fn notify_reset(&mut self) {
        self.notify_speed = false;
        self.notify_connection = false;
        self.notify_in_flight = false;
    }

    fn notify_pump(&mut self) {
        if !self.link_active() || self.notify_in_flight {
            return;
        }

        if self.notify_speed {
            let mut packet = [0u8; 16];
            packet[0] = 0xA1; // device-to-host, class, interface
            packet[1] = notif::CONNECTION_SPEED_CHANGE;
            packet[4..6].copy_from_slice(&u16::from(u8::from(self.comm_if)).to_le_bytes());
            packet[6..8].copy_from_slice(&8u16.to_le_bytes());
            packet[8..12].copy_from_slice(&self.link_bitrate.to_le_bytes());
            packet[12..16].copy_from_slice(&self.link_bitrate.to_le_bytes());
            match self.notify.write(&packet) {
                Ok(n) if n != 0 => {
                    self.notify_speed = false;
                    self.notify_in_flight = true;
                }
                // A bus that accepted no byte would never complete the
                // transfer; drop the notification instead of waiting forever.
                Ok(_) => self.notify_speed = false,
                Err(UsbError::WouldBlock) => {}
                Err(_) => self.notify_speed = false,
            }
            return;
        }

        if self.notify_connection {
            let mut packet = [0u8; 8];
            packet[0] = 0xA1;
            packet[1] = notif::NETWORK_CONNECTION;
            packet[2..4].copy_from_slice(&(self.link_up as u16).to_le_bytes());
            packet[4..6].copy_from_slice(&u16::from(u8::from(self.comm_if)).to_le_bytes());
            match self.notify.write(&packet) {
                Ok(n) if n != 0 => {
                    self.notify_connection = false;
                    self.notify_in_flight = true;
                }
                Ok(_) => self.notify_connection = false,
                Err(UsbError::WouldBlock) => {}
                Err(_) => self.notify_connection = false,
            }
        }
    }

    // ── Descriptor payloads ───────────────────────────────────────────────────

    fn ntb_parameters(&self) -> [u8; 28] {
        let mut b = [0u8; 28];
        put_u16(&mut b, 0, 28);
        // Only NTB-16 is supported.
        put_u16(&mut b, 2, 1);
        put_u32(&mut b, 4, self.tx_max_size as u32);
        put_u16(&mut b, 8, 4); // wNdbInDivisor
        put_u16(&mut b, 10, 0); // wNdbInPayloadRemainder
        put_u16(&mut b, 12, 4); // wNdbInAlignment
        put_u16(&mut b, 14, 0); // wReserved
        put_u32(&mut b, 16, RX as u32);
        put_u16(&mut b, 20, 4); // wNdbOutDivisor
        put_u16(&mut b, 22, 0); // wNdbOutPayloadRemainder
        put_u16(&mut b, 24, 4); // wNdbOutAlignment
        put_u16(&mut b, 26, self.max_datagrams as u16);
        b
    }

    fn set_ntb_input_size(&mut self, data: &[u8]) -> bool {
        if data.len() != 4 && data.len() != 8 {
            return false;
        }
        let requested = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
        if requested < MIN_NTB_SIZE as u32 {
            return false;
        }

        let requested_datagrams = if data.len() == 8 {
            u16::from_le_bytes([data[4], data[5]])
        } else {
            0
        };
        let datagrams = if requested_datagrams == 0 {
            self.max_datagrams
        } else {
            usize::from(requested_datagrams)
        };
        let size = (requested as usize).min(TX);

        if self.tx_sending || self.tx_datagrams != 0 {
            // A block is already laid out in the transmit buffer. Accept the
            // request and switch the layout once that block has left.
            self.pending_limits = Some((size, datagrams));
        } else {
            self.apply_limits(size, datagrams);
            self.tx_reset();
        }
        true
    }

    fn apply_limits(&mut self, size: usize, datagrams: usize) {
        let tx_datagram_limit = (TX - NTH16_LEN - NDP16_LEN) / NDP16_ENTRY_LEN - 1;
        self.tx_max_size = size.min(TX);
        self.tx_max_datagrams = datagrams
            .min(self.max_datagrams)
            .min(tx_datagram_limit)
            .max(1);
        self.bounds = Self::bounds_for(self.tx_max_datagrams);
        self.tx_data_offset = self.bounds.data_offset;
    }
}

// ─── UsbClass implementation ─────────────────────────────────────────────────

impl<B: UsbBus, const RX: usize, const TX: usize> UsbClass<B> for Ncm<'_, B, RX, TX> {
    fn configuration_descriptors(&self, w: &mut DescriptorWriter) -> UsbResult<()> {
        // IAD: one function, communication plus data interface.
        w.iad(
            self.comm_if,
            2,
            class_code::CDC,
            cdc_subclass::NCM,
            cdc_protocol::NONE,
        )?;

        // ── Communication interface ───────────────────────────────────────────
        w.interface(
            self.comm_if,
            1,
            class_code::CDC,
            cdc_subclass::NCM,
            cdc_protocol::NONE,
        )?;

        // Header functional descriptor, CDC 1.10.
        w.write(
            cdc_descriptor::CS_INTERFACE,
            &[cdc_descriptor::HEADER, 0x10, 0x01],
        )?;

        // Union: communication interface controls the data interface.
        w.write(
            cdc_descriptor::CS_INTERFACE,
            &[
                cdc_descriptor::UNION,
                self.comm_if.into(),
                self.data_if.into(),
            ],
        )?;

        // Ethernet Networking functional descriptor.
        w.write(
            cdc_descriptor::CS_INTERFACE,
            &[
                cdc_descriptor::ETHERNET_NETWORKING,
                self.mac_string.into(),
                0,
                0,
                0,
                0, // bmEthernetStatistics
                self.max_segment_size as u8,
                (self.max_segment_size >> 8) as u8,
                0,
                0, // wNumberMCFilters
                0, // bNumberPowerFilters
            ],
        )?;

        // NCM functional descriptor, NCM 1.0.
        w.write(
            cdc_descriptor::CS_INTERFACE,
            &[
                cdc_descriptor::NCM,
                0x00,
                0x01, // bcdNCMVersion 1.00
                self.capabilities,
            ],
        )?;

        w.endpoint(
            self.notify.address(),
            self.notify.ep_type(),
            self.notify.max_packet_size(),
            self.notify.interval(),
        )?;

        // ── Data interface, alternate setting 0 ───────────────────────────────
        w.interface(
            self.data_if,
            0,
            class_code::CDC_DATA,
            0x00,
            cdc_protocol::NCM_DATA_NTB,
        )?;

        // ── Data interface, alternate setting 1 ───────────────────────────────
        w.interface_alt(
            self.data_if,
            1,
            2,
            class_code::CDC_DATA,
            0x00,
            cdc_protocol::NCM_DATA_NTB,
        )?;
        w.endpoint(
            self.bulk_out.address(),
            self.bulk_out.ep_type(),
            self.bulk_out.max_packet_size(),
            0,
        )?;
        w.endpoint(
            self.bulk_in.address(),
            self.bulk_in.ep_type(),
            self.bulk_in.max_packet_size(),
            0,
        )?;

        Ok(())
    }

    fn string(&self, index: StringIndex, lang: u16) -> Option<&str> {
        if index == self.mac_string && lang == lang_id::EN_US {
            core::str::from_utf8(&self.mac_text).ok()
        } else {
            None
        }
    }

    fn control_in(&mut self, xfer: ControlIn<'_, B>) {
        let req = xfer.request();

        // BOS / Microsoft OS 2.0: Windows needs the WINNCM compatible ID to
        // bind its built-in NCM driver. Classes are offered every control
        // request first, so the descriptor set can live here with the class
        // that owns the function.
        if req.request_type == RequestType::Standard
            && req.recipient == Recipient::Device
            && req.request == StandardRequest::GET_DESCRIPTOR
        {
            let (kind, _) = req.descriptor_type_index();
            if kind == descriptor_type::BOS {
                let _ = xfer.accept_with_static(&BOS_DESCRIPTOR);
                return;
            }
        }
        if req.request_type == RequestType::Vendor
            && req.recipient == Recipient::Device
            && req.request == MS_OS_20_VENDOR_CODE
            && req.index == MS_OS_20_DESCRIPTOR_INDEX
        {
            let _ = xfer.accept_with(&self.ms_os_20);
            return;
        }

        if req.request_type != RequestType::Class
            || req.recipient != Recipient::Interface
            || req.index != u16::from(u8::from(self.comm_if))
        {
            return;
        }

        match req.request {
            req::GET_NTB_PARAMETERS => {
                let params = self.ntb_parameters();
                let _ = xfer.accept_with(&params);
            }
            req::GET_NTB_FORMAT => {
                // 0 = NTB-16, 1 = NTB-32.
                let _ = xfer.accept_with(&0u16.to_le_bytes());
            }
            req::GET_NTB_INPUT_SIZE => {
                let mut size = [0u8; 8];
                put_u32(&mut size, 0, self.tx_max_size as u32);
                put_u16(&mut size, 4, self.tx_max_datagrams as u16);
                let _ = xfer.accept_with(&size);
            }
            _ => {
                let _ = xfer.reject();
            }
        }
    }

    fn control_out(&mut self, xfer: ControlOut<'_, B>) {
        let req = xfer.request();
        if req.request_type != RequestType::Class
            || req.recipient != Recipient::Interface
            || req.index != u16::from(u8::from(self.comm_if))
        {
            return;
        }

        match req.request {
            req::SET_ETHERNET_PACKET_FILTER => {
                self.packet_filter = req.value;
                #[cfg(feature = "defmt")]
                crate::log::debug!("NCM: packet filter {:#06x}", req.value);
                let _ = xfer.accept();
            }
            req::SET_NTB_FORMAT => {
                if req.value == 0 {
                    let _ = xfer.accept();
                } else {
                    let _ = xfer.reject();
                }
            }
            req::SET_NTB_INPUT_SIZE => {
                let accepted = self.set_ntb_input_size(xfer.data());
                #[cfg(feature = "defmt")]
                if accepted {
                    crate::log::debug!(
                        "NCM: host NTB input size {} / {} datagrams",
                        self.tx_max_size,
                        self.tx_max_datagrams
                    );
                }
                if accepted {
                    let _ = xfer.accept();
                } else {
                    let _ = xfer.reject();
                }
            }
            _ => {
                let _ = xfer.reject();
            }
        }
    }

    fn endpoint_out(&mut self, addr: EndpointAddress) {
        if addr == self.bulk_out.address() {
            self.rx_pump();
        }
    }

    fn endpoint_in_complete(&mut self, addr: EndpointAddress) {
        if addr == self.bulk_in.address() {
            self.tx_packet_queued = false;
            self.tx_pump();
        } else if addr == self.notify.address() {
            self.notify_in_flight = false;
            self.notify_pump();
        }
    }

    fn configure(&mut self) {
        self.configured = true;
        self.data_alt = 0;
        self.packet_filter = 0;
        self.rx_reset();
        self.tx_reset();
        self.notify_reset();
    }

    fn deconfigure(&mut self) {
        self.configured = false;
        self.data_alt = 0;
        self.packet_filter = 0;
        self.rx_reset();
        self.tx_abort();
        self.notify_in_flight = false;
        self.notify_reset();
    }

    fn reset(&mut self) {
        self.configured = false;
        self.data_alt = 0;
        self.packet_filter = 0;
        self.rx_reset();
        self.tx_abort();
        self.notify_in_flight = false;
        self.notify_reset();
    }

    fn poll(&mut self) {
        self.rx_pump();
        self.tx_pump();
        self.notify_pump();
    }

    fn alt_setting(&mut self, interface: InterfaceNumber) -> Option<u8> {
        (interface == self.data_if).then_some(self.data_alt)
    }

    fn set_alt_setting(&mut self, interface: InterfaceNumber, alt: u8) -> bool {
        if interface != self.data_if || alt > 1 {
            return false;
        }
        if alt == self.data_alt {
            return true;
        }

        // Stop whatever the previous setting had in flight before switching.
        self.rx_reset();
        self.tx_abort();
        self.data_alt = alt;

        if alt == 1 {
            // The host expects the link notifications once the data interface
            // becomes usable.
            self.notify_speed = true;
            self.notify_connection = true;
            self.notify_pump();
        } else {
            self.notify_reset();
        }
        true
    }
}

// ─── Byte helpers ────────────────────────────────────────────────────────────

fn align4(n: usize) -> usize {
    (n + 3) & !3
}

fn put_u16(buf: &mut [u8], at: usize, value: u16) {
    buf[at..at + 2].copy_from_slice(&value.to_le_bytes());
}

fn put_u32(buf: &mut [u8], at: usize, value: u32) {
    buf[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

fn get_u16(buf: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([buf[at], buf[at + 1]])
}

fn get_u32(buf: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([buf[at], buf[at + 1], buf[at + 2], buf[at + 3]])
}

/// Microsoft OS 2.0 descriptor set with the NCM function's interface number.
fn ms_os_20_descriptor(first_interface: u8) -> [u8; MS_OS_20_LEN] {
    const NAME: &[u8] = b"DeviceInterfaceGUIDs";
    const GUID: &[u8] = b"{12345678-0D08-43FD-8B3E-127CA8AFFF9D}";

    let mut d = [0u8; MS_OS_20_LEN];

    // Set header.
    put_u16(&mut d, 0, 10);
    put_u16(&mut d, 2, 0); // MS_OS_20_SET_HEADER_DESCRIPTOR
    put_u32(&mut d, 4, 0x0603_0000);
    put_u16(&mut d, 8, MS_OS_20_LEN as u16);

    // Configuration subset header: configuration value 1.
    put_u16(&mut d, 10, 8);
    put_u16(&mut d, 12, 1); // MS_OS_20_SUBSET_HEADER_CONFIGURATION
    d[14] = 1;
    put_u16(&mut d, 16, (MS_OS_20_LEN - 10) as u16);

    // Function subset header.
    put_u16(&mut d, 18, 8);
    put_u16(&mut d, 20, 2); // MS_OS_20_SUBSET_HEADER_FUNCTION
    d[22] = first_interface;
    put_u16(&mut d, 24, (MS_OS_20_LEN - 18) as u16);

    // Compatible ID: WINNCM.
    put_u16(&mut d, 26, 20);
    put_u16(&mut d, 28, 3); // MS_OS_20_FEATURE_COMPATIBLE_ID
    d[30..36].copy_from_slice(b"WINNCM");

    // Registry property: DeviceInterfaceGUIDs.
    put_u16(&mut d, 46, (MS_OS_20_LEN - 46) as u16);
    put_u16(&mut d, 48, 4); // MS_OS_20_FEATURE_REG_PROPERTY
    put_u16(&mut d, 50, 7); // REG_MULTI_SZ
    put_u16(&mut d, 52, (NAME.len() * 2 + 2) as u16);
    for (i, &byte) in NAME.iter().enumerate() {
        d[54 + i * 2] = byte;
    }
    let data_length = 54 + NAME.len() * 2 + 2;
    put_u16(&mut d, data_length, (GUID.len() * 2 + 4) as u16);
    for (i, &byte) in GUID.iter().enumerate() {
        d[data_length + 2 + i * 2] = byte;
    }

    d
}

fn mac_text(mac: [u8; 6]) -> [u8; 12] {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut text = [0u8; 12];
    for (i, byte) in mac.iter().enumerate() {
        text[i * 2] = HEX[(byte >> 4) as usize];
        text[i * 2 + 1] = HEX[(byte & 0x0F) as usize];
    }
    text
}
