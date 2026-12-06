//! UAC 2.0 smoke test: descriptor layout and class-specific control requests.
//!
//! The mock bus is the same host-side stand-in used by `enumerate.rs`, so the
//! device state machine, control pipe and descriptor emission run as they do on
//! a microcontroller.

use core::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::rc::Rc;

use usb_stack::descriptor::descriptor_type;
use usb_stack::device::class::uac2::{
    Format, StreamConfig, TerminalType, Uac2Class, Uac2ClassBuilder,
};
use usb_stack::device::{
    EndpointAddress, EndpointType, PollResult, UsbBus, UsbBusAllocator, UsbDevice,
    UsbDeviceBuilder, UsbError, UsbResult,
};
use usb_stack::endpoint::Direction;

// ─── Mock bus ────────────────────────────────────────────────────────────────

enum Event {
    Reset,
    Setup,
    /// EP0 IN packet acknowledged by the host.
    InComplete,
    /// EP0 OUT data packet delivered by the host.
    Out,
}

#[derive(Default)]
struct Inner {
    next_in: Cell<u8>,
    next_out: Cell<u8>,
    events: RefCell<VecDeque<Event>>,
    setup: RefCell<Vec<u8>>,
    in_packets: RefCell<Vec<(EndpointAddress, Vec<u8>)>>,
    stalls: Cell<u32>,
}

#[derive(Clone, Default)]
struct MockBus(Rc<Inner>);

impl MockBus {
    fn setup(&self, packet: [u8; 8]) {
        *self.0.setup.borrow_mut() = packet.to_vec();
        self.0.events.borrow_mut().push_back(Event::Setup);
    }

    fn last_in(&self) -> Option<Vec<u8>> {
        self.0.in_packets.borrow().last().map(|(_, d)| d.clone())
    }

    fn clear_in(&self) {
        self.0.in_packets.borrow_mut().clear();
    }

    fn take_last_in(&self) -> Vec<u8> {
        self.0
            .in_packets
            .borrow_mut()
            .pop()
            .map(|(_, d)| d)
            .unwrap_or_default()
    }

    fn push_event(&self, event: Event) {
        self.0.events.borrow_mut().push_back(event);
    }
}

impl UsbBus for MockBus {
    fn alloc_ep(
        &mut self,
        dir: Direction,
        addr: Option<EndpointAddress>,
        _ep_type: EndpointType,
        _max_packet: u16,
        _interval: u8,
    ) -> UsbResult<EndpointAddress> {
        if let Some(addr) = addr {
            return Ok(addr);
        }
        let next = match dir {
            Direction::In => &self.0.next_in,
            Direction::Out => &self.0.next_out,
        };
        let n = next.get();
        next.set(n + 1);
        Ok(EndpointAddress::new(n, dir))
    }

    fn enable(&mut self) {}

    fn reset(&self) {
        self.0.next_in.set(1);
        self.0.next_out.set(1);
    }

    fn set_device_address(&self, _addr: u8) {}

    fn poll(&self) -> PollResult {
        match self.0.events.borrow_mut().pop_front() {
            None => PollResult::None,
            Some(Event::Reset) => PollResult::Reset,
            Some(Event::Setup) => PollResult::Data {
                ep_out: 0,
                ep_in_complete: 0,
                ep_setup: 1,
            },
            Some(Event::InComplete) => PollResult::Data {
                ep_out: 0,
                ep_in_complete: 1,
                ep_setup: 0,
            },
            Some(Event::Out) => PollResult::Data {
                ep_out: 1,
                ep_in_complete: 0,
                ep_setup: 0,
            },
        }
    }

    fn write(&self, addr: EndpointAddress, buf: &[u8]) -> UsbResult<usize> {
        self.0.in_packets.borrow_mut().push((addr, buf.to_vec()));
        Ok(buf.len())
    }

    fn read(&self, addr: EndpointAddress, buf: &mut [u8]) -> UsbResult<usize> {
        assert!(addr.is_out(), "only EP0 OUT receives in this mock");
        let mut pending = self.0.setup.borrow_mut();
        if pending.is_empty() {
            return Err(UsbError::WouldBlock);
        }
        let n = pending.len().min(buf.len());
        buf[..n].copy_from_slice(&pending[..n]);
        pending.drain(..n);
        Ok(n)
    }

    fn set_stalled(&self, _addr: EndpointAddress, stalled: bool) {
        if stalled {
            self.0.stalls.set(self.0.stalls.get() + 1);
        }
    }

    fn is_stalled(&self, _addr: EndpointAddress) -> bool {
        false
    }

    fn suspend(&self) {}

    fn resume(&self) {}
}

// ─── Fixture ─────────────────────────────────────────────────────────────────

static RATES: [u32; 1] = [48_000];

struct TestDevice {
    bus: MockBus,
    audio: Uac2Class<'static, MockBus>,
    dev: UsbDevice<'static, MockBus>,
    playback_iface: u8,
    capture_iface: u8,
    ac_iface: u8,
    playback_seen: bool,
}

impl TestDevice {
    fn new() -> Self {
        let bus = MockBus::default();
        let alloc: &'static UsbBusAllocator<MockBus> =
            Box::leak(Box::new(UsbBusAllocator::new(bus.clone())));
        let audio = Uac2ClassBuilder::new()
            .playback(
                StreamConfig::new_discrete(Format::S16le, 1, &RATES, TerminalType::OutSpeaker)
                    .unwrap(),
            )
            .capture(
                StreamConfig::new_discrete(Format::S16le, 1, &RATES, TerminalType::InMicrophone)
                    .unwrap(),
            )
            .build(alloc);
        let dev = UsbDeviceBuilder::new(alloc, 0x303a, 0x1002)
            .product("UAC2 test")
            .build();

        let mut this = Self {
            bus,
            audio,
            dev,
            playback_iface: 0,
            capture_iface: 0,
            ac_iface: 0,
            playback_seen: false,
        };
        this.bus.0.events.borrow_mut().push_back(Event::Reset);
        this.poll();
        this.find_interfaces();
        this
    }

    fn poll(&mut self) {
        self.dev.poll(&mut [&mut self.audio]);
    }

    fn control(&mut self, packet: [u8; 8]) {
        self.bus.clear_in();
        self.bus.setup(packet);
        self.poll();
    }

    /// Fetches a descriptor of `len` bytes, acknowledging each EP0 packet.
    fn descriptor(&mut self, desc_type: u8, len: u16) -> Vec<u8> {
        self.bus.clear_in();
        self.bus.setup(get_descriptor(desc_type, len));
        let mut out = Vec::new();
        for _ in 0..(usize::from(len) / 64 + 2) {
            self.poll();
            let packet = self.bus.take_last_in();
            if packet.is_empty() {
                break;
            }
            out.extend_from_slice(&packet);
            if out.len() >= usize::from(len) {
                break;
            }
            self.bus.push_event(Event::InComplete);
        }
        out
    }

    /// Reads the configuration descriptor and records the interface numbers.
    fn find_interfaces(&mut self) {
        let desc = self.descriptor(descriptor_type::CONFIGURATION, 235);
        let mut i = 0;
        while i + 2 <= desc.len() {
            let len = desc[i] as usize;
            if len < 2 {
                break;
            }
            if desc[i + 1] == descriptor_type::INTERFACE && i + 9 <= desc.len() {
                let class = desc[i + 5];
                let subclass = desc[i + 6];
                let number = desc[i + 2];
                if class == 1 && subclass == 1 {
                    self.ac_iface = number;
                } else if class == 1 && subclass == 2 && desc[i + 3] == 0 {
                    // Alternate setting 0 marks a new streaming interface.
                    if !self.playback_seen {
                        self.playback_iface = number;
                        self.playback_seen = true;
                    } else {
                        self.capture_iface = number;
                    }
                }
            }
            i += len;
        }
    }
}

fn get_descriptor(desc_type: u8, length: u16) -> [u8; 8] {
    let [lo, hi] = length.to_le_bytes();
    [0x80, 0x06, 0x00, desc_type, 0x00, 0x00, lo, hi]
}

fn set_configuration(value: u8) -> [u8; 8] {
    [0x00, 0x09, value, 0x00, 0x00, 0x00, 0x00, 0x00]
}

fn set_interface(iface: u8, alt: u8) -> [u8; 8] {
    [0x01, 0x0b, alt, 0x00, iface, 0x00, 0x00, 0x00]
}

/// Class IN request: bmRequestType = 0xA1 (IN, class, interface).
fn class_in(request: u8, value: u16, index: u16, length: u16) -> [u8; 8] {
    let [vlo, vhi] = value.to_le_bytes();
    let [ilo, ihi] = index.to_le_bytes();
    let [llo, lhi] = length.to_le_bytes();
    [0xa1, request, vlo, vhi, ilo, ihi, llo, lhi]
}

/// Class OUT request: bmRequestType = 0x21 (OUT, class, interface).
fn class_out(request: u8, value: u16, index: u16, length: u16) -> [u8; 8] {
    let [vlo, vhi] = value.to_le_bytes();
    let [ilo, ihi] = index.to_le_bytes();
    let [llo, lhi] = length.to_le_bytes();
    [0x21, request, vlo, vhi, ilo, ihi, llo, lhi]
}

// ─── Tests ───────────────────────────────────────────────────────────────────

#[test]
fn configuration_descriptor_layout() {
    let mut t = TestDevice::new();
    t.control(get_descriptor(descriptor_type::CONFIGURATION, 9));
    let header = t.bus.last_in().expect("configuration header");
    let total = u16::from_le_bytes([header[2], header[3]]);
    assert_eq!(header[4], 3, "AC + playback AS + capture AS");
    // config 9 + IAD 8 + AC interface 9 + AC class-specific 91
    // + playback AS 59 + capture AS 59
    assert_eq!(total, 235);

    let desc = t.descriptor(descriptor_type::CONFIGURATION, 235);
    assert_eq!(desc.len(), 235);

    // Walk descriptors and check the audio interfaces.
    let mut i = 0;
    let mut seen_ac = false;
    let mut seen_playback_stream = false;
    let mut seen_capture_stream = false;
    let mut clock_source = None;
    let mut playback_ep = None;
    while i + 2 <= desc.len() {
        let len = desc[i] as usize;
        let ty = desc[i + 1];
        if len < 2 || i + len > desc.len() {
            break;
        }
        if ty == descriptor_type::INTERFACE {
            assert_eq!(desc[i + 5], 0x01, "audio class");
            assert_eq!(desc[i + 7], 0x20, "UAC 2.0 protocol");
            match desc[i + 6] {
                0x01 => {
                    assert!(!seen_ac);
                    seen_ac = true;
                }
                0x02 => {
                    let alt = desc[i + 3];
                    if alt == 0 {
                        assert_eq!(desc[i + 4], 0, "alt 0 has no endpoints");
                        if !seen_playback_stream {
                            seen_playback_stream = true;
                        } else {
                            seen_capture_stream = true;
                        }
                    }
                }
                other => panic!("unexpected audio subclass {other}"),
            }
        }
        if ty == 0x24 && desc[i + 2] == 0x0a {
            clock_source = Some(desc[i + 3]);
        }
        if ty == descriptor_type::ENDPOINT {
            let addr = desc[i + 2];
            let attrs = desc[i + 3];
            let mps = u16::from_le_bytes([desc[i + 4], desc[i + 5]]);
            if addr & 0x80 != 0 {
                // capture endpoint: isochronous, asynchronous, 1 ms packets
                assert_eq!(attrs & 0x03, 0x01, "isochronous");
                assert_eq!((attrs >> 2) & 0x03, 0x01, "asynchronous");
                assert_eq!(mps, 96, "one ms of mono 16-bit 48 kHz");
                assert_eq!(desc[i + 6], 1, "bInterval");
            } else {
                playback_ep = Some(mps);
                assert_eq!(attrs & 0x03, 0x01, "isochronous");
                assert_eq!((attrs >> 2) & 0x03, 0x00, "no synchronization");
                assert_eq!(mps, 96, "one ms of mono 16-bit 48 kHz");
                assert_eq!(desc[i + 6], 1, "bInterval");
            }
        }
        i += len;
    }
    assert!(seen_ac && seen_playback_stream && seen_capture_stream);
    assert_eq!(clock_source, Some(1), "clock source ID");
    assert_eq!(playback_ep, Some(96));
}

#[test]
fn clock_reports_its_rate_range() {
    let mut t = TestDevice::new();
    t.control(set_configuration(1));
    let index = u16::from(t.ac_iface) | (1 << 8);

    // GET_RANGE(SAM_FREQ) on clock 1.
    t.control(class_in(0x02, 0x0100, index, 14));
    let data = t.bus.last_in().expect("range");
    assert_eq!(data.len(), 14);
    assert_eq!(u16::from_le_bytes([data[0], data[1]]), 1, "one triplet");
    assert_eq!(
        u32::from_le_bytes([data[2], data[3], data[4], data[5]]),
        48_000
    );
    assert_eq!(
        u32::from_le_bytes([data[6], data[7], data[8], data[9]]),
        48_000
    );
    assert_eq!(
        u32::from_le_bytes([data[10], data[11], data[12], data[13]]),
        0,
        "0 = discrete"
    );

    // GET_CUR(SAM_FREQ) returns the same rate as a 32-bit value.
    t.control(class_in(0x01, 0x0100, index, 4));
    let data = t.bus.last_in().expect("current rate");
    assert_eq!(
        u32::from_le_bytes([data[0], data[1], data[2], data[3]]),
        48_000
    );
}

#[test]
fn unsupported_rate_is_rejected() {
    let mut t = TestDevice::new();
    t.control(set_configuration(1));
    let index = u16::from(t.ac_iface) | (1 << 8);

    t.bus.clear_in();
    t.bus.setup(class_out(0x01, 0x0100, index, 4));
    t.bus
        .0
        .setup
        .borrow_mut()
        .extend_from_slice(&44_100u32.to_le_bytes());
    t.bus.push_event(Event::Out);
    t.poll(); // SETUP
    t.poll(); // OUT data stage
    assert!(t.bus.0.stalls.get() > 0, "44.1 kHz is rejected");
}

#[test]
fn mute_and_volume_are_reported() {
    let mut t = TestDevice::new();
    t.control(set_configuration(1));
    let index = u16::from(t.ac_iface) | (3 << 8);

    // Volume CUR starts at 0 dB.
    t.control(class_in(0x01, 0x0200, index, 2));
    let data = t.bus.last_in().expect("volume");
    assert_eq!(i16::from_le_bytes([data[0], data[1]]), 0);

    // Volume RANGE: one triplet of 0.5 dB steps.
    t.control(class_in(0x02, 0x0200, index, 8));
    let data = t.bus.last_in().expect("volume range");
    assert_eq!(u16::from_le_bytes([data[0], data[1]]), 1);
    assert_eq!(i16::from_le_bytes([data[2], data[3]]), -24_448);
    assert_eq!(i16::from_le_bytes([data[4], data[5]]), 8192);
    assert_eq!(i16::from_le_bytes([data[6], data[7]]), 128);

    // Mute starts unmuted and is read/write.
    t.control(class_in(0x01, 0x0100, index, 1));
    assert_eq!(t.bus.last_in().unwrap(), vec![0]);
    t.control(class_in(0x88, 0x0100, index, 1));
    assert_eq!(t.bus.last_in().unwrap(), vec![0x03]);
}

#[test]
fn set_mute_updates_the_class() {
    let mut t = TestDevice::new();
    t.control(set_configuration(1));
    let index = u16::from(t.ac_iface) | (3 << 8);

    t.bus.clear_in();
    t.bus.setup(class_out(0x01, 0x0100, index, 1));
    t.bus.0.setup.borrow_mut().push(1); // mute payload
    t.bus.push_event(Event::Out);
    t.poll(); // SETUP
    t.poll(); // OUT data stage

    assert!(t.audio.muted());
    let change = t.audio.take_control_change().expect("change reported");
    assert!(change.muted);
    assert!(t.audio.take_control_change().is_none(), "reported once");
}

#[test]
fn alt_setting_activates_streams() {
    let mut t = TestDevice::new();
    t.control(set_configuration(1));
    assert!(!t.audio.playback_active());
    assert!(!t.audio.capture_active());

    t.control(set_interface(t.playback_iface, 1));
    assert!(t.audio.playback_active());
    assert!(!t.audio.capture_active());

    t.control(set_interface(t.capture_iface, 1));
    assert!(t.audio.capture_active());

    t.control(set_interface(t.playback_iface, 0));
    assert!(!t.audio.playback_active());
}

#[test]
fn capture_rejects_a_packet_larger_than_the_endpoint() {
    let mut t = TestDevice::new();
    t.control(set_configuration(1));
    t.control(set_interface(t.capture_iface, 1));

    assert_eq!(
        t.audio.write(&[0u8; 1024]).err(),
        Some(UsbError::BufferOverflow),
        "an oversized isochronous packet is rejected instead of shortened"
    );
    assert!(
        t.bus.take_last_in().is_empty(),
        "nothing reaches the endpoint when the packet is rejected"
    );

    assert_eq!(t.audio.write(&[0x5au8; 4]).unwrap(), 4);
    assert_eq!(t.bus.take_last_in(), vec![0x5au8; 4]);
}
