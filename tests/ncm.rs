//! CDC NCM tests: descriptor layout, NTB encoding/decoding and the class
//! requests a host issues. The mock bus keeps the class on real API paths:
//! packets go through `read`/`write` exactly as they do on a microcontroller.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::rc::Rc;

use usb_stack::descriptor::{cdc_descriptor, descriptor_type};
use usb_stack::device::class::ncm::{Ncm, NcmBuffers, NcmConfig};
use usb_stack::device::{
    DescriptorWriter, Direction, EndpointAddress, EndpointType, PollResult, UsbBus,
    UsbBusAllocator, UsbClass, UsbDeviceBuilder, UsbError, UsbResult,
};

// ─── Mock bus ────────────────────────────────────────────────────────────────

#[derive(Clone, Copy)]
#[allow(dead_code)] // `InComplete` documents the event set; tests call the trait method instead.
enum Event {
    Setup,
    Out(u8),
    InComplete(u8),
}

#[derive(Default)]
struct Inner {
    next_in: Cell<u8>,
    next_out: Cell<u8>,
    setup: RefCell<Option<Vec<u8>>>,
    ep0_out: RefCell<VecDeque<Vec<u8>>>,
    out: RefCell<VecDeque<(EndpointAddress, Vec<u8>)>>,
    packets: RefCell<Vec<(EndpointAddress, Vec<u8>)>>,
    events: RefCell<VecDeque<Event>>,
    stalled: Cell<bool>,
}

/// Host-side stand-in for a USB peripheral.
#[derive(Clone, Default)]
struct MockBus(Rc<Inner>);

impl MockBus {
    fn push_setup(&self, packet: [u8; 8]) {
        *self.0.setup.borrow_mut() = Some(packet.to_vec());
        self.0.events.borrow_mut().push_back(Event::Setup);
    }

    fn push_ep0_out(&self, data: &[u8]) {
        self.0.ep0_out.borrow_mut().push_back(data.to_vec());
        self.0.events.borrow_mut().push_back(Event::Out(0));
    }

    fn push_out(&self, addr: EndpointAddress, data: &[u8]) {
        self.0.out.borrow_mut().push_back((addr, data.to_vec()));
        self.0
            .events
            .borrow_mut()
            .push_back(Event::Out(addr.number()));
    }

    fn push_in_complete(&self, addr: EndpointAddress) {
        self.0
            .events
            .borrow_mut()
            .push_back(Event::InComplete(addr.number()));
    }

    fn take_packets(&self) -> Vec<(EndpointAddress, Vec<u8>)> {
        self.0.packets.borrow_mut().drain(..).collect()
    }

    fn take_in_packets(&self, addr: EndpointAddress) -> Vec<Vec<u8>> {
        let mut packets = self.0.packets.borrow_mut();
        let mut taken = Vec::new();
        let mut i = 0;
        while i < packets.len() {
            if packets[i].0 == addr {
                taken.push(packets.remove(i).1);
            } else {
                i += 1;
            }
        }
        taken
    }
}

impl UsbBus for MockBus {
    // The high-speed core, like `UsbHs` on the ESP32-P4.
    const MAX_PACKET_SIZE: u16 = 512;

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
        // Endpoint 0 is reserved for the control pipe; allocation starts at 1.
        let n = next.get().max(1);
        next.set(n + 1);
        Ok(EndpointAddress::new(n, dir))
    }

    fn enable(&mut self) {}

    fn reset(&self) {}

    fn set_device_address(&self, _addr: u8) {}

    fn poll(&self) -> PollResult {
        let Some(event) = self.0.events.borrow_mut().pop_front() else {
            return PollResult::None;
        };
        match event {
            Event::Setup => PollResult::Data {
                ep_out: 0,
                ep_in_complete: 0,
                ep_setup: 1,
            },
            Event::Out(n) => PollResult::Data {
                ep_out: 1 << n,
                ep_in_complete: 0,
                ep_setup: 0,
            },
            Event::InComplete(n) => PollResult::Data {
                ep_out: 0,
                ep_in_complete: 1 << n,
                ep_setup: 0,
            },
        }
    }

    fn write(&self, addr: EndpointAddress, buf: &[u8]) -> UsbResult<usize> {
        self.0.packets.borrow_mut().push((addr, buf.to_vec()));
        Ok(buf.len())
    }

    fn read(&self, addr: EndpointAddress, buf: &mut [u8]) -> UsbResult<usize> {
        let data = if addr == EndpointAddress::EP0_OUT {
            if let Some(setup) = self.0.setup.borrow_mut().take() {
                setup
            } else {
                self.0
                    .ep0_out
                    .borrow_mut()
                    .pop_front()
                    .ok_or(UsbError::WouldBlock)?
            }
        } else {
            let mut queue = self.0.out.borrow_mut();
            let position = queue
                .iter()
                .position(|(queued, _)| *queued == addr)
                .ok_or(UsbError::WouldBlock)?;
            queue.remove(position).expect("position came from iter").1
        };

        // The contract says a packet too large for the buffer is consumed and
        // lost; the test never asks for that.
        if data.len() > buf.len() {
            return Err(UsbError::BufferOverflow);
        }
        buf[..data.len()].copy_from_slice(&data);
        Ok(data.len())
    }

    fn set_stalled(&self, _addr: EndpointAddress, stalled: bool) {
        self.0.stalled.set(stalled);
    }

    fn is_stalled(&self, _addr: EndpointAddress) -> bool {
        self.0.stalled.get()
    }

    fn suspend(&self) {}

    fn resume(&self) {}
}

// ─── Helpers ─────────────────────────────────────────────────────────────────

const RX: usize = 2048;
const TX: usize = 2048;

fn activate(ncm: &mut Ncm<'_, MockBus, RX, TX>) {
    ncm.configure();
    let data_if = ncm.data_interface();
    assert!(ncm.set_alt_setting(data_if, 1));
}

/// Build an NTB the way a host would: headers, pointer array, datagrams.
fn host_ntb(frames: &[&[u8]], max_datagrams: usize) -> Vec<u8> {
    let ndp_len = 8 + (max_datagrams + 1) * 4;
    let data_offset = 12 + ndp_len;
    let mut ntb = vec![0u8; data_offset];

    ntb[0..4].copy_from_slice(&0x484D_434Eu32.to_le_bytes()); // NCMH
    ntb[4..6].copy_from_slice(&12u16.to_le_bytes());
    ntb[6..8].copy_from_slice(&7u16.to_le_bytes());
    ntb[10..12].copy_from_slice(&12u16.to_le_bytes()); // NDP index
    ntb[12..16].copy_from_slice(&0x304D_434Eu32.to_le_bytes()); // NCM0
    ntb[16..18].copy_from_slice(&(ndp_len as u16).to_le_bytes());

    for (index, frame) in frames.iter().enumerate() {
        while !ntb.len().is_multiple_of(4) {
            ntb.push(0);
        }
        let at = ntb.len();
        let entry = 12 + 8 + index * 4;
        ntb[entry..entry + 2].copy_from_slice(&(at as u16).to_le_bytes());
        ntb[entry + 2..entry + 4].copy_from_slice(&(frame.len() as u16).to_le_bytes());
        ntb.extend_from_slice(frame);
    }

    let len = ntb.len() as u16;
    ntb[8..10].copy_from_slice(&len.to_le_bytes());
    ntb
}

fn le16(buf: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([buf[at], buf[at + 1]])
}

fn le32(buf: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([buf[at], buf[at + 1], buf[at + 2], buf[at + 3]])
}

// ─── Tests ───────────────────────────────────────────────────────────────────

#[test]
fn configuration_descriptor_matches_cdc_ncm() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus);
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());

    let mut buf = [0u8; 256];
    let len = {
        let mut writer = DescriptorWriter::new(&mut buf);
        writer.configuration(0x80, 50).unwrap();
        ncm.configuration_descriptors(&mut writer).unwrap();
        writer.end_configuration();
        writer.position()
    };
    let d = &buf[..len];

    assert_eq!(d.len(), 9 + 8 + 9 + 5 + 5 + 13 + 6 + 7 + 9 + 9 + 7 + 7);
    assert_eq!(le16(d, 2), d.len() as u16);
    assert_eq!(d[4], 2, "two interfaces");

    // IAD
    let iad = 9;
    assert_eq!(d[iad], 8);
    assert_eq!(d[iad + 1], descriptor_type::INTERFACE_ASSOCIATION);
    assert_eq!(d[iad + 2], 0);
    assert_eq!(d[iad + 3], 2);
    assert_eq!(d[iad + 4], 0x02);
    assert_eq!(d[iad + 5], 0x0D);

    // Communication interface
    let comm = iad + 8;
    assert_eq!(&d[comm..comm + 9], &[9, 4, 0, 0, 1, 0x02, 0x0D, 0, 0]);

    // Functional descriptors
    let header = comm + 9;
    assert_eq!(&d[header..header + 5], &[5, 0x24, 0x00, 0x10, 0x01]);
    let union = header + 5;
    assert_eq!(&d[union..union + 5], &[5, 0x24, 0x06, 0, 1]);
    let ethernet = union + 5;
    assert_eq!(d[ethernet], 13);
    assert_eq!(d[ethernet + 2], cdc_descriptor::ETHERNET_NETWORKING);
    assert_eq!(d[ethernet + 3], 4, "MAC address string index");
    assert_eq!(le16(d, ethernet + 8), 1514);
    let ncm = ethernet + 13;
    assert_eq!(d[ncm], 6);
    assert_eq!(d[ncm + 2], cdc_descriptor::NCM);
    assert_eq!(le16(d, ncm + 3), 0x0100);
    assert_eq!(d[ncm + 5], 0x21, "Ethernet filter + NTB input size");

    // Notification endpoint: interrupt IN, 16 bytes, high-speed interval 9.
    let notify = ncm + 6;
    assert_eq!(&d[notify..notify + 7], &[7, 5, 0x81, 0x03, 16, 0, 9]);

    // Data interface, alternate settings 0 and 1.
    let data0 = notify + 7;
    assert_eq!(&d[data0..data0 + 9], &[9, 4, 1, 0, 0, 0x0A, 0, 1, 0]);
    let data1 = data0 + 9;
    assert_eq!(&d[data1..data1 + 9], &[9, 4, 1, 1, 2, 0x0A, 0, 1, 0]);

    // Bulk OUT then bulk IN, high-speed packet size.
    let out = data1 + 9;
    assert_eq!(&d[out..out + 7], &[7, 5, 0x01, 0x02, 0x00, 0x02, 0]);
    let input = out + 7;
    assert_eq!(&d[input..input + 7], &[7, 5, 0x82, 0x02, 0x00, 0x02, 0]);
}

#[test]
fn read_returns_every_datagram_of_an_ntb() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    activate(&mut ncm);
    bus.take_packets();

    let first = [0xAAu8; 60];
    let second = [0x55u8; 100];
    let ntb = host_ntb(&[&first, &second], 8);
    bus.push_out(ncm.bulk_out_endpoint(), &ntb);

    let mut frame = [0u8; 1514];
    assert_eq!(ncm.read(&mut frame).unwrap(), first.len());
    assert_eq!(&frame[..first.len()], &first);
    assert_eq!(ncm.read(&mut frame).unwrap(), second.len());
    assert_eq!(&frame[..second.len()], &second);
    assert_eq!(ncm.read(&mut frame), Err(UsbError::WouldBlock));
    assert_eq!(ncm.stats().rx_frames, 2);

    // A buffer that is too small is rejected without consuming the datagram.
    bus.push_out(ncm.bulk_out_endpoint(), &host_ntb(&[&first], 8));
    assert_eq!(ncm.read(&mut [0u8; 8]), Err(UsbError::BufferOverflow));
    assert_eq!(ncm.read(&mut frame).unwrap(), first.len());
}

#[test]
fn write_builds_a_valid_ntb16() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    activate(&mut ncm);
    bus.take_packets();

    let bulk_in = ncm.bulk_in_endpoint();
    let frame = [0x5Au8; 64];
    assert_eq!(ncm.write(&frame).unwrap(), frame.len());

    // The bus holds one packet at a time: each completion releases the next
    // packet of the NTB.
    let mut packets = Vec::new();
    loop {
        packets.extend(bus.take_in_packets(bulk_in));
        let before = bus.0.packets.borrow().len();
        ncm.endpoint_in_complete(bulk_in);
        if bus.0.packets.borrow().len() == before {
            break;
        }
    }

    let ntb: Vec<u8> = packets.into_iter().flatten().collect();
    assert_eq!(le32(&ntb, 0), 0x484D_434E);
    assert_eq!(le16(&ntb, 4), 12);
    assert_eq!(le16(&ntb, 8) as usize, ntb.len());
    assert_eq!(le16(&ntb, 10), 12);

    assert_eq!(le32(&ntb, 12), 0x304D_434E);
    assert_eq!(le16(&ntb, 16), 8 + (8 + 1) * 4);
    assert_eq!(le16(&ntb, 18), 0);

    let offset = le16(&ntb, 20) as usize;
    assert_eq!(le16(&ntb, 22) as usize, frame.len());
    assert_eq!(offset, 12 + 8 + (8 + 1) * 4);
    assert_eq!(&ntb[offset..offset + frame.len()], &frame);

    // The unused pointer slots and the terminator are zero.
    for entry in 1..=8 {
        let at = 20 + entry * 4;
        assert_eq!(&ntb[at..at + 4], &[0, 0, 0, 0]);
    }

    // A full-size NTB would need a zero-length terminator; this one does not.
    assert_ne!(ntb.len() % 512, 0);
}

#[test]
fn queue_batches_frames_into_one_ntb() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    activate(&mut ncm);
    bus.take_packets();

    let bulk_in = ncm.bulk_in_endpoint();
    let first = [0x11u8; 60];
    let second = [0x22u8; 100];
    assert_eq!(ncm.queue(&first).unwrap(), first.len());
    assert_eq!(ncm.queue(&second).unwrap(), second.len());
    assert!(
        bus.take_in_packets(bulk_in).is_empty(),
        "queue must not start the transfer"
    );
    ncm.flush().unwrap();

    let mut packets = Vec::new();
    loop {
        packets.extend(bus.take_in_packets(bulk_in));
        let before = bus.0.packets.borrow().len();
        ncm.endpoint_in_complete(bulk_in);
        if bus.0.packets.borrow().len() == before {
            break;
        }
    }

    let ntb: Vec<u8> = packets.into_iter().flatten().collect();
    assert_eq!(le16(&ntb, 8) as usize, ntb.len());
    let ndp_len = 8 + (8 + 1) * 4;
    assert_eq!(le16(&ntb, 16) as usize, ndp_len);
    let first_offset = le16(&ntb, 20) as usize;
    let first_len = le16(&ntb, 22) as usize;
    let second_offset = le16(&ntb, 24) as usize;
    let second_len = le16(&ntb, 26) as usize;
    assert_eq!(first_len, first.len());
    assert_eq!(second_len, second.len());
    assert_eq!(first_offset, 12 + ndp_len);
    assert_eq!(second_offset, first_offset + first.len());
    assert_eq!(&ntb[first_offset..first_offset + first.len()], &first);
    assert_eq!(&ntb[second_offset..second_offset + second.len()], &second);
    assert_eq!(&ntb[28..32], &[0, 0, 0, 0], "NDP terminator");
}

#[test]
fn class_requests_are_answered() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    let mut device = UsbDeviceBuilder::new(&allocator, 0x1234, 0x5678).build();

    macro_rules! control {
        ($packet:expr) => {{
            bus.push_setup($packet);
            device.poll(&mut [&mut ncm]);
        }};
    }

    // SET_CONFIGURATION: no address state needed by the mock's device stack.
    control!([0x00, 9, 1, 0, 0, 0, 0, 0]);
    assert!(ncm.configured());

    // GET_NTB_PARAMETERS (class, IN, interface 0, 28 bytes).
    control!([0xA1, 0x80, 0, 0, 0, 0, 28, 0]);
    let packets = bus.take_packets();
    let params = packets
        .iter()
        .find(|(addr, data)| *addr == EndpointAddress::EP0_IN && data.len() == 28)
        .map(|(_, data)| data.clone())
        .expect("GET_NTB_PARAMETERS response");
    assert_eq!(le16(&params, 0), 28);
    assert_eq!(le16(&params, 2), 1, "NTB-16 only");
    assert_eq!(le32(&params, 4), TX as u32);
    assert_eq!(le16(&params, 8), 4);
    assert_eq!(le16(&params, 12), 4);
    assert_eq!(le32(&params, 16), RX as u32);
    assert_eq!(le16(&params, 20), 4);
    assert_eq!(le16(&params, 24), 4);
    assert_eq!(le16(&params, 26), 8);

    // SET_INTERFACE(data interface, alt 1) opens the link.
    let data_if = ncm.data_interface();
    control!([0x01, 11, 1, 0, u8::from(data_if), 0, 0, 0]);
    assert!(ncm.link_active());
    assert_eq!(ncm.data_alt_setting(), 1);

    // The first notification is CONNECTION_SPEED_CHANGE.
    let notification = bus
        .take_in_packets(ncm.notification_endpoint())
        .into_iter()
        .next()
        .expect("speed notification");
    assert_eq!(notification[0], 0xA1);
    assert_eq!(notification[1], 0x2A);
    assert_eq!(le16(&notification, 6), 8);

    // SET_ETHERNET_PACKET_FILTER.
    control!([0x21, 0x43, 0x0C, 0x00, 0, 0, 0, 0]);
    assert_eq!(ncm.packet_filter(), 0x000C);

    // SET_NTB_INPUT_SIZE with the 8-byte structure: 4096 and 4 datagrams.
    let comm_if = ncm.communication_interface();
    control!([0x21, 0x86, 0, 0, u8::from(comm_if), 0, 8, 0]);
    let mut request = [0u8; 8];
    request[0..4].copy_from_slice(&4096u32.to_le_bytes());
    request[4..6].copy_from_slice(&4u16.to_le_bytes());
    bus.push_ep0_out(&request);
    device.poll(&mut [&mut ncm]);

    // The transmit limit is clamped to the buffer, the datagram count to what
    // the configured NTB overhead can address.
    control!([0xA1, 0x85, 0, 0, u8::from(comm_if), 0, 8, 0]);
    let packets = bus.take_packets();
    let size = packets
        .iter()
        .rev()
        .find(|(addr, data)| *addr == EndpointAddress::EP0_IN && data.len() == 8)
        .map(|(_, data)| data.clone())
        .expect("GET_NTB_INPUT_SIZE response");
    assert_eq!(le32(&size, 0), TX as u32);
    assert_eq!(le16(&size, 4), 4);
}

#[test]
fn ntb_requests_reject_unsupported_values() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    let mut device = UsbDeviceBuilder::new(&allocator, 0x1234, 0x5678).build();
    bus.push_setup([0x00, 9, 1, 0, 0, 0, 0, 0]);
    device.poll(&mut [&mut ncm]);

    // SET_NTB_FORMAT only accepts NTB-16 (0).
    bus.push_setup([0x21, 0x84, 1, 0, 0, 0, 0, 0]);
    device.poll(&mut [&mut ncm]);
    assert!(bus.0.stalled.get(), "NTB-32 must be rejected");

    // SET_NTB_INPUT_SIZE refuses a size below the 2048-byte floor.
    bus.push_setup([0x21, 0x86, 0, 0, 0, 0, 4, 0]);
    device.poll(&mut [&mut ncm]);
    bus.push_ep0_out(&1024u32.to_le_bytes());
    device.poll(&mut [&mut ncm]);
    assert!(bus.0.stalled.get());
}

#[test]
fn read_reassembles_an_ntb_split_across_packets() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    activate(&mut ncm);
    bus.take_packets();

    let first = [0x11u8; 400];
    let second = [0x22u8; 400];
    let ntb = host_ntb(&[&first, &second], 8);
    assert!(ntb.len() > 512);
    for packet in ntb.chunks(512) {
        bus.push_out(ncm.bulk_out_endpoint(), packet);
    }

    let mut frame = [0u8; 1514];
    assert_eq!(ncm.read(&mut frame).unwrap(), first.len());
    assert_eq!(&frame[..first.len()], &first);
    assert_eq!(ncm.read(&mut frame).unwrap(), second.len());
    assert_eq!(&frame[..second.len()], &second);
}

#[test]
fn a_full_size_ntb_is_terminated_with_a_zero_length_packet() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    activate(&mut ncm);
    bus.take_packets();

    let bulk_in = ncm.bulk_in_endpoint();
    // 56 bytes of headers + 456 bytes of frame = exactly one 512-byte packet.
    let frame = [0x77u8; 456];
    ncm.write(&frame).unwrap();

    let mut packets = Vec::new();
    loop {
        packets.extend(bus.take_in_packets(bulk_in));
        let before = bus.0.packets.borrow().len();
        ncm.endpoint_in_complete(bulk_in);
        if bus.0.packets.borrow().len() == before {
            break;
        }
    }

    assert_eq!(packets.len(), 2);
    assert_eq!(packets[0].len(), 512);
    assert!(packets[1].is_empty());
    assert_eq!(le16(&packets[0], 8) as usize, 512);
    assert_eq!(le16(&packets[0], 20) as usize, 56);
    assert_eq!(&packets[0][56..], &frame);
}

#[test]
fn link_notifications_follow_the_alt_setting() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    activate(&mut ncm);

    let notify = ncm.notification_endpoint();
    let speed = bus.take_in_packets(notify);
    assert_eq!(speed.len(), 1);
    assert_eq!(speed[0][0], 0xA1);
    assert_eq!(speed[0][1], 0x2A);

    // The connection notification is queued behind the speed change.
    ncm.endpoint_in_complete(notify);
    let connected = bus.take_in_packets(notify);
    assert_eq!(connected.len(), 1);
    assert_eq!(&connected[0][..6], &[0xA1, 0x00, 1, 0, 0, 0]);

    // A link change while a notification is in flight is coalesced into the
    // next one.
    ncm.set_link_state(false);
    assert!(bus.take_in_packets(notify).is_empty());
    ncm.endpoint_in_complete(notify);
    let down = bus.take_in_packets(notify);
    assert_eq!(down.len(), 1);
    assert_eq!(&down[0][..6], &[0xA1, 0x00, 0, 0, 0, 0]);
}

#[test]
fn bos_and_ms_os_20_descriptors_are_served() {
    let bus = MockBus::default();
    let allocator = UsbBusAllocator::new(bus.clone());
    let mut buffers = NcmBuffers::<RX, TX>::new();
    let mut ncm = Ncm::new(&allocator, &mut buffers, NcmConfig::default());
    let mut device = UsbDeviceBuilder::new(&allocator, 0x1234, 0x5678).build();
    bus.push_setup([0x00, 9, 1, 0, 0, 0, 0, 0]);
    device.poll(&mut [&mut ncm]);

    // GET_DESCRIPTOR(BOS), 33 bytes.
    bus.push_setup([0x80, 6, 0x00, 0x0F, 0, 0, 33, 0]);
    device.poll(&mut [&mut ncm]);
    let packets = bus.take_packets();
    let bos = packets
        .iter()
        .find(|(addr, data)| *addr == EndpointAddress::EP0_IN && data.len() == 33)
        .map(|(_, data)| data.clone())
        .expect("BOS descriptor");
    assert_eq!(&bos[..5], &[5, 15, 33, 0, 1]);
    assert_eq!(bos[5], 28);
    assert_eq!(bos[6], 16);
    assert_eq!(bos[7], 5);
    assert_eq!(le32(&bos, 25), 0x0603_0000);
    assert_eq!(le16(&bos, 29), 178);
    assert_eq!(bos[31], 1, "MS OS 2.0 vendor code");

    // The vendor request returns the full 178-byte descriptor set. The control
    // pipe sends it in 64-byte packets, so the host has to acknowledge each.
    bus.push_setup([0xC0, 1, 0, 0, 7, 0, 178, 0]);
    device.poll(&mut [&mut ncm]);
    for _ in 0..3 {
        bus.push_in_complete(EndpointAddress::EP0_IN);
        device.poll(&mut [&mut ncm]);
    }
    let mut ms_os = Vec::new();
    for (addr, data) in bus.take_packets() {
        if addr == EndpointAddress::EP0_IN {
            ms_os.extend_from_slice(&data);
        }
    }
    assert_eq!(ms_os.len(), 178, "MS OS 2.0 descriptor set");
    assert_eq!(le16(&ms_os, 0), 10);
    assert_eq!(le16(&ms_os, 2), 0);
    assert_eq!(le32(&ms_os, 4), 0x0603_0000);
    assert_eq!(le16(&ms_os, 8), 178);
    assert_eq!(le16(&ms_os, 10), 8);
    assert_eq!(le16(&ms_os, 12), 1);
    assert_eq!(ms_os[14], 1);
    assert_eq!(le16(&ms_os, 18), 8);
    assert_eq!(le16(&ms_os, 20), 2);
    assert_eq!(ms_os[22], u8::from(ncm.communication_interface()));
    assert_eq!(le16(&ms_os, 26), 20);
    assert_eq!(le16(&ms_os, 28), 3);
    assert_eq!(&ms_os[30..36], b"WINNCM");
    assert_eq!(&ms_os[36..46], &[0u8; 10]);
}
