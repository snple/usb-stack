//! Isochronous pipes against a simulated capture endpoint.
//!
//! The mock behaves the way a real controller looks from the protocol layer: a
//! channel is programmed for one endpoint, and an isochronous transfer moves one
//! packet or reports that the interval passed without data.

use core::cell::RefCell;

use usb_stack::descriptor::descriptor_type;
use usb_stack::endpoint::{EndpointAddress, EndpointType};
use usb_stack::host::descriptor::EndpointDescriptor;
use usb_stack::host::{
    Channel, Device, DeviceAddress, EndpointConfig, Host, HostController, HostError, HostResult,
    PortStatus, Speed, Toggle,
};
use usb_stack::request::{Request, RequestType, StandardRequest};

// ─── Descriptors of the simulated device ─────────────────────────────────────

const DEVICE_DESCRIPTOR: [u8; 18] = [
    18, // bLength
    descriptor_type::DEVICE,
    0x00,
    0x02, // bcdUSB 2.00
    0x00, // bDeviceClass
    0x00, // bDeviceSubClass
    0x00, // bDeviceProtocol
    64,   // bMaxPacketSize0
    0x34,
    0x12, // idVendor
    0x78,
    0x56, // idProduct
    0x00,
    0x01, // bcdDevice
    0,    // iManufacturer
    0,    // iProduct
    0,    // iSerialNumber
    1,    // bNumConfigurations
];

/// One interface whose alternate setting 1 carries a 96-byte isochronous IN
/// endpoint, which is how a capture stream is described.
const CONFIG_DESCRIPTOR: [u8; 34] = [
    9, // bLength
    descriptor_type::CONFIGURATION,
    34,
    0,    // wTotalLength
    1,    // bNumInterfaces
    1,    // bConfigurationValue
    0,    // iConfiguration
    0x80, // bmAttributes: bus powered
    50,   // bMaxPower: 100 mA
    // Interface 0, alternate setting 0: no endpoints
    9, // bLength
    descriptor_type::INTERFACE,
    0, // bInterfaceNumber
    0, // bAlternateSetting
    0, // bNumEndpoints
    0x01,
    0x02,
    0x00, // audio streaming
    0,    // iInterface
    // Interface 0, alternate setting 1: the stream
    9,
    descriptor_type::INTERFACE,
    0, // bInterfaceNumber
    1, // bAlternateSetting
    1, // bNumEndpoints
    0x01,
    0x02,
    0x00,
    0, // iInterface
    // Isochronous IN, one 96-byte packet per frame
    7, // bLength
    descriptor_type::ENDPOINT,
    0x82, // bEndpointAddress
    0x01, // bmAttributes: isochronous
    96,
    0, // wMaxPacketSize
    1, // bInterval
];

// ─── Simulated controller ────────────────────────────────────────────────────

struct State {
    channels: [bool; 4],
    configs: [Option<EndpointConfig>; 4],
    address: u8,
    /// Payload of the control transfer in flight and how much of it was sent.
    response: Vec<u8>,
    sent: usize,
    /// Alternate setting `SET_INTERFACE` selected.
    alternate: Option<(u8, u8)>,
    /// Packets waiting on the isochronous IN endpoint.
    packets: Vec<Vec<u8>>,
    /// Length the protocol layer asked the controller for.
    requested: Vec<usize>,
    /// Packets handed to the isochronous OUT endpoint.
    sent_out: Vec<usize>,
}

pub struct MockController {
    state: RefCell<State>,
    /// Whether `configure` accepts isochronous endpoints, the way a controller
    /// without an isochronous path refuses them.
    iso: bool,
}

impl MockController {
    fn new() -> Self {
        Self::with_iso(true)
    }

    fn with_iso(iso: bool) -> Self {
        Self {
            state: RefCell::new(State {
                channels: [false; 4],
                configs: [None; 4],
                address: 0,
                response: Vec::new(),
                sent: 0,
                alternate: None,
                packets: Vec::new(),
                requested: Vec::new(),
                sent_out: Vec::new(),
            }),
            iso,
        }
    }

    fn queue_packet(&self, packet: &[u8]) {
        self.state.borrow_mut().packets.push(packet.to_vec());
    }

    fn requested_lengths(&self) -> Vec<usize> {
        self.state.borrow().requested.clone()
    }

    fn sent_out(&self) -> Vec<usize> {
        self.state.borrow().sent_out.clone()
    }

    fn alternate(&self) -> Option<(u8, u8)> {
        self.state.borrow().alternate
    }

    fn open_channels(&self) -> usize {
        self.state
            .borrow()
            .channels
            .iter()
            .filter(|used| **used)
            .count()
    }
}

fn running() -> PortStatus {
    PortStatus {
        connected: true,
        enabled: true,
        speed: Speed::Full,
        overcurrent: false,
    }
}

impl HostController for MockController {
    fn port_status(&self) -> PortStatus {
        running()
    }

    fn reset_port(&self) -> HostResult<PortStatus> {
        let mut state = self.state.borrow_mut();
        state.address = 0;
        state.response.clear();
        state.sent = 0;
        drop(state);
        Ok(running())
    }

    fn alloc_channel(&self) -> HostResult<Channel> {
        let mut state = self.state.borrow_mut();
        match state.channels.iter().position(|used| !used) {
            Some(index) => {
                state.channels[index] = true;
                state.configs[index] = None;
                Ok(Channel::new(index as u8))
            }
            None => Err(HostError::NoChannel),
        }
    }

    fn free_channel(&self, channel: Channel) {
        let mut state = self.state.borrow_mut();
        state.channels[channel.index()] = false;
        state.configs[channel.index()] = None;
    }

    fn configure(
        &self,
        channel: Channel,
        _device: DeviceAddress,
        endpoint: &EndpointConfig,
    ) -> HostResult<()> {
        if matches!(endpoint.transfer, EndpointType::Isochronous { .. }) && !self.iso {
            return Err(HostError::Unsupported);
        }
        self.state.borrow_mut().configs[channel.index()] = Some(*endpoint);
        Ok(())
    }

    fn setup(&self, channel: Channel, packet: &[u8]) -> HostResult<()> {
        let request: Request = Request::parse(packet).expect("a SETUP packet is eight bytes");
        if self.state.borrow().configs[channel.index()].is_none() {
            return Err(HostError::Protocol);
        }

        let mut state = self.state.borrow_mut();
        state.response.clear();
        state.sent = 0;

        match request.request {
            StandardRequest::GET_DESCRIPTOR => {
                let kind = (request.value >> 8) as u8;
                let data: &[u8] = match kind {
                    descriptor_type::DEVICE => &DEVICE_DESCRIPTOR,
                    descriptor_type::CONFIGURATION => &CONFIG_DESCRIPTOR,
                    _ => return Err(HostError::Stall),
                };
                let length = usize::from(request.length).min(data.len());
                state.response.extend_from_slice(&data[..length]);
                Ok(())
            }
            StandardRequest::SET_ADDRESS => {
                state.address = request.value as u8;
                Ok(())
            }
            StandardRequest::SET_CONFIGURATION => Ok(()),
            StandardRequest::SET_INTERFACE => {
                state.alternate = Some((request.index as u8, request.value as u8));
                Ok(())
            }
            _ if request.request_type == RequestType::Class => Ok(()),
            _ => Err(HostError::Stall),
        }
    }

    fn transfer_in(
        &self,
        channel: Channel,
        _toggle: Toggle,
        buffer: &mut [u8],
    ) -> HostResult<usize> {
        let mut state = self.state.borrow_mut();
        if state.configs[channel.index()].is_none() {
            return Err(HostError::Protocol);
        }
        let remaining = state.response.len() - state.sent;
        let length = remaining.min(buffer.len());
        buffer[..length].copy_from_slice(&state.response[state.sent..state.sent + length]);
        state.sent += length;
        Ok(length)
    }

    fn transfer_out(&self, channel: Channel, _toggle: Toggle, _data: &[u8]) -> HostResult<()> {
        if self.state.borrow().configs[channel.index()].is_none() {
            return Err(HostError::Protocol);
        }
        Ok(())
    }

    fn transfer_iso_in(&self, channel: Channel, buffer: &mut [u8]) -> HostResult<usize> {
        let mut state = self.state.borrow_mut();
        if state.configs[channel.index()].is_none() {
            return Err(HostError::Protocol);
        }
        state.requested.push(buffer.len());
        match state.packets.first().cloned() {
            Some(packet) => {
                state.packets.remove(0);
                let length = packet.len().min(buffer.len());
                buffer[..length].copy_from_slice(&packet[..length]);
                Ok(length)
            }
            // The interval passed without data, which an isochronous stream
            // tolerates.
            None => Ok(0),
        }
    }

    fn transfer_iso_out(&self, channel: Channel, data: &[u8]) -> HostResult<()> {
        let mut state = self.state.borrow_mut();
        if state.configs[channel.index()].is_none() {
            return Err(HostError::Protocol);
        }
        state.sent_out.push(data.len());
        Ok(())
    }

    fn wait_millis(&self, _millis: u32) {}
}

/// Enumerate and select the alternate setting that carries the isochronous
/// endpoint, which is what a device needs before the stream exists.
fn open_stream<C: HostController>(device: &Device<'_, C>) -> EndpointDescriptor {
    let mut chosen = None;
    for interface in device.configuration().interfaces() {
        match interface
            .endpoints()
            .find(|endpoint| matches!(endpoint.transfer_type(), EndpointType::Isochronous { .. }))
        {
            Some(endpoint) => {
                chosen = Some((interface.number(), interface.alternate_setting(), endpoint));
                break;
            }
            None => continue,
        }
    }

    let (number, alternate, endpoint) = chosen.expect("an isochronous endpoint");
    if alternate != 0 {
        let request = Request::set_interface(number, alternate);
        device.control(&request, &mut []).expect("SET_INTERFACE");
    }
    endpoint
}

// ─── Tests ───────────────────────────────────────────────────────────────────

#[test]
fn moves_one_packet_per_call() {
    let controller = MockController::new();
    let host = Host::new(&controller);
    let device = host.enumerate().expect("the device enumerates");

    let endpoint = open_stream(&device);
    assert_eq!(endpoint.address.raw(), 0x82);
    assert_eq!(endpoint.max_packet, 96);
    assert_eq!(endpoint.interval, 1);
    assert_eq!(controller.alternate(), Some((0, 1)));

    let pipe = device.open_iso(&endpoint).expect("the pipe opens");
    assert_eq!(pipe.address(), EndpointAddress::in_(2));
    assert_eq!(pipe.max_packet(), 96);
    assert_eq!(pipe.interval(), 1);

    controller.queue_packet(&[0xa5; 96]);
    controller.queue_packet(&[0x5a; 32]);

    let mut buffer = [0u8; 96];
    assert_eq!(pipe.read(&mut buffer), Ok(96));
    assert_eq!(buffer[0], 0xa5);
    assert_eq!(pipe.read(&mut buffer), Ok(32));
    assert_eq!(buffer[0], 0x5a);
    // Nothing left: the core reports a lost interval instead of blocking.
    assert_eq!(pipe.read(&mut buffer), Ok(0));
}

#[test]
fn reads_never_ask_for_more_than_a_packet() {
    let controller = MockController::new();
    let host = Host::new(&controller);
    let device = host.enumerate().expect("the device enumerates");
    let pipe = device
        .open_iso(&open_stream(&device))
        .expect("the pipe opens");

    let mut buffer = [0u8; 512];
    assert_eq!(pipe.read(&mut buffer), Ok(0));
    assert_eq!(controller.requested_lengths(), vec![96]);
}

#[test]
fn writes_reject_a_packet_larger_than_the_endpoint() {
    let controller = MockController::new();
    let host = Host::new(&controller);
    let device = host.enumerate().expect("the device enumerates");
    let pipe = device
        .open_iso(&open_stream(&device))
        .expect("the pipe opens");

    assert_eq!(pipe.write(&[0u8; 97]), Err(HostError::Overflow));
    assert!(pipe.write(&[0u8; 96]).is_ok());
    assert_eq!(controller.sent_out(), vec![96]);
}

#[test]
fn the_channel_is_freed_with_the_pipe() {
    let controller = MockController::new();
    let host = Host::new(&controller);
    let device = host.enumerate().expect("the device enumerates");
    let endpoint = open_stream(&device);

    let pipe = device.open_iso(&endpoint).expect("the pipe opens");
    assert_eq!(controller.open_channels(), 2);
    drop(pipe);
    // Only the control channel EP0 keeps is left.
    assert_eq!(controller.open_channels(), 1);
}

#[test]
fn a_controller_without_an_isochronous_path_reports_unsupported() {
    let controller = MockController::with_iso(false);
    let host = Host::new(&controller);
    let device = host.enumerate().expect("the device enumerates");

    let endpoint = open_stream(&device);
    assert_eq!(
        device.open_iso(&endpoint).err(),
        Some(HostError::Unsupported)
    );
    // The channel is handed back when the endpoint is refused.
    assert_eq!(controller.open_channels(), 1);
}

#[test]
fn only_isochronous_endpoints_open_as_a_stream() {
    let controller = MockController::new();
    let host = Host::new(&controller);
    let device = host.enumerate().expect("the device enumerates");

    let bulk = EndpointDescriptor {
        address: EndpointAddress::out(1),
        attributes: 0x02,
        max_packet: 64,
        interval: 0,
    };
    assert_eq!(device.open_iso(&bulk).err(), Some(HostError::Unsupported));

    let empty = EndpointDescriptor {
        address: EndpointAddress::in_(1),
        attributes: 0x01,
        max_packet: 0,
        interval: 1,
    };
    assert_eq!(device.open_iso(&empty).err(), Some(HostError::Malformed));
}
