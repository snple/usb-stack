# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `device::class::ncm`: a USB CDC NCM (Network Control Model) class that
  presents an Ethernet interface to the host. It emits the NCM function
  descriptors, answers the class requests a host needs (`GET_NTB_PARAMETERS`,
  `GET/SET_NTB_FORMAT`, `GET/SET_NTB_INPUT_SIZE`, `SET_ETHERNET_PACKET_FILTER`),
  sends the link notifications, and moves Ethernet frames in NTB-16 blocks in
  both directions. NTB buffers are caller-provided so the RAM cost is visible.
  It also serves the BOS / Microsoft OS 2.0 descriptors with the `WINNCM`
  compatible ID, so Windows selects its built-in NCM driver.
- `device::UsbBus::write_all`: an optional entry point for handing a whole
  multi-packet IN transfer to the bus at once. Backends that can keep the
  endpoint enabled across packets override it; the default returns
  `Unsupported` and callers fall back to one `write` per packet.

### Fixed

- `device::class::cdc_acm::CdcAcm::write_all` keeps the terminating
  zero-length packet for the packet that actually left the endpoint, even when
  it gives up on `budget`, and advances by the count the bus reported instead of
  the slice length. A caller that gave up mid-transfer used to leave a full-size
  packet in the host's open transfer, where the reader never saw those bytes.
- `device::class::uac1::AudioClass::write` and
  `device::class::uac2::Uac2Class::write` reject a packet longer than the
  endpoint's maximum packet size with `BufferOverflow` rather than letting the
  bus shorten an isochronous packet, which desynchronises the host's stream.

### Changed

- `UsbBus::read`/`UsbBus::write` say what `BufferOverflow` means for each
  direction: a rejected read consumes the packet, a rejected write transmits
  nothing.

## [0.4.0] - 2026-11-27

### Added

- `device::class::uac2`: a USB Audio Class 2.0 class. It emits the UAC 2.0
  AudioControl topology (Clock Source, Input/Output Terminals, optional Feature
  Unit) plus one AudioStreaming interface per direction with alternate setting
  1, answers the class-specific control requests a host needs to set the
  sample rate (`SAM_FREQ`) and to read/write mute and volume, and moves one
  isochronous packet per `read`/`write` like the UAC 1.0 class does.

## [0.3.0] - 2026-11-20

### Added

- `host::class::hub`: a USB 2.0 hub driver. `Hub::open` reads the hub class
  descriptor, `power_ports` switches the downstream ports on, `port_status`
  exposes `wPortStatus`/`wPortChange`, `reset_port` resets a port, and
  `enumerate_child` enumerates the device behind it.
- `host::AddressPool`: hands out unique device addresses, which hubs need
  because every device on the bus has one.
- `host::HubRoute` and `host::Translator`, carried in `EndpointConfig`, so a
  controller knows a device's speed and where it sits below the root port. A
  FS/LS device behind a high-speed hub carries the translator it needs;
  controllers without split-transaction support reject it with
  `HostError::Unsupported`.

### Changed

- `host::EndpointConfig` gained `speed` and `route`. Host controller
  implementations have to pass them on to the hardware (a low-speed device
  behind a full-speed hub needs the low-speed signalling bit, for example).
- `host::Device` exposes `route()` and `host::Device::open` fills the new
  `EndpointConfig` fields.

### Fixed

- `device::class::cdc_acm::CdcAcm` now terminates a transfer that ends on a
  full-size packet with a zero-length packet from `UsbClass::poll`. A bulk
  transfer only ends on a *short* packet, so without the terminator a host
  driver kept the data in its pending IN URB: on Linux, `printf 'A%.0s' {1..64}`
  to `/dev/ttyACM0` produced no echo until the next write arrived. The
  terminator is emitted once the endpoint has acknowledged the full packet;
  a payload that already ends on a short packet is left untouched, and an
  empty `write_all` now sends just that terminator (a flush).

## [0.2.0] - 2026-11-20

The crate now covers both directions of a USB link and is split accordingly.
Nothing was kept for compatibility with 0.1: import paths moved.

### Added

- Host side: `host::HostController` trait (port state, bus reset, channels,
  one packet per transaction), `host::Host` (port reset + enumeration),
  `host::Device` (control transfers, string decoding, `Pipe` creation),
  `host::Pipe` (bulk and interrupt transfers with the data toggle tracked by the
  stack), descriptor parsing (`host::Configuration`, `Interface`,
  `EndpointDescriptor`) and a HID boot keyboard driver (`host::class::hid::Keyboard`).
- `request::Request` now builds as well as parses SETUP packets, so the host
  constructs the same type the device side parses (`to_bytes`, `get_descriptor`,
  `set_address`, `set_configuration`, `set_interface`, `get_status`,
  `set_feature`, `clear_feature`, `clear_halt`, `custom`).
- `request::Request::parse` returns `Option` instead of `UsbResult`.
- Host classes live under `host::class`, mirroring `device::class`.
- `host` tests: a simulated boot keyboard exercising enumeration order, control
  stage toggles, string descriptors, pipes and STALL propagation.

### Changed

- The device stack moved under `device`: `device::bus`, `device::class`,
  `device::control`, `device::descriptor` (`DescriptorWriter`), `device::error`,
  `device::endpoint` (the `Endpoint` handles) and `device::UsbDevice`.
  `device` re-exports the shared vocabulary, so a class usually only imports
  `usb_stack::device`.
- The vocabulary both directions share lives at the crate root:
  `endpoint` (numbers, directions, transfer types), `descriptor` (descriptor and
  class codes) and `request` (SETUP packets, request types, standard requests).
- `MAX_ENDPOINTS`, `CONTROL_MAX_PACKET_SIZE` and `BULK_MAX_PACKET_SIZE` stay at
  the crate root.

## [0.1.0] - 2026-11-20

First release, extracted from the `rp2350-usb`, `ch32x035-usb` and
`esp32p4-usb` HAL crates.

### Added

- `UsbBus` trait (packet-oriented, speed agnostic) with `UsbBusAllocator` for
  endpoints, interfaces and string descriptors, and the `MAX_PACKET_SIZE`
  associated constant so classes size their endpoints per bus speed (64 bytes
  full speed, 512 high speed).
- `UsbDevice` / `UsbDeviceBuilder`: device state machine, standard control
  transfers, descriptor assembly and control-transfer dispatch.
- `ControlPipe` EP0 state machine with `ControlIn` / `ControlOut` handles;
  the EP0 packet size is configurable per device.
- `DescriptorWriter` plus standard descriptor, class, request and language-ID
  constants.
- Endpoint abstractions: `EndpointAddress`, `Direction`, `EndpointType`,
  `Endpoint` handles with `read` / `write` / `stall`.
- `UsbClass` trait and ready-made classes: CDC-ACM (`write_all`, interface
  getters), HID (boot keyboard, boot mouse, custom reports, HID Power Device),
  GS_USB (SocketCAN over USB), i2c-tiny-usb and UAC 1.0 audio.
- Optional `defmt` logging; the crate itself has no mandatory dependencies and
  is `no_std`.

[Unreleased]: https://github.com/snple/usb-stack/compare/v0.3.0...HEAD
[0.3.0]: https://github.com/snple/usb-stack/releases/tag/v0.3.0
[0.2.0]: https://github.com/snple/usb-stack/releases/tag/v0.2.0
[0.1.0]: https://github.com/snple/usb-stack/releases/tag/v0.1.0
