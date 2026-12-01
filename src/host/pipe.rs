//! Bulk, interrupt and isochronous pipes.
//!
//! A pipe owns one host channel. Bulk and interrupt pipes also own the
//! endpoint's data toggle; reads and writes are one transfer each: they are
//! split into packets of the endpoint's maximum packet size and stop at the
//! first short packet, which is what the USB specification calls a transfer.
//!
//! Isochronous endpoints have neither a handshake nor a toggle: each call moves
//! exactly one packet, and the caller paces itself to the endpoint's interval.

use core::cell::Cell;

use crate::endpoint::{EndpointAddress, EndpointType};
use crate::host::controller::{Channel, EndpointConfig, HostController, Toggle};
use crate::host::error::{HostError, HostResult};

/// An endpoint of an enumerated device.
pub struct Pipe<'d, C: HostController> {
    controller: &'d C,
    channel: Channel,
    endpoint: EndpointConfig,
    /// Toggle the next packet is sent with.
    toggle: Cell<Toggle>,
}

impl<'d, C: HostController> Pipe<'d, C> {
    pub(crate) fn new(controller: &'d C, channel: Channel, endpoint: EndpointConfig) -> Self {
        Self {
            controller,
            channel,
            endpoint,
            toggle: Cell::new(Toggle::Data0),
        }
    }

    /// Endpoint number and direction.
    #[inline]
    pub fn address(&self) -> EndpointAddress {
        self.endpoint.address
    }

    /// Maximum packet size.
    #[inline]
    pub fn max_packet(&self) -> u16 {
        self.endpoint.max_packet
    }

    /// Bulk or interrupt.
    #[inline]
    pub fn transfer_type(&self) -> EndpointType {
        self.endpoint.transfer
    }

    /// Restart the data toggle at DATA0, as `CLEAR_FEATURE(ENDPOINT_HALT)`
    /// requires.
    pub(crate) fn reset_toggle(&self) {
        self.toggle.set(Toggle::Data0);
    }

    /// Receive one transfer, stopping at a short packet or when `buffer` is
    /// full.
    pub fn read(&self, buffer: &mut [u8]) -> HostResult<usize> {
        let max_packet = self.max_packet() as usize;
        let mut done = 0;

        while done < buffer.len() {
            let chunk = (buffer.len() - done).min(max_packet);
            let received = self.controller.transfer_in(
                self.channel,
                self.toggle.get(),
                &mut buffer[done..done + chunk],
            )?;
            self.advance();
            done += received;
            if received < chunk {
                break;
            }
        }
        Ok(done)
    }

    /// Send one transfer.
    ///
    /// An empty `data` sends a single zero-length packet, which is how a bulk
    /// transfer is terminated early.
    pub fn write(&self, data: &[u8]) -> HostResult<usize> {
        let max_packet = self.max_packet() as usize;
        let mut done = 0;

        while done < data.len() {
            let chunk = (data.len() - done).min(max_packet);
            self.controller.transfer_out(
                self.channel,
                self.toggle.get(),
                &data[done..done + chunk],
            )?;
            self.advance();
            done += chunk;
        }
        if data.is_empty() {
            self.controller
                .transfer_out(self.channel, self.toggle.get(), &[])?;
            self.advance();
        }
        Ok(done)
    }

    fn advance(&self) {
        self.toggle.set(match self.toggle.get() {
            Toggle::Data0 => Toggle::Data1,
            Toggle::Data1 => Toggle::Data0,
        });
    }
}

impl<C: HostController> Drop for Pipe<'_, C> {
    fn drop(&mut self) {
        self.controller.free_channel(self.channel);
    }
}

/// An isochronous pipe.
///
/// The USB specification gives isochronous transfers no handshake and no
/// retry, so a packet that the bus could not carry is reported as zero bytes
/// on [`read`](Self::read) and dropped on [`write`](Self::write). The
/// controller schedules each packet for the next service opportunity of the
/// channel; the caller decides when to ask again, which is what sets the packet
/// rate.
pub struct IsoPipe<'d, C: HostController> {
    controller: &'d C,
    channel: Channel,
    endpoint: EndpointConfig,
}

impl<'d, C: HostController> IsoPipe<'d, C> {
    pub(crate) fn new(controller: &'d C, channel: Channel, endpoint: EndpointConfig) -> Self {
        Self {
            controller,
            channel,
            endpoint,
        }
    }

    /// Endpoint number and direction.
    #[inline]
    pub fn address(&self) -> EndpointAddress {
        self.endpoint.address
    }

    /// Maximum packet size.
    #[inline]
    pub fn max_packet(&self) -> u16 {
        self.endpoint.max_packet
    }

    /// `bInterval` of the endpoint: one packet per this many (micro)frames.
    #[inline]
    pub fn interval(&self) -> u8 {
        self.endpoint.interval
    }

    /// Receive one packet, at most `max_packet` bytes.
    ///
    /// `Ok(0)` means the interval passed without data; an isochronous stream is
    /// allowed to lose packets, so this is not reported as an error.
    pub fn read(&self, buffer: &mut [u8]) -> HostResult<usize> {
        let max_packet = self.max_packet() as usize;
        if max_packet == 0 {
            return Err(HostError::Protocol);
        }
        let length = buffer.len().min(max_packet);
        self.controller
            .transfer_iso_in(self.channel, &mut buffer[..length])
    }

    /// Send one packet, at most `max_packet` bytes.
    pub fn write(&self, data: &[u8]) -> HostResult<()> {
        let max_packet = self.max_packet() as usize;
        if max_packet == 0 {
            return Err(HostError::Protocol);
        }
        if data.len() > max_packet {
            return Err(HostError::Overflow);
        }
        self.controller.transfer_iso_out(self.channel, data)
    }
}

impl<C: HostController> Drop for IsoPipe<'_, C> {
    fn drop(&mut self) {
        self.controller.free_channel(self.channel);
    }
}
