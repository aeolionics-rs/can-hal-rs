use std::io;
use std::time::{Duration, Instant};

use socketcan::nl::CanState;
use socketcan::{CanFdSocket, CanInterface, Socket, SocketOptions};

use can_hal::bus::{BusState, BusStatus, ErrorCounters};
use can_hal::channel::{Receive, ReceiveFd, Transmit, TransmitFd};
use can_hal::filter::{Filter, Filterable};
use can_hal::frame::{CanFdFrame, CanFrame, Frame, Timestamped};

use crate::convert;
use crate::error::SocketCanError;

/// A CAN channel backed by a Linux SocketCAN FD socket.
///
/// Implements `Transmit`, `Receive`, `TransmitFd`, `ReceiveFd`, `Filterable`
/// and `BusStatus`.
///
/// Created via [`SocketCanDriver`](crate::SocketCanDriver) or
/// [`SocketCanChannel::open`].
pub struct SocketCanChannel {
    socket: CanFdSocket,
    nonblocking: bool,
    /// The interface, for its state over netlink; `None` for a channel bound
    /// to every CAN interface (index 0).
    iface: Option<CanInterface>,
}

impl SocketCanChannel {
    /// Open a channel on the named interface (e.g., `"vcan0"`, `"can0"`).
    pub fn open(ifname: &str) -> Result<Self, SocketCanError> {
        let socket = CanFdSocket::open(ifname)?;
        let iface = CanInterface::open(ifname).map_err(io::Error::from)?;
        Ok(Self {
            socket,
            nonblocking: false,
            iface: Some(iface),
        })
    }

    /// Open a channel by kernel interface index.
    pub fn open_iface(ifindex: u32) -> Result<Self, SocketCanError> {
        let socket = CanFdSocket::open_iface(ifindex)?;
        Ok(Self {
            socket,
            nonblocking: false,
            iface: (ifindex != 0).then(|| CanInterface::open_iface(ifindex)),
        })
    }

    fn iface(&self) -> Result<&CanInterface, SocketCanError> {
        self.iface.as_ref().ok_or(SocketCanError::Unsupported(
            "a channel bound to every CAN interface has no bus state",
        ))
    }

    fn ensure_blocking(&mut self) -> Result<(), SocketCanError> {
        if self.nonblocking {
            self.socket.set_nonblocking(false)?;
            self.nonblocking = false;
        }
        Ok(())
    }

    fn ensure_nonblocking(&mut self) -> Result<(), SocketCanError> {
        if !self.nonblocking {
            self.socket.set_nonblocking(true)?;
            self.nonblocking = true;
        }
        Ok(())
    }
}

impl Transmit for SocketCanChannel {
    type Error = SocketCanError;

    fn transmit(&mut self, frame: &CanFrame) -> Result<(), Self::Error> {
        let sc_frame = convert::to_socketcan_frame(frame)?;
        self.socket.write_frame(&sc_frame)?;
        Ok(())
    }
}

impl Receive for SocketCanChannel {
    type Error = SocketCanError;
    type Timestamp = Instant;

    fn receive(&mut self) -> Result<Timestamped<CanFrame, Instant>, Self::Error> {
        self.ensure_blocking()?;
        loop {
            let any_frame = self.socket.read_frame()?;
            let now = Instant::now();
            if let Some(frame) = convert::from_socketcan_classic_frame(&any_frame) {
                return Ok(Timestamped::new(frame?, now));
            }
            // Skip FD and error frames - caller wants classic only.
        }
    }

    fn try_receive(&mut self) -> Result<Option<Timestamped<CanFrame, Instant>>, Self::Error> {
        self.ensure_nonblocking()?;
        loop {
            match self.socket.read_frame() {
                Ok(any_frame) => {
                    if let Some(frame) = convert::from_socketcan_classic_frame(&any_frame) {
                        let now = Instant::now();
                        return Ok(Some(Timestamped::new(frame?, now)));
                    }
                    // Skip FD and error frames, drain queue.
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => return Ok(None),
                Err(e) => return Err(SocketCanError::Io(e)),
            }
        }
    }

    fn receive_timeout(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<Timestamped<CanFrame, Instant>>, Self::Error> {
        self.ensure_blocking()?;
        self.socket.set_read_timeout(timeout)?;
        let deadline = Instant::now() + timeout;
        let result = loop {
            match self.socket.read_frame() {
                Ok(any_frame) => {
                    let now = Instant::now();
                    if let Some(frame) = convert::from_socketcan_classic_frame(&any_frame) {
                        break frame.map(|f| Some(Timestamped::new(f, now)));
                    }
                    // Skip FD and error frames. Update remaining timeout.
                    if now >= deadline {
                        break Ok(None);
                    }
                    self.socket.set_read_timeout(deadline - now).ok();
                }
                Err(e)
                    if e.kind() == io::ErrorKind::WouldBlock
                        || e.kind() == io::ErrorKind::TimedOut =>
                {
                    break Ok(None);
                }
                Err(e) => break Err(SocketCanError::Io(e)),
            }
        };
        // Restore to no timeout (infinite blocking).
        self.socket.set_read_timeout(None).ok();
        result
    }
}

impl TransmitFd for SocketCanChannel {
    type Error = SocketCanError;

    fn transmit_fd(&mut self, frame: &CanFdFrame) -> Result<(), Self::Error> {
        let sc_frame = convert::to_socketcan_fd_frame(frame)?;
        self.socket.write_frame(&sc_frame)?;
        Ok(())
    }
}

impl ReceiveFd for SocketCanChannel {
    type Error = SocketCanError;
    type Timestamp = Instant;

    fn receive_fd(&mut self) -> Result<Timestamped<Frame, Instant>, Self::Error> {
        self.ensure_blocking()?;
        loop {
            let any_frame = self.socket.read_frame()?;
            let now = Instant::now();
            if let Some(frame) = convert::from_socketcan_any_frame(&any_frame) {
                return Ok(Timestamped::new(frame?, now));
            }
            // Skip error frames.
        }
    }

    fn try_receive_fd(&mut self) -> Result<Option<Timestamped<Frame, Instant>>, Self::Error> {
        self.ensure_nonblocking()?;
        loop {
            match self.socket.read_frame() {
                Ok(any_frame) => {
                    if let Some(frame) = convert::from_socketcan_any_frame(&any_frame) {
                        let now = Instant::now();
                        return Ok(Some(Timestamped::new(frame?, now)));
                    }
                    // Skip error frames, drain queue.
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => return Ok(None),
                Err(e) => return Err(SocketCanError::Io(e)),
            }
        }
    }

    fn receive_fd_timeout(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<Timestamped<Frame, Instant>>, Self::Error> {
        self.ensure_blocking()?;
        self.socket.set_read_timeout(timeout)?;
        let deadline = Instant::now() + timeout;
        let result = loop {
            match self.socket.read_frame() {
                Ok(any_frame) => {
                    let now = Instant::now();
                    if let Some(frame) = convert::from_socketcan_any_frame(&any_frame) {
                        break frame.map(|f| Some(Timestamped::new(f, now)));
                    }
                    // Skip error frames. Update remaining timeout.
                    if now >= deadline {
                        break Ok(None);
                    }
                    self.socket.set_read_timeout(deadline - now).ok();
                }
                Err(e)
                    if e.kind() == io::ErrorKind::WouldBlock
                        || e.kind() == io::ErrorKind::TimedOut =>
                {
                    break Ok(None);
                }
                Err(e) => break Err(SocketCanError::Io(e)),
            }
        };
        self.socket.set_read_timeout(None).ok();
        result
    }
}

impl Filterable for SocketCanChannel {
    type Error = SocketCanError;

    fn set_filters(&mut self, filters: &[Filter]) -> Result<(), Self::Error> {
        // An empty filter set means "no constraint, accept everything",
        // matching the trait contract. Passing an empty vector to socketcan's
        // set_filters() would otherwise block all frames.
        if filters.is_empty() {
            return self.clear_filters();
        }
        let sc_filters: Vec<_> = filters.iter().map(convert::to_socketcan_filter).collect();
        self.socket.set_filters(&sc_filters)?;
        Ok(())
    }

    fn clear_filters(&mut self) -> Result<(), Self::Error> {
        self.socket.set_filter_accept_all()?;
        Ok(())
    }
}

/// Reads the interface's state and error counters from the kernel, over
/// netlink, as `ip -details link show` does.
///
/// An interface that isn't a CAN controller, such as `vcan`, has neither, and
/// both methods return [`SocketCanError::Unsupported`]. So does
/// `error_counters()` where the controller's driver doesn't report them.
impl BusStatus for SocketCanChannel {
    type Error = SocketCanError;

    fn bus_state(&self) -> Result<BusState, Self::Error> {
        let state = self.iface()?.state().map_err(netlink_error)?;
        match state.map(bus_state_from_can_state) {
            Some(Some(state)) => Ok(state),
            Some(None) => Err(SocketCanError::Io(io::Error::other(
                "the CAN interface is stopped or sleeping",
            ))),
            None => Err(SocketCanError::Unsupported(
                "the interface reports no CAN state",
            )),
        }
    }

    fn error_counters(&self) -> Result<ErrorCounters, Self::Error> {
        let counters = self.iface()?.berr_counter().map_err(netlink_error)?.ok_or(
            SocketCanError::Unsupported("the interface doesn't report error counters"),
        )?;
        // A receive counter can pass 255; the trait's counters are u8.
        #[allow(clippy::cast_possible_truncation)] // clamped to 255 first
        Ok(ErrorCounters {
            transmit: counters.txerr.min(255) as u8,
            receive: counters.rxerr.min(255) as u8,
        })
    }
}

/// Map the kernel's CAN state to a [`BusState`], or `None` for a controller
/// that is stopped or asleep, which has no bus state.
const fn bus_state_from_can_state(state: CanState) -> Option<BusState> {
    match state {
        CanState::ErrorActive => Some(BusState::ErrorActive),
        CanState::ErrorWarning => Some(BusState::ErrorWarning),
        CanState::ErrorPassive => Some(BusState::ErrorPassive),
        CanState::BusOff => Some(BusState::BusOff),
        CanState::Stopped | CanState::Sleeping => None,
    }
}

/// A netlink query failed. Its error type is the netlink library's, so keep
/// only its message.
fn netlink_error(e: impl std::fmt::Display) -> SocketCanError {
    SocketCanError::Io(io::Error::other(e.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bus_state_from_kernel_states() {
        assert_eq!(
            bus_state_from_can_state(CanState::ErrorActive),
            Some(BusState::ErrorActive)
        );
        assert_eq!(
            bus_state_from_can_state(CanState::ErrorWarning),
            Some(BusState::ErrorWarning)
        );
        assert_eq!(
            bus_state_from_can_state(CanState::ErrorPassive),
            Some(BusState::ErrorPassive)
        );
        assert_eq!(
            bus_state_from_can_state(CanState::BusOff),
            Some(BusState::BusOff)
        );
        assert_eq!(bus_state_from_can_state(CanState::Stopped), None);
        assert_eq!(bus_state_from_can_state(CanState::Sleeping), None);
    }
}
