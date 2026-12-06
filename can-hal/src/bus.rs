use crate::error::CanError;

/// The error state of a CAN bus controller when operating in normal mode.
///
/// In other modes, such as listen-only, the state is implementation defined.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum BusState {
    /// Normal operation; both error counters are below the warning limit.
    ErrorActive,
    /// An error counter has reached the warning limit, but not 128.
    ///
    /// ISO 11898-1 defines three fault confinement states: error active,
    /// error passive and bus-off. This is not a fourth: the node is still
    /// error active and behaves as such. Most controllers report it, as an
    /// early sign that the error counters are climbing.
    ///
    /// The limit is implementation defined: usually 96, and configurable on
    /// some controllers. A backend that can't tell this state reports
    /// `ErrorActive` until a counter reaches 128.
    ErrorWarning,
    /// An error counter has reached 128. The node still communicates, using
    /// passive error flags.
    ErrorPassive,
    /// The transmit error counter exceeded 255. No frames are sent or
    /// received until recovery.
    BusOff,
}

/// Transmit and receive error counters from the CAN controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ErrorCounters {
    pub transmit: u8,
    pub receive: u8,
}

/// Query the health and error state of a CAN bus controller.
///
/// Not all backends support this - it is an optional trait.
pub trait BusStatus {
    type Error: CanError;

    /// Returns the current bus state of the controller.
    fn bus_state(&self) -> Result<BusState, Self::Error>;

    /// Returns the current transmit and receive error counters.
    fn error_counters(&self) -> Result<ErrorCounters, Self::Error>;
}
