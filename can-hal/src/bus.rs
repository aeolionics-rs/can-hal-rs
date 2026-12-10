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

/// The kind of a bus error, as a controller tells it ([`Event::BusError`](crate::Event::BusError)).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum BusErrorKind {
    /// A bit read back other than it was sent, the controller not saying which way.
    Bit,
    /// A recessive bit sent and read back dominant.
    BitRecessive,
    /// A dominant bit sent and read back recessive.
    BitDominant,
    /// More than five equal bits in a row.
    Stuff,
    /// A fixed-form field held an illegal bit.
    Form,
    /// A frame sent wasn't acknowledged.
    Acknowledgement,
    /// A frame received didn't match its CRC.
    Crc,
    /// An error the controller doesn't say the kind of.
    Other,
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

/// Running counts from a controller, since it was opened. Each is `None` where the backend
/// does not report it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct BusStatistics {
    /// Frames received.
    pub rx_frames: Option<u64>,
    /// Frames transmitted.
    pub tx_frames: Option<u64>,
    /// Frames received but lost before the caller took them: a full receive queue, or the
    /// controller's receive buffer overrunning.
    pub rx_dropped: Option<u64>,
    /// Of those, the ones lost to the controller's receive buffer overrunning.
    pub rx_overruns: Option<u64>,
    /// Transmissions that lost arbitration and were retried.
    pub arbitration_lost: Option<u64>,
    /// Bus errors seen (bit, stuff, form, CRC or acknowledgement errors).
    pub bus_errors: Option<u64>,
    /// Transmissions the controller gave up on.
    pub tx_failed: Option<u64>,
}

/// Query a controller's running counts.
///
/// Not all backends support this - it is an optional trait.
pub trait Statistics {
    type Error: CanError;

    /// The counts so far.
    fn statistics(&self) -> Result<BusStatistics, Self::Error>;
}
