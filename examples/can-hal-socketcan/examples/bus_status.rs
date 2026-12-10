// Hardware requirements:
//   - A SocketCAN-compatible adapter (e.g. KVASER, Lawicel, USBtin, MCP2515-based)
//   - Optionally, a second CAN adapter connected for a loaded bus
//   - Note: this example only reads the bus state and error counters; it never
//     transmits. To see the state change, have another node send at a different
//     bitrate, which makes this controller count receive errors.
//
// Software requirements:
//   - Linux only (SocketCAN is a Linux kernel subsystem)
//   - Adapter kernel module loaded (e.g. kvaser_usb, gs_usb, peak_usb, etc.)
//   - A virtual interface (vcan) has no bus state: bus_state() returns
//     Unsupported there.
//
// Interface setup (run as root or with sudo):
//   sudo ip link set can0 type can bitrate 500000
//   sudo ip link set can0 up
//
// Usage:
//   cargo run --example bus_status
//   cargo run --example bus_status -- <interface>
//
//   interface: SocketCAN interface name (default: "can0")

use std::env;
use std::thread;
use std::time::Duration;

use can_hal::{BusState, BusStatus};
use can_hal_socketcan::SocketCanChannel;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ifname = env::args().nth(1).unwrap_or_else(|| "can0".into());

    println!("Opening SocketCAN interface '{ifname}'...");

    let channel = SocketCanChannel::open(&ifname)?;

    println!("Channel opened. Polling bus status...");
    println!("Press Ctrl+C to stop.\n");

    loop {
        let state = channel.bus_state()?;
        let counters = match channel.error_counters() {
            Ok(c) => format!("TX errors: {}  |  RX errors: {}", c.transmit, c.receive),
            Err(e) => format!("error counters: {e}"),
        };

        let state_str = match state {
            BusState::ErrorActive => "Error Active (normal)",
            BusState::ErrorWarning => "Error Warning",
            BusState::ErrorPassive => "Error Passive",
            BusState::BusOff => "Bus Off",
            _ => "Unknown",
        };

        println!("Bus: {state_str}  |  {counters}");

        thread::sleep(Duration::from_secs(1));
    }
}
