//! osc-native transport driver (osc-protocol `docs/specification.md`): break-framed
//! RX over a counted DMA ring, enable-when-ready TX with hardware CRC,
//! snoop-driven status chains. The composite lands with the composition
//! chunk; sub-drivers are pure state machines.

pub mod chain;
mod clock;
mod decode;
pub mod framer;
mod servo_bus;
pub mod snapshot;
mod trim;
pub mod tx;

pub use servo_bus::{LinkDiag, ServoBus};

/// Minimum reply lead after the frame being answered, in us (protocol sec 6). Fixed
/// time, not byte-times: the margin covers the host's TC->release register
/// poke -- a time-domain quantity -- so it neither balloons at 0.5M (2
/// byte-times was 40 us of mandated silence) nor thins at 3M.
pub const REPLY_GAP_US: u32 = 12;

/// The rescue window: the main-loop line sampler declares the rescue-rate
/// switch once a dominant low has stood this long by the servo's clock. With
/// the sampler's period and the clock's tolerance that lands inside the band
/// of protocol sec 8.1 (never under 250 us, always by 800 us), which
/// `rescue_window_spans_one_sample_period` pins. Measured by the sampler,
/// not by the transport: the break detector wakes once per low span, a
/// break-length in, so no wake can measure how long a pulse holds.
pub const RESCUE_LOW_US: u32 = 300;

/// Largest legal frame footprint in ring bytes (protocol sec 3.1).
pub const FRAME_MAX: usize = osc_protocol::wire::footprint(u8::MAX);

/// The RX ring's storage type of a provider bundle.
pub(crate) type RxBytes<P> =
    <<P as crate::traits::bus::Providers>::Ring as crate::traits::bus::RxRing>::Bytes;

/// CRC spin backstop, iterations per covered byte: the hardware engine runs
/// ~8x wire speed (F6), so this is orders of magnitude past any healthy
/// completion. Shared by TX generation ([`tx`]) and RX validation
/// ([`servo_bus`]) -- one CRC engine serves both.
pub(crate) const SPIN_PER_BYTE: u32 = 64;
