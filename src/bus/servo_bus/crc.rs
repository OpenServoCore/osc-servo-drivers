//! RX-side CRC feed/verify over the ring, plus the anchor's INST accessor.

use dma_buffers::ring::RingArray;
use osc_protocol::wire::Inst;

use super::super::RxBytes;
use super::ServoBus;
use crate::traits::bus::{CrcEngine, Providers, RxRing};

impl<P: Providers> ServoBus<P> {
    /// Feed the covered span into the CRC engine straight from the ring -- no
    /// M2M staging. Even-align the halfword feed by dropping the break's
    /// leading `0x00` when the anchor is odd (an init-0 no-op, so the CRC is
    /// unchanged); the ring base is halfword-aligned (`ring` is
    /// `repr(align(2))`). A ring-wrap splits into two accumulating arms -- the
    /// engine sums across them. A trailing odd byte is left for the fold at
    /// verify. Direct feed is safe against the live circular ring: the engine
    /// runs ~8x wire speed, so it drains the covered span long before the write
    /// cursor could lap the ring back onto it.
    #[cfg_attr(target_arch = "riscv32", inline(never))]
    #[rustc_align(4)]
    pub(super) fn crc_feed(&mut self, anchor: u16, footprint: u16) {
        let anchor = anchor as usize;
        let odd = anchor & 1;
        // The even bulk of the covered span. The mask clears bit 0 and keeps
        // the count below the ring length in one instruction.
        let n = (footprint as usize).wrapping_sub(2 + odd) & (RxBytes::<P>::MASK & !1);
        // SAFETY: `n` is below the ring length by the mask.
        let bulk = unsafe { self.ring.bytes().region_unchecked(anchor + odd, n) };
        self.crc.reset();
        let (head, tail) = bulk.segments();
        self.crc.feed(head);
        if !tail.is_empty() {
            self.crc.feed(tail);
        }
    }

    /// The covered byte the even-bulk feed left behind, if the span was odd.
    fn crc_tail(&self, anchor: u16, footprint: u16) -> Option<u8> {
        let anchor = anchor as usize;
        let start = anchor + (anchor & 1);
        let end = anchor + footprint as usize - 2;
        if (end - start) & 1 == 1 {
            Some(self.ring.bytes().at(end - 1))
        } else {
            None
        }
    }

    /// Poll the CRC result, fold the trailing odd byte if the feed left one
    /// (protocol sec 3.2), and compare against the little-endian wire CRC at the
    /// covered-span end. A spin miss counts as a fail -- indistinguishable from
    /// a bad frame, and never wedges the wire. Requires a prior
    /// [`Self::crc_feed`] of the same span.
    pub(super) fn crc_verify(&mut self, anchor: u16, footprint: u16) -> bool {
        let covered = footprint as usize - 2;
        let end = anchor as usize + covered;
        let wire = u16::from_le_bytes(self.ring.bytes().array(end));
        let tail = self.crc_tail(anchor, footprint);
        let mut budget = super::super::SPIN_PER_BYTE * covered as u32;
        loop {
            if let Some(v) = self.crc.result() {
                let v = match tail {
                    Some(b) => osc_protocol::crc::update_byte(v, b),
                    None => v,
                };
                return v == wire;
            }
            if budget == 0 {
                return false;
            }
            budget -= 1;
            core::hint::spin_loop();
        }
    }

    /// Feed then verify the covered span against the wire CRC (the full,
    /// non-front-loaded path).
    pub(super) fn crc_ok(&mut self, anchor: u16, footprint: u16) -> bool {
        if (footprint as usize) < 2 {
            return false;
        }
        self.crc_feed(anchor, footprint);
        self.crc_verify(anchor, footprint)
    }

    /// The four header bytes at the anchor (`[0x00][ID][LEN][INST]`).
    pub(super) fn ring_header(&self, anchor: u16) -> [u8; 4] {
        self.ring.bytes().array(anchor as usize)
    }

    /// The INST byte, 3 slots past the anchor (`[0x00][ID][LEN][INST]`).
    pub(super) fn ring_inst(&self, anchor: u16) -> Inst {
        Inst::from_byte(self.ring.bytes().at(anchor as usize + 3))
    }
}
