//! Status-reply TX engine (transport sec 4): stage a frame
//! layout, then trigger - break + two DMA arms, ID..payload then the 2-byte
//! CRC. The wire starts before the CRC is known; the hardware engine chews
//! the covered span in parallel and the value is patched into the CRC arm at
//! the boundary before it (the engine outruns the wire 8:1, F6, and DMA
//! fetches just-in-time, so the patch beats the read).

use core::sync::atomic::{Ordering, compiler_fence};

use crate::traits::bus::{CrcEngine, TxWire};
use osc_protocol::buf::FrameBuf;
use osc_protocol::crc::update_byte as osc_crc_byte;
use osc_protocol::frame::Header;
use osc_protocol::wire::{self, Inst, ResultCode};
use osc_servo_core::traits::{Payload, SendError};

/// Payloads at or below this, and a lone aligned [`WORD_COPY`], are copied
/// into the staging buffer by the CPU; the rest go through the CRC engine's
/// snapshot copy. Kept minimal: the CPU copy costs ~0.3 us/byte of
/// turnaround (bench-measured at 3M).
const SMALL_COPY_MAX: usize = 2;

/// A one-span payload of this length at a 4-aligned address is copied by one
/// word load: PING's reply, and any 4-byte field read alone.
const WORD_COPY: usize = core::mem::size_of::<u32>();

const CRC_LEN: usize = core::mem::size_of::<u16>();

/// The CRC tail's slot in the staging buffer, behind the copy path's payload.
const CRC_AT: usize = Header::SIZE + WORD_COPY;

/// Staging buffer size: header, the copy path's payload and the CRC tail.
pub const REPLY_BUF: usize = CRC_AT + CRC_LEN;

const INST_AT: usize = Header::SIZE - 1;

const _: () = assert!(wire::covered_len(wire::len_for(0)) == Header::SIZE);

const CRC_ARM: Arm = Arm::Buf {
    off: CRC_AT as u16,
    len: CRC_LEN as u16,
};

/// Outcome of an arm-completion event.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TxOut {
    Armed,
    Released,
    /// Released, and the wire passed to the TEL lane (protocol sec 4.4).
    Lent,
}

/// One DMA arm (or CRC feed) as a descriptor -- resolved to a slice only at
/// send time, so the engine never holds self-referential borrows.
#[derive(Copy, Clone)]
enum Arm {
    Buf { off: u16, len: u16 },
    Ext { ptr: *const u8, len: u16 },
}

const NO_ARM: Arm = Arm::Buf { off: 0, len: 0 };

enum State {
    Idle,
    /// `slot_key` is present on collision-tolerant replies: broadcast-ENUM
    /// replies' protocol sec 8.2 job is to collide, so the composite's break-wake kill
    /// skips them, and the key (folded UID CRC) draws the reply's slot
    /// delay -- cycle-identical twin matchers otherwise answer in unison,
    /// and a sub-bit-aligned superposition of near-equal frames reads back
    /// as one clean frame, hiding the loser's subtree from the walk.
    Staged {
        slot_key: Option<u8>,
    },
    Streaming {
        crc_armed: bool,
    },
    /// The TEL lane owns the wire and the CRC engine (protocol sec 4.4) until
    /// [`TxEngine::reclaim`]: nothing here touches either.
    Lent,
}

pub struct TxEngine<W: TxWire> {
    wire: W,
    buf: FrameBuf<REPLY_BUF>,
    /// ID..payload: the first arm.
    body: Arm,
    /// The covered span's even bulk from an even start, fed at trigger.
    feed: Arm,
    state: State,
    /// The covered byte the even-bulk feed leaves un-fed when the fed span is
    /// odd: read and folded into the engine result at patch time
    /// (the pointer targets engine-stable storage: buffer or snapshot).
    tail: Option<*const u8>,
    alert: bool,
    /// The frame in hand passes the wire to the TEL lane at its release.
    lend: bool,
    crc_misses: u32,
}

impl<W: TxWire> TxEngine<W> {
    pub fn new(wire: W) -> Self {
        Self {
            wire,
            buf: FrameBuf::new(),
            body: NO_ARM,
            feed: NO_ARM,
            state: State::Idle,
            tail: None,
            alert: false,
            lend: false,
            crc_misses: 0,
        }
    }

    pub fn busy(&self) -> bool {
        !matches!(self.state, State::Idle)
    }

    /// A frame is staged but not yet triggered -- safe to abort (a fresh
    /// instruction supersedes it). Streaming frames must not be aborted.
    pub fn staged(&self) -> bool {
        matches!(self.state, State::Staged { .. })
    }

    /// The staged reply is exempt from the break-wake kill (protocol sec 8.2 ENUM).
    pub fn collision_tolerant(&self) -> bool {
        self.slot_key().is_some()
    }

    /// A collision-tolerant staged reply's slot-delay key (protocol sec 8.2), else None.
    pub fn slot_key(&self) -> Option<u8> {
        match self.state {
            State::Staged { slot_key } => slot_key,
            _ => None,
        }
    }

    /// Mark the staged reply collision-tolerant with its slot-delay key
    /// (protocol sec 8.2: an ENUM reply's job is to collide with peer matchers, offset
    /// by its slot). No-op unless a frame is staged.
    pub fn mark_collision_tolerant(&mut self, key: u8) {
        if let State::Staged { slot_key } = &mut self.state {
            *slot_key = Some(key);
        }
    }

    /// Arms are on the wire - the servo owns the line until the final TC
    /// (a TEL burst's until its lane comes back).
    pub fn streaming(&self) -> bool {
        matches!(self.state, State::Streaming { .. } | State::Lent)
    }

    /// The TEL lane owns the wire.
    pub fn lent(&self) -> bool {
        matches!(self.state, State::Lent)
    }

    /// Pass the wire to the TEL lane now, or at the release of the frame
    /// in hand: an abort of that frame cancels the pass.
    pub fn lend(&mut self) {
        match self.state {
            State::Idle => self.state = State::Lent,
            State::Lent => {}
            _ => self.lend = true,
        }
    }

    /// Keep the wire at the release of the frame in hand.
    pub fn keep(&mut self) {
        self.lend = false;
    }

    /// Take the wire back from the TEL lane.
    pub fn reclaim(&mut self) {
        if self.lent() {
            self.wire.release();
            self.state = State::Idle;
        }
    }

    /// The wire's last character left the shifter.
    pub fn wire_idle(&self) -> bool {
        self.wire.idle()
    }

    /// Build the frame layout for a status reply; touches no wire state
    /// (enable-when-ready is [`trigger`](Self::trigger), transport sec 4).
    pub fn stage<C: CrcEngine>(
        &mut self,
        crc: &mut C,
        id: u8,
        result: ResultCode,
        alert: bool,
        data: Payload,
    ) -> Result<(), SendError> {
        self.stage_gather(crc, id, result, alert, &[data])
    }

    /// Gathered form of [`stage`](Self::stage): the payload is `spans`
    /// concatenated in order (protocol sec 4.2 profile reads; a plain reply is the
    /// one-span case). A payload the staging buffer does not take is
    /// snapshotted through the CRC engine's stable buffer behind the header -
    /// wire and CRC both stream the one contiguous snapshot, so a scattered
    /// read costs the same single copy as a plain read (transport sec 4).
    #[rustc_align(4)]
    pub fn stage_gather<C: CrcEngine>(
        &mut self,
        crc: &mut C,
        id: u8,
        result: ResultCode,
        alert: bool,
        spans: &[Payload],
    ) -> Result<(), SendError> {
        if self.busy() {
            return Err(SendError::Busy);
        }
        let spans = Payload::raw(spans);
        let total: usize = spans.iter().map(|s| s.len()).sum();
        if total > wire::MAX_PAYLOAD as usize {
            return Err(SendError::Overflow);
        }
        let len = wire::len_for(total as u8);
        // `covered_len(len)` without the round trip through the u8 `LEN`.
        let cov = Header::SIZE + total;
        let b = self.buf.bytes_mut();
        b[0] = wire::ANCHOR_BYTE;
        b[1] = id;
        b[2] = len;
        b[INST_AT] = Inst::status(result, alert).as_byte();
        if !self.copy_small(spans, total) {
            return self.stage_snapshot(crc, spans, alert);
        }
        self.body = Arm::Buf {
            off: 1,
            len: (cov - 1) as u16,
        };
        self.feed = Arm::Buf {
            off: 0,
            len: (cov & !1) as u16,
        };
        // An odd covered span feeds its even bulk and leaves the last byte
        // for the software fold at patch.
        self.tail = (cov & 1 == 1).then(|| self.buf.bytes().as_ptr().wrapping_add(cov - 1));
        self.finish_stage(alert);
        Ok(())
    }

    /// The snapshot half of [`stage_gather`](Self::stage_gather) (transport sec 4):
    /// the payload is copied ONCE into the engine's stable buffer, the header
    /// staged in the reply buffer is written in front of it, and both the
    /// wire arm and the CRC feed stream the snapshot, so the CRC covers the
    /// transmitted bytes (the provider orders the copy ahead of both
    /// consumers). Out of line: inlined, its registers spill on the
    /// short-reply paths.
    #[inline(never)]
    #[rustc_align(4)]
    fn stage_snapshot<C: CrcEngine>(
        &mut self,
        crc: &mut C,
        spans: &[*const [u8]],
        alert: bool,
    ) -> Result<(), SendError> {
        // SAFETY: `stage_gather` checked the total against MAX_PAYLOAD, and
        // each span is readable for its length (`Payload::new`).
        let base = unsafe { crc.snapshot(spans) };
        // SAFETY: the reply buffer is 4-aligned and holds the staged header.
        let hdr = unsafe { self.buf.bytes().as_ptr().cast::<u32>().read() };
        let cov = wire::covered_len(self.buf.bytes()[2]);
        // The feed starts on an even address: below an odd base, on a byte
        // kept 0, which leaves CRC-16/ARC from 0 unchanged as the ALIGN byte
        // does.
        let lead = base.addr() & 1;
        // SAFETY: the header and the byte below an odd base are the caller's
        // in the engine's buffer (trait contract).
        unsafe {
            base.sub(lead).write(0);
            tinyslice::write_le_bytes(base, hdr, Header::SIZE);
        }
        self.body = Arm::Ext {
            ptr: base.wrapping_add(1),
            len: (cov - 1) as u16,
        };
        self.feed = Arm::Ext {
            ptr: base.wrapping_sub(lead),
            len: ((cov + lead) & !1) as u16,
        };
        // The fold byte is read at patch time, not here: the snapshot copy
        // may still be streaming - by the patch boundary it has long
        // completed (transport sec 4).
        self.tail = ((cov + lead) & 1 == 1).then(|| base.cast_const().wrapping_add(cov - 1));
        self.finish_stage(alert);
        Ok(())
    }

    /// Placeholder CRC (what ships if the patch window is missed) and the
    /// staged state.
    #[inline(always)]
    fn finish_stage(&mut self, alert: bool) {
        self.buf.bytes_mut()[CRC_AT..].fill(0);
        self.alert = alert;
        self.lend = false;
        self.state = State::Staged { slot_key: None };
    }

    /// Copy a payload the staging buffer takes and say so: up to
    /// [`SMALL_COPY_MAX`] bytes, or one span of [`WORD_COPY`] at a 4-aligned
    /// address. The kernel preempts the bus, so a field copied in narrower
    /// loads than its width can carry two ticks' bytes.
    #[inline(always)]
    fn copy_small(&mut self, spans: &[*const [u8]], total: usize) -> bool {
        if total <= SMALL_COPY_MAX {
            let pay = self.buf.payload_mut();
            if let ([s], Some(d)) = (spans, pay.first_chunk_mut::<2>()) {
                // A plain reply, branched by length so acks and single bytes
                // skip the loop. Every two-byte field sits at an even
                // address, so an odd pair covers none.
                let p = s.cast::<u8>();
                // SAFETY: each read is inside the span, readable for its
                // length (`Payload::new`); the pair load is at an even
                // address.
                unsafe {
                    match s.len() {
                        0 => {}
                        1 => d[0] = p.read(),
                        _ if p.addr() & 1 == 0 => {
                            tinyslice::put_le_bytes(d, p.cast::<u16>().read_volatile().into());
                        }
                        _ => *d = [p.read(), p.add(1).read()],
                    }
                }
            } else {
                const { assert!(SMALL_COPY_MAX <= WORD_COPY) };
                let mut d = pay.as_mut_ptr();
                for s in spans {
                    // SAFETY: each span is readable for its length
                    // (`Payload::new`), and the spans total at most
                    // SMALL_COPY_MAX bytes, which the payload slot's
                    // WORD_COPY bytes hold.
                    unsafe {
                        tinyslice::copy_nonoverlapping_at_most::<u8, SMALL_COPY_MAX>(
                            s.cast::<u8>(),
                            d,
                            s.len(),
                        );
                        d = d.add(s.len());
                    }
                }
            }
            return true;
        }
        if total == WORD_COPY
            && let [s] = spans
            && s.addr() & 3 == 0
        {
            // SAFETY: four readable bytes at a 4-aligned address; the payload
            // sits 4 into the 4-aligned staging buffer, with room for a word.
            unsafe {
                let v = s.cast::<u32>().read_volatile();
                let d = self.buf.bytes_mut().as_mut_ptr().add(Header::SIZE);
                d.cast::<u32>().write(v);
            }
            return true;
        }
        false
    }

    /// Finalize and start: optional result override (chain reclaim's
    /// predecessor-silent, protocol sec 5) rewrites INST, then break + the body arm
    /// with the CRC feed behind it. The CRC value lands later, at the
    /// boundary before the CRC arm ([`on_arm_complete`]) - the wire starts
    /// before the CRC is known so the engine chews in parallel (transport sec 4).
    pub fn trigger<C: CrcEngine>(&mut self, crc: &mut C, over: Option<ResultCode>) {
        if !matches!(self.state, State::Staged { .. }) {
            debug_assert!(false, "trigger without a staged frame");
            return;
        }
        if let Some(r) = over {
            let inst = Inst::status(r, self.alert).as_byte();
            match self.body {
                // SAFETY: a snapshot body starts one past its frame base in
                // the engine's stable buffer (`stage_gather`).
                Arm::Ext { ptr, .. } => unsafe { ptr.cast_mut().add(INST_AT - 1).write(inst) },
                Arm::Buf { .. } => self.buf.bytes_mut()[INST_AT] = inst,
            }
        }
        // The arms read the frame the CPU wrote.
        compiler_fence(Ordering::Release);
        crc.reset();
        self.wire.start_frame();
        self.wire.send(resolve(&self.buf, self.body));
        crc.feed(resolve(&self.buf, self.feed));
        self.state = State::Streaming { crc_armed: false };
    }

    /// Per-arm DMA TC. After the body arm, patches the computed CRC into the
    /// buffer and streams the CRC arm; after the CRC arm, releases the wire
    /// (caller then applies deferred config).
    pub fn on_arm_complete<C: CrcEngine>(&mut self, crc: &mut C) -> TxOut {
        match self.state {
            State::Streaming { crc_armed: false } => {
                self.patch_crc(crc);
                self.wire.send(resolve(&self.buf, CRC_ARM));
                self.state = State::Streaming { crc_armed: true };
                TxOut::Armed
            }
            State::Streaming { crc_armed: true } => {
                self.wire.release();
                if self.lend {
                    self.lend = false;
                    self.state = State::Lent;
                    return TxOut::Lent;
                }
                self.state = State::Idle;
                TxOut::Released
            }
            // Spurious TC: the wire is already released, don't touch it.
            _ => {
                debug_assert!(false, "arm completion while idle");
                TxOut::Released
            }
        }
    }

    /// Poll the CRC and patch the trailing 2 bytes. Called at the boundary
    /// before the CRC arm: the DMA is physically reading the buffer as we
    /// write here -- by design. The CRC arm is last (>= header's worth of head
    /// start) and the engine runs ~8x wire speed (F6), so the patch wins.
    fn patch_crc<C: CrcEngine>(&mut self, crc: &mut C) {
        // Every feed was armed at least one arm's wire-time ago, so `result()`
        // is Some on the first poll in any healthy exchange; the fixed bound
        // only guards a sick engine (placeholder zeros ship, host retries).
        let mut budget = super::SPIN_PER_BYTE;
        let value = loop {
            if let Some(v) = crc.result() {
                break Some(v);
            }
            if budget == 0 {
                break None;
            }
            budget -= 1;
            core::hint::spin_loop();
        };
        match value {
            Some(v) => {
                // Fold the un-fed trailing covered byte, if the span was odd
                // -- the only software CRC on the servo. SAFETY: the
                // pointer targets the frame buffer or the engine's snapshot,
                // both stable for this exchange; any snapshot copy completed
                // arms ago (transfer ordering).
                let v = match self.tail {
                    Some(b) => osc_crc_byte(v, unsafe { *b }),
                    None => v,
                };
                self.buf.bytes_mut()[CRC_AT..].copy_from_slice(&v.to_le_bytes());
            }
            None => self.crc_misses = self.crc_misses.wrapping_add(1),
        }
    }

    /// Drop anything staged or streaming and release the wire; a lent
    /// wire stays the lane's. True when a pending lend went with it.
    #[must_use]
    pub fn abort(&mut self) -> bool {
        if matches!(self.state, State::Staged { .. } | State::Streaming { .. }) {
            self.wire.release();
            self.state = State::Idle;
            return core::mem::take(&mut self.lend);
        }
        false
    }

    /// CRC-engine patch-window misses (placeholder CRC shipped), monotonic.
    pub fn crc_misses(&self) -> u32 {
        self.crc_misses
    }
}

fn resolve(buf: &FrameBuf<REPLY_BUF>, arm: Arm) -> &[u8] {
    match arm {
        Arm::Buf { off, len } => &buf.bytes()[off as usize..off as usize + len as usize],
        // SAFETY: `Ext` descriptors exist only between `stage` and the final
        // arm completion (or `abort`), and `stage`'s contract requires the
        // referent to outlive the transmission (static control-table storage).
        Arm::Ext { ptr, len } => unsafe { core::slice::from_raw_parts(ptr, len as usize) },
    }
}

#[cfg(test)]
mod tests;
