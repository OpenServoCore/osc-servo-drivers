//! Short copies of a run-time count (kernel sec 8.4).

/// Copies the first `min(n, MAX)` elements from `src` to `dst`, with no loop
/// and no call. A copy of a run-time length is otherwise a `memcpy` call at
/// any opt level. Each element is one load and one store of its own width,
/// in address order, so a field is never split across two loads. `MAX` is at
/// most 4.
///
/// # Safety
///
/// `src` is valid for reads and `dst` for writes of `min(n, MAX)` elements,
/// both are aligned for `T`, and the two regions do not overlap.
#[inline(always)]
pub(crate) unsafe fn copy_nonoverlapping_at_most<T: Copy, const MAX: usize>(
    src: *const T,
    dst: *mut T,
    n: usize,
) {
    const { assert!(MAX <= 4, "the cap is at most 4 elements") };
    // Written out: a loop with the constant bound `MAX` stays a loop.
    // SAFETY: the caller's contract, for each element below `min(n, MAX)`.
    unsafe {
        use core::ptr::{read_volatile, write_volatile};
        if MAX == 0 || n == 0 {
            return;
        }
        write_volatile(dst, read_volatile(src));
        if MAX == 1 || n == 1 {
            return;
        }
        write_volatile(dst.add(1), read_volatile(src.add(1)));
        if MAX == 2 || n == 2 {
            return;
        }
        write_volatile(dst.add(2), read_volatile(src.add(2)));
        if MAX == 3 || n == 3 {
            return;
        }
        write_volatile(dst.add(3), read_volatile(src.add(3)));
    }
}
