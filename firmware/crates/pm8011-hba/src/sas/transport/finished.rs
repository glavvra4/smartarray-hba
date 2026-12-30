//! The results that wait for the engine.

use core::mem;

use crate::identity::{MAX_DEPTH, MAX_QUEUE_PAIRS};
use crate::transport::Finished;

/// The most results that wait for the host: one for each command it may have unfinished.
const FINISHED_COUNT: usize = MAX_QUEUE_PAIRS as usize * MAX_DEPTH as usize;

/// An entry of [`FinishedQueue`] whose empty state is all zero bytes, so [`super::SasMemory`] lives in `.bss`.
#[derive(Clone, Copy)]
#[repr(u8)]
enum FinishedSlot {
    Empty = 0,
    Ready(Finished) = 1,
}

impl FinishedSlot {
    fn take(&mut self) -> Option<Finished> {
        match mem::replace(self, Self::Empty) {
            Self::Empty => None,
            Self::Ready(finished) => Some(finished),
        }
    }
}

/// The results that the engine has not taken yet, in the order they came.
pub(super) struct FinishedQueue {
    items: [FinishedSlot; FINISHED_COUNT],
    head: usize,
    length: usize,
}

impl FinishedQueue {
    pub(super) const fn new() -> Self {
        Self { items: [FinishedSlot::Empty; FINISHED_COUNT], head: 0, length: 0 }
    }

    /// Adds a result. Only a host that breaks the rule of the rings (8) can fill the queue; it loses the result.
    pub(super) fn push(&mut self, finished: Finished) {
        if self.length < FINISHED_COUNT {
            self.items[(self.head + self.length) % FINISHED_COUNT] = FinishedSlot::Ready(finished);
            self.length += 1;
        }
    }

    pub(super) fn pop(&mut self) -> Option<Finished> {
        let finished = self.items[self.head].take()?;
        self.head = (self.head + 1) % FINISHED_COUNT;
        self.length -= 1;
        Some(finished)
    }

    pub(super) fn clear(&mut self) {
        while self.pop().is_some() {}
    }
}
