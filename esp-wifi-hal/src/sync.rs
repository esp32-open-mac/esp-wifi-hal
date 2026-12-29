use core::task::{Context, Poll, Waker};

use embassy_sync::waitqueue::WakerRegistration;

use crate::ll::ChannelAccessError;

/// A primitive for signaling the status of a TX slot.
pub struct TxResultSignal {
    state: Option<Result<(), ChannelAccessError>>,
    waker: WakerRegistration,
}
impl TxResultSignal {
    /// Create a new state signal.
    pub const fn new() -> Self {
        Self {
            state: None,
            waker: WakerRegistration::new(),
        }
    }
    /// Reset the slot state signal.
    pub fn reset(&mut self) {
        self.state = None;
    }
    #[inline]
    /// Signal a TX result.
    pub fn signal(&mut self, tx_result: Result<(), ChannelAccessError>) {
        self.state = Some(tx_result);
        self.waker.wake();
    }
    /// Poll the signals state.
    pub fn poll(&mut self, cx: &mut Context<'_>) -> Poll<Result<(), ChannelAccessError>> {
        if let Some(tx_result) = self.state {
            self.reset();
            Poll::Ready(tx_result)
        } else {
            self.waker.register(cx.waker());
            Poll::Pending
        }
    }
    /// Register a waker.
    pub fn register_waker(&mut self, w: &Waker) {
        self.waker.register(w);
    }
}

/// A synchronization primitive, which allows queueing a number signals, to be awaited.
pub struct SignalQueue {
    queued_signals: usize,
    waker: WakerRegistration,
}
impl SignalQueue {
    /// Create a new signal queue.
    pub const fn new() -> Self {
        Self {
            queued_signals: 0,
            waker: WakerRegistration::new(),
        }
    }
    /// Increments the queue signals by one.
    pub fn put(&mut self) {
        // If there were already some signals queued up, there's no need to wake the task again.
        self.waker.wake();
        self.queued_signals += 1;
    }
    /// Reset the amount of signals in the queue back to zero.
    pub fn reset(&mut self) {
        self.queued_signals = 0;
    }
    pub fn try_take(&mut self) -> Option<()> {
        if self.queued_signals == 0 {
            None
        } else {
            self.queued_signals -= 1;
            Some(())
        }
    }
    /// Register a waker.
    pub fn register_waker(&mut self, w: &Waker) {
        self.waker.register(w);
    }
}

/// Global synchronization state.
pub struct SyncState {
    /// [SignalQueue] for rx events.
    pub rx_signal_queue: SignalQueue,
    /// One signal for each queue.
    pub tx_result_signals: [TxResultSignal; 5],
}
impl SyncState {
    /// Create a new [SyncState].
    pub const fn new() -> Self {
        Self {
            rx_signal_queue: SignalQueue::new(),
            tx_result_signals: [const { TxResultSignal::new() }; 5],
        }
    }
}
