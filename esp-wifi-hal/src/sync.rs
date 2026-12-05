use core::{
    cell::UnsafeCell,
    task::{Context, Poll, Waker},
};

use critical_section::CriticalSection;
use embassy_sync::waitqueue::WakerRegistration;

use crate::ll::ChannelAccessError;

struct TxResultSignalState {
    state: Option<Result<(), ChannelAccessError>>,
    waker: WakerRegistration,
}
impl TxResultSignalState {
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
/// A primitive for signaling the status of a TX slot.
pub struct HardwareTxResultSignal {
    inner: critical_section::Mutex<UnsafeCell<TxResultSignalState>>,
}
impl HardwareTxResultSignal {
    /// Create a new state signal.
    pub const fn new() -> Self {
        Self {
            inner: critical_section::Mutex::new(UnsafeCell::new(TxResultSignalState::new())),
        }
    }
    /// Access the inenr state.
    ///
    /// # Safety
    /// This must not be called in a reentrant way.
    unsafe fn access_inner<T>(
        &self,
        cs: CriticalSection<'_>,
        f: impl FnOnce(&mut TxResultSignalState) -> T,
    ) -> T {
        f(unsafe { self.inner.borrow(cs).get().as_mut_unchecked() })
    }
    /// Reset the slot state signal.
    pub fn reset(&self, cs: CriticalSection<'_>) {
        unsafe { self.access_inner(cs, TxResultSignalState::reset) }
    }
    #[inline]
    /// Signal a slot state.
    pub fn signal(&self, cs: CriticalSection<'_>, slot_status: Result<(), ChannelAccessError>) {
        unsafe {
            self.access_inner(cs, |ref_mut| ref_mut.signal(slot_status));
        }
    }

    /// Poll the signals state.
    pub fn poll(
        &self,
        cs: CriticalSection<'_>,
        cx: &mut Context<'_>,
    ) -> Poll<Result<(), ChannelAccessError>> {
        unsafe { self.access_inner(cs, |ref_mut| ref_mut.poll(cx)) }
    }
    pub fn register_waker(&self, cs: CriticalSection<'_>, w: &Waker) {
        unsafe { self.access_inner(cs, |ref_mut| ref_mut.register_waker(w)) }
    }
}

struct SignalQueueState {
    queued_signals: usize,
    waker: WakerRegistration,
}
impl SignalQueueState {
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
/// A synchronization primitive, which allows queueing a number signals, to be awaited.
pub struct SignalQueue {
    inner: critical_section::Mutex<UnsafeCell<SignalQueueState>>,
}
impl SignalQueue {
    /// Create a new signal queue.
    pub const fn new() -> Self {
        Self {
            inner: critical_section::Mutex::new(UnsafeCell::new(SignalQueueState::new())),
        }
    }
    /// Access the inenr state.
    ///
    /// # Safety
    /// This must not be called in a reentrant way.
    unsafe fn access_inner<T>(
        &self,
        cs: CriticalSection<'_>,
        f: impl FnOnce(&mut SignalQueueState) -> T,
    ) -> T {
        f(unsafe { self.inner.borrow(cs).get().as_mut_unchecked() })
    }
    /// Increments the queue signals by one.
    pub fn put(&self, cs: CriticalSection<'_>) {
        unsafe { self.access_inner(cs, SignalQueueState::put) }
    }
    /// Reset the amount of signals in the queue back to zero.
    pub fn reset(&self, cs: CriticalSection<'_>) {
        unsafe { self.access_inner(cs, SignalQueueState::reset) }
    }
    /// Try to take one signal from the queue.
    pub fn try_take(&self, cs: CriticalSection<'_>) -> Option<()> {
        unsafe { self.access_inner(cs, |ref_mut| ref_mut.try_take()) }
    }
    /// Register a waker.
    pub fn register_waker(&self, cs: CriticalSection<'_>, w: &Waker) {
        unsafe { self.access_inner(cs, |ref_mut| ref_mut.register_waker(w)) }
    }
}
