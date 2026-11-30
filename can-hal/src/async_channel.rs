use core::future::Future;

use crate::confirm::{Event, ReceiveEvents};
use crate::error::CanError;
use crate::frame::{CanFdFrame, CanFrame, Frame, Timestamped};

/// Async transmit of classic CAN frames.
pub trait AsyncTransmit {
    type Error: CanError;

    /// Asynchronously send a classic CAN frame.
    fn transmit(
        &mut self,
        frame: &CanFrame,
    ) -> impl Future<Output = Result<(), Self::Error>> + Send;
}

/// Async receive of classic CAN frames.
pub trait AsyncReceive {
    type Error: CanError;
    /// The timestamp type used by this backend.
    type Timestamp: Clone + Send;

    /// Asynchronously receive a classic CAN frame.
    fn receive(
        &mut self,
    ) -> impl Future<Output = Result<Timestamped<CanFrame, Self::Timestamp>, Self::Error>> + Send;
}

/// Async transmit of CAN FD frames.
pub trait AsyncTransmitFd {
    type Error: CanError;

    /// Asynchronously send a CAN FD frame.
    fn transmit_fd(
        &mut self,
        frame: &CanFdFrame,
    ) -> impl Future<Output = Result<(), Self::Error>> + Send;
}

/// Async receive of any frame (classic or FD).
pub trait AsyncReceiveFd {
    type Error: CanError;
    /// The timestamp type used by this backend.
    type Timestamp: Clone + Send;

    /// Asynchronously receive any frame.
    fn receive_fd(
        &mut self,
    ) -> impl Future<Output = Result<Timestamped<Frame, Self::Timestamp>, Self::Error>> + Send;
}

/// Async receive of a channel's [`Event`]s: frames of type `F`, its transmissions' outcomes and
/// its bus state, in the order they happened (see [`ReceiveEvents`]).
///
/// The wait is separate from taking the event: [`wait_event`](Self::wait_event) returns once an
/// event is ready and leaves it for [`ReceiveEvents::try_receive_event`]. So a reader that waits
/// on several sources at once, in a `select`, loses nothing when another source wins, and a
/// wrapper that takes the events itself can wait on the channel it wraps.
/// [`next_event`](Self::next_event) does both, for a reader that only wants the next event.
pub trait AsyncReceiveEvents<F>: ReceiveEvents<F> {
    /// Waits until an event is ready for [`ReceiveEvents::try_receive_event`], and leaves it
    /// there.
    ///
    /// Cancel-safe: dropping the future before it completes loses no event. An event that
    /// arrives between the check and the wait must end the wait.
    fn wait_event(&mut self) -> impl Future<Output = Result<(), Self::Error>> + Send;

    /// Waits for the next event and takes it.
    ///
    /// Cancel-safe, as [`wait_event`](Self::wait_event) is: the event is taken only once it
    /// is ready, without waiting again.
    fn next_event(
        &mut self,
    ) -> impl Future<Output = Result<Event<F, Self::Timestamp>, Self::Error>> + Send
    where
        Self: Send,
        F: Send,
        Self::Timestamp: Send,
        Self::Error: Send,
    {
        async move {
            loop {
                self.wait_event().await?;
                // A wait may end with nothing to take: a change that turned out to be no event.
                if let Some(event) = self.try_receive_event()? {
                    return Ok(event);
                }
            }
        }
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use crate::bus::BusState;
    use crate::frame::CanFrame;
    use core::future::poll_fn;
    use core::pin::pin;
    use core::task::{Context, Poll, Waker};
    use std::collections::VecDeque;
    use std::fmt;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::{Arc, Mutex};
    use std::task::Wake;

    #[derive(Debug)]
    struct MockError;

    impl fmt::Display for MockError {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("mock error")
        }
    }

    impl std::error::Error for MockError {}

    /// What an interrupt handler and a channel share: the queue, in which `None` is a change that
    /// turns out to be no event, and the waker of the task waiting on it.
    #[derive(Default)]
    struct Shared {
        queue: VecDeque<Option<Event<CanFrame, u32>>>,
        waker: Option<Waker>,
    }

    impl Shared {
        /// As an interrupt handler would: queues `item` and wakes the waiting task.
        fn push(shared: &Mutex<Self>, item: Option<Event<CanFrame, u32>>) {
            let mut shared = shared.lock().unwrap();
            shared.queue.push_back(item);
            if let Some(waker) = shared.waker.take() {
                waker.wake();
            }
        }
    }

    struct MockChannel(Arc<Mutex<Shared>>);

    impl ReceiveEvents<CanFrame> for MockChannel {
        type Error = MockError;
        type Timestamp = u32;

        fn receive_event(&mut self) -> Result<Event<CanFrame, u32>, MockError> {
            unimplemented!("not used here")
        }

        fn try_receive_event(&mut self) -> Result<Option<Event<CanFrame, u32>>, MockError> {
            Ok(self.0.lock().unwrap().queue.pop_front().flatten())
        }

        fn receive_event_timeout(
            &mut self,
            _timeout: core::time::Duration,
        ) -> Result<Option<Event<CanFrame, u32>>, MockError> {
            unimplemented!("not used here")
        }
    }

    impl AsyncReceiveEvents<CanFrame> for MockChannel {
        fn wait_event(&mut self) -> impl Future<Output = Result<(), MockError>> + Send {
            poll_fn(|cx| {
                // The check and the waker's registration under one lock, so that an event
                // queued between them still wakes the task.
                let mut shared = self.0.lock().unwrap();
                if shared.queue.is_empty() {
                    shared.waker = Some(cx.waker().clone());
                    Poll::Pending
                } else {
                    Poll::Ready(Ok(()))
                }
            })
        }
    }

    /// Counts its wakes.
    #[derive(Default)]
    struct Wakes(AtomicUsize);

    impl Wake for Wakes {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::SeqCst);
        }
    }

    fn channel() -> (MockChannel, Arc<Mutex<Shared>>, Arc<Wakes>, Waker) {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let wakes = Arc::new(Wakes::default());
        let waker = Waker::from(wakes.clone());
        (MockChannel(shared.clone()), shared, wakes, waker)
    }

    const fn passive() -> Option<Event<CanFrame, u32>> {
        Some(Event::BusStateChanged(BusState::ErrorPassive))
    }

    const fn is_passive(event: Option<&Event<CanFrame, u32>>) -> bool {
        matches!(event, Some(Event::BusStateChanged(BusState::ErrorPassive)))
    }

    #[test]
    fn wait_event_ends_when_an_event_arrives_and_leaves_it() {
        let (mut channel, shared, wakes, waker) = channel();
        let mut cx = Context::from_waker(&waker);
        {
            let mut wait = pin!(channel.wait_event());
            assert!(wait.as_mut().poll(&mut cx).is_pending());
            Shared::push(&shared, passive());
            assert_eq!(wakes.0.load(Ordering::SeqCst), 1);
            assert!(matches!(wait.as_mut().poll(&mut cx), Poll::Ready(Ok(()))));
        }
        assert!(is_passive(channel.try_receive_event().unwrap().as_ref()));
        assert!(channel.try_receive_event().unwrap().is_none());
    }

    #[test]
    fn a_dropped_wait_loses_no_event() {
        let (mut channel, shared, _wakes, waker) = channel();
        let mut cx = Context::from_waker(&waker);
        {
            let mut wait = pin!(channel.wait_event());
            assert!(wait.as_mut().poll(&mut cx).is_pending());
        }
        Shared::push(&shared, passive());
        let mut receive = pin!(channel.next_event());
        let Poll::Ready(Ok(event)) = receive.as_mut().poll(&mut cx) else {
            panic!("the event is there to take");
        };
        assert!(is_passive(Some(&event)));
    }

    #[test]
    fn next_event_waits_again_after_a_change_that_is_no_event() {
        let (mut channel, shared, wakes, waker) = channel();
        let mut cx = Context::from_waker(&waker);
        let mut receive = pin!(channel.next_event());
        assert!(receive.as_mut().poll(&mut cx).is_pending());
        Shared::push(&shared, None);
        assert!(receive.as_mut().poll(&mut cx).is_pending());
        Shared::push(&shared, passive());
        assert_eq!(wakes.0.load(Ordering::SeqCst), 2);
        let Poll::Ready(Ok(event)) = receive.as_mut().poll(&mut cx) else {
            panic!("the event is taken");
        };
        assert!(is_passive(Some(&event)));
    }
}
