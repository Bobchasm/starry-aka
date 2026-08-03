use alloc::{collections::BTreeMap, sync::Arc};
use core::{
    ops::Deref,
    sync::atomic::{AtomicIsize, Ordering},
};

use ax_linked_list_r4l::{GetLinks, Links, List};

use crate::BaseScheduler;

/// A task wrapper for the [`RRScheduler`].
///
/// It add a time slice counter to use in round-robin scheduling.
pub struct RRTask<T, const MAX_TIME_SLICE: usize> {
    inner: T,
    priority: AtomicIsize,
    queued_priority: AtomicIsize,
    time_slice: AtomicIsize,
    links: Links<Self>,
}

impl<T, const S: usize> RRTask<T, S> {
    /// Creates a new [`RRTask`] from the inner task struct.
    pub const fn new(inner: T) -> Self {
        Self {
            inner,
            priority: AtomicIsize::new(0),
            queued_priority: AtomicIsize::new(0),
            time_slice: AtomicIsize::new(S as isize),
            links: Links::new(),
        }
    }

    /// Returns the task priority. Larger values are scheduled first.
    pub fn priority(&self) -> isize {
        self.priority.load(Ordering::Acquire)
    }

    /// Sets the task priority in the supported range `0..=99`.
    pub fn set_priority(&self, priority: isize) -> bool {
        if !(0..=99).contains(&priority) {
            return false;
        }
        self.priority.store(priority, Ordering::Release);
        true
    }

    fn queued_priority(&self) -> isize {
        self.queued_priority.load(Ordering::Acquire)
    }

    fn set_queued_priority(&self, priority: isize) {
        self.queued_priority.store(priority, Ordering::Release);
    }

    fn time_slice(&self) -> isize {
        self.time_slice.load(Ordering::Acquire)
    }

    fn reset_time_slice(&self) {
        self.time_slice.store(S as isize, Ordering::Release);
    }

    /// Returns a reference to the inner task struct.
    pub const fn inner(&self) -> &T {
        &self.inner
    }
}

impl<T, const MAX_TIME_SLICE: usize> GetLinks for RRTask<T, MAX_TIME_SLICE> {
    type EntryType = Self;

    fn get_links(data: &Self::EntryType) -> &Links<Self::EntryType> {
        &data.links
    }
}

impl<T, const S: usize> Deref for RRTask<T, S> {
    type Target = T;
    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.inner
    }
}

/// A priority-aware [Round-Robin] (RR) preemptive scheduler.
///
/// It's very similar to the [`FifoScheduler`], but every task has a time slice
/// counter that is decremented each time a timer tick occurs. When the current
/// task's time slice counter reaches zero, the task is preempted and needs to
/// be rescheduled.
///
/// It keeps one linked-list ready queue per priority. Tasks at a higher
/// priority always run first, while tasks at the same priority use RR order.
///
/// [Round-Robin]: https://en.wikipedia.org/wiki/Round-robin_scheduling
/// [`FifoScheduler`]: crate::FifoScheduler
pub struct RRScheduler<T, const MAX_TIME_SLICE: usize> {
    ready_queues: BTreeMap<isize, List<Arc<RRTask<T, MAX_TIME_SLICE>>>>,
}

impl<T, const S: usize> RRScheduler<T, S> {
    /// Creates a new empty [`RRScheduler`].
    pub const fn new() -> Self {
        Self {
            ready_queues: BTreeMap::new(),
        }
    }

    fn push_back(&mut self, task: Arc<RRTask<T, S>>) {
        let priority = task.priority();
        task.set_queued_priority(priority);
        self.ready_queues
            .entry(priority)
            .or_default()
            .push_back(task);
    }

    fn push_front(&mut self, task: Arc<RRTask<T, S>>) {
        let priority = task.priority();
        task.set_queued_priority(priority);
        self.ready_queues
            .entry(priority)
            .or_default()
            .push_front(task);
    }

    fn remove_from_ready_queues(&mut self, task: &Arc<RRTask<T, S>>) -> Option<Arc<RRTask<T, S>>> {
        let target = Arc::as_ptr(task);
        let priority = task.queued_priority();
        let removed = {
            let queue = self.ready_queues.get_mut(&priority)?;
            let mut cursor = queue.cursor_front_mut();
            let mut removed = None;
            while let Some(current) = cursor.current() {
                if core::ptr::eq(current, target) {
                    removed = cursor.remove_current();
                    break;
                }
                cursor.move_next();
            }
            removed
        };
        let queue_is_empty = self.ready_queues.get(&priority).is_some_and(List::is_empty);
        if queue_is_empty {
            self.ready_queues.remove(&priority);
        }
        removed
    }

    /// get the name of scheduler
    pub fn scheduler_name() -> &'static str {
        "Priority round-robin"
    }
}

impl<T, const S: usize> BaseScheduler for RRScheduler<T, S> {
    type SchedItem = Arc<RRTask<T, S>>;

    fn init(&mut self) {}

    fn add_task(&mut self, task: Self::SchedItem) {
        self.push_back(task);
    }

    fn remove_task(&mut self, task: &Self::SchedItem) -> Option<Self::SchedItem> {
        let priority = task.queued_priority();
        let removed = self
            .ready_queues
            .get_mut(&priority)
            .and_then(|queue| unsafe { queue.remove(task) });
        let queue_is_empty = self.ready_queues.get(&priority).is_some_and(List::is_empty);
        if queue_is_empty {
            self.ready_queues.remove(&priority);
        }
        removed
    }

    fn pick_next_task(&mut self) -> Option<Self::SchedItem> {
        loop {
            let priority = *self.ready_queues.last_key_value()?.0;
            let task = self
                .ready_queues
                .get_mut(&priority)
                .and_then(List::pop_front);
            let queue_is_empty = self.ready_queues.get(&priority).is_some_and(List::is_empty);
            if queue_is_empty {
                self.ready_queues.remove(&priority);
            }

            let task = match task {
                Some(task) => task,
                None => continue,
            };
            if task.priority() == priority {
                return Some(task);
            }

            // A remote priority update can race with queue selection. Repair
            // the stale placement lazily without touching intrusive links
            // owned by another run queue.
            self.push_back(task);
        }
    }

    fn put_prev_task(&mut self, prev: Self::SchedItem, preempt: bool) {
        if prev.time_slice() > 0 && preempt {
            self.push_front(prev)
        } else {
            prev.reset_time_slice();
            self.push_back(prev)
        }
    }

    fn task_tick(&mut self, current: &Self::SchedItem) -> bool {
        if self.should_preempt(current) {
            return true;
        }
        let old_slice = current.time_slice.fetch_sub(1, Ordering::Release);
        old_slice <= 1
    }

    fn should_preempt(&self, current: &Self::SchedItem) -> bool {
        self.ready_queues
            .last_key_value()
            .is_some_and(|(priority, _)| *priority > current.priority())
    }

    fn set_priority(&mut self, task: &Self::SchedItem, priority: isize) -> bool {
        if !(0..=99).contains(&priority) {
            return false;
        }

        let queued_task = self.remove_from_ready_queues(task);
        task.set_priority(priority);
        if let Some(task) = queued_task {
            self.push_back(task);
        }
        true
    }
}

impl<T, const S: usize> Default for RRScheduler<T, S> {
    fn default() -> Self {
        Self::new()
    }
}
