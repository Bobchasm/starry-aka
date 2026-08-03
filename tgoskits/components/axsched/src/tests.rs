macro_rules! def_test_sched {
    ($name:ident, $scheduler:ty, $task:ty) => {
        mod $name {
            use alloc::sync::Arc;

            use crate::*;

            #[test]
            fn test_sched() {
                const NUM_TASKS: usize = 11;

                let mut scheduler = <$scheduler>::new();
                for i in 0..NUM_TASKS {
                    scheduler.add_task(Arc::new(<$task>::new(i)));
                }

                for i in 0..NUM_TASKS * 10 - 1 {
                    let next = scheduler.pick_next_task().unwrap();
                    assert_eq!(*next.inner(), i % NUM_TASKS);
                    // pass a tick to ensure the order of tasks
                    scheduler.task_tick(&next);
                    scheduler.put_prev_task(next, false);
                }

                let mut n = 0;
                while scheduler.pick_next_task().is_some() {
                    n += 1;
                }
                assert_eq!(n, NUM_TASKS);
            }

            #[test]
            fn bench_yield() {
                const NUM_TASKS: usize = 1_000_000;
                const COUNT: usize = NUM_TASKS * 3;

                let mut scheduler = <$scheduler>::new();
                for i in 0..NUM_TASKS {
                    scheduler.add_task(Arc::new(<$task>::new(i)));
                }

                let t0 = std::time::Instant::now();
                for _ in 0..COUNT {
                    let next = scheduler.pick_next_task().unwrap();
                    scheduler.put_prev_task(next, false);
                }
                let t1 = std::time::Instant::now();
                println!(
                    "  {}: task yield speed: {:?}/task",
                    stringify!($scheduler),
                    (t1 - t0) / (COUNT as u32)
                );
            }

            #[test]
            fn bench_remove() {
                const NUM_TASKS: usize = 10_000;

                let mut scheduler = <$scheduler>::new();
                let mut tasks = Vec::new();
                for i in 0..NUM_TASKS {
                    let t = Arc::new(<$task>::new(i));
                    tasks.push(t.clone());
                    scheduler.add_task(t);
                }

                let t0 = std::time::Instant::now();
                for i in (0..NUM_TASKS).rev() {
                    let t = scheduler.remove_task(&tasks[i]).unwrap();
                    assert_eq!(*t.inner(), i);
                }
                let t1 = std::time::Instant::now();
                println!(
                    "  {}: task remove speed: {:?}/task",
                    stringify!($scheduler),
                    (t1 - t0) / (NUM_TASKS as u32)
                );
            }
        }
    };
}

def_test_sched!(fifo, FifoScheduler::<usize>, FifoTask::<usize>);
def_test_sched!(rr, RRScheduler::<usize, 5>, RRTask::<usize, 5>);
def_test_sched!(cfs, CFScheduler::<usize>, CFSTask::<usize>);

mod rr_priority {
    use alloc::sync::Arc;

    use crate::{BaseScheduler, RRScheduler, RRTask};

    #[test]
    fn higher_priority_runs_first_and_equal_priority_is_fifo() {
        let mut scheduler = RRScheduler::<usize, 5>::new();
        let normal = Arc::new(RRTask::new(0));
        let high_first = Arc::new(RRTask::new(1));
        let high_second = Arc::new(RRTask::new(2));
        assert!(high_first.set_priority(50));
        assert!(high_second.set_priority(50));

        scheduler.add_task(normal);
        scheduler.add_task(high_first);
        scheduler.add_task(high_second);

        assert_eq!(*scheduler.pick_next_task().unwrap().inner(), 1);
        assert_eq!(*scheduler.pick_next_task().unwrap().inner(), 2);
        assert_eq!(*scheduler.pick_next_task().unwrap().inner(), 0);
    }

    #[test]
    fn changing_ready_task_priority_requeues_it() {
        let mut scheduler = RRScheduler::<usize, 5>::new();
        let first = Arc::new(RRTask::new(0));
        let promoted = Arc::new(RRTask::new(1));
        scheduler.add_task(first);
        scheduler.add_task(promoted.clone());

        assert!(scheduler.set_priority(&promoted, 80));
        assert_eq!(*scheduler.pick_next_task().unwrap().inner(), 1);
        assert_eq!(*scheduler.pick_next_task().unwrap().inner(), 0);
    }

    #[test]
    fn higher_priority_ready_task_requests_preemption() {
        let mut scheduler = RRScheduler::<usize, 5>::new();
        let current = Arc::new(RRTask::new(0));
        let high = Arc::new(RRTask::new(1));
        assert!(high.set_priority(20));
        scheduler.add_task(high);

        assert!(scheduler.should_preempt(&current));
        assert!(scheduler.task_tick(&current));
    }

    #[test]
    fn lowering_current_priority_requests_preemption() {
        let mut scheduler = RRScheduler::<usize, 5>::new();
        let current = Arc::new(RRTask::new(0));
        let waiting = Arc::new(RRTask::new(1));
        assert!(current.set_priority(80));
        assert!(waiting.set_priority(50));
        scheduler.add_task(waiting);

        assert!(!scheduler.should_preempt(&current));
        assert!(scheduler.set_priority(&current, 20));
        assert!(scheduler.should_preempt(&current));
    }

    #[test]
    fn lowering_ready_task_priority_removes_empty_old_queue() {
        let mut scheduler = RRScheduler::<usize, 5>::new();
        let current = Arc::new(RRTask::new(0));
        let lowered = Arc::new(RRTask::new(1));
        assert!(current.set_priority(50));
        assert!(lowered.set_priority(80));
        scheduler.add_task(lowered.clone());

        assert!(scheduler.set_priority(&lowered, 20));
        assert!(!scheduler.task_tick(&current));
    }

    #[test]
    fn rejects_out_of_range_priority() {
        let task = RRTask::<usize, 5>::new(0);
        assert!(!task.set_priority(-1));
        assert!(!task.set_priority(100));
        assert_eq!(task.priority(), 0);
    }
}
