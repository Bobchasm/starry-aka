use ax_errno::{AxError, AxResult};
use ax_hal::time::TimeValue;
use ax_kernel_guard::NoPreempt;
use ax_task::{
    AxCpuMask, current,
    future::{block_on, interruptible, sleep},
};
use bytemuck::AnyBitPattern;
use linux_raw_sys::general::{
    __kernel_clockid_t, CLOCK_MONOTONIC, CLOCK_REALTIME, PRIO_PGRP, PRIO_PROCESS, PRIO_USER,
    SCHED_NORMAL, SCHED_RR, TIMER_ABSTIME, timespec,
};
use starry_vm::{VmMutPtr, VmPtr, vm_load, vm_write_slice};

use crate::{
    task::{AsThread, SchedState, Thread, get_process_data, get_process_group, get_task},
    time::TimeValueLike,
};

const RT_PRIORITY_MIN: i32 = 1;
const RT_PRIORITY_MAX: i32 = 99;

#[repr(C)]
#[derive(Clone, Copy, Debug, AnyBitPattern)]
pub struct SchedParam {
    sched_priority: i32,
}

pub fn sys_sched_yield() -> AxResult<isize> {
    ax_task::yield_now();
    Ok(0)
}

fn sleep_impl(clock: impl Fn() -> TimeValue, dur: TimeValue) -> TimeValue {
    debug!("sleep_impl <= {dur:?}");

    let start = clock();

    // TODO: currently ignoring concrete clock type
    // We detect EINTR manually if the slept time is not enough.
    let _ = block_on(interruptible(sleep(dur)));

    clock() - start
}

/// Sleep some nanoseconds
pub fn sys_nanosleep(req: *const timespec, rem: *mut timespec) -> AxResult<isize> {
    // FIXME: AnyBitPattern
    let req = unsafe { req.vm_read_uninit()?.assume_init() }.try_into_time_value()?;
    debug!("sys_nanosleep <= req: {req:?}");

    let actual = sleep_impl(ax_hal::time::monotonic_time, req);

    if let Some(diff) = req.checked_sub(actual) {
        debug!("sys_nanosleep => rem: {diff:?}");
        if let Some(rem) = rem.nullable() {
            rem.vm_write(timespec::from_time_value(diff))?;
        }
        Err(AxError::Interrupted)
    } else {
        Ok(0)
    }
}

pub fn sys_clock_nanosleep(
    clock_id: __kernel_clockid_t,
    flags: u32,
    req: *const timespec,
    rem: *mut timespec,
) -> AxResult<isize> {
    let clock = match clock_id as u32 {
        CLOCK_REALTIME => ax_hal::time::wall_time,
        CLOCK_MONOTONIC => ax_hal::time::monotonic_time,
        _ => {
            warn!("Unsupported clock_id: {clock_id}");
            return Err(AxError::InvalidInput);
        }
    };

    let req = unsafe { req.vm_read_uninit()?.assume_init() }.try_into_time_value()?;
    debug!("sys_clock_nanosleep <= clock_id: {clock_id}, flags: {flags}, req: {req:?}");

    let dur = if flags & TIMER_ABSTIME != 0 {
        req.saturating_sub(clock())
    } else {
        req
    };

    let actual = sleep_impl(clock, dur);

    if let Some(diff) = dur.checked_sub(actual) {
        debug!("sys_clock_nanosleep => rem: {diff:?}");
        if let Some(rem) = rem.nullable() {
            rem.vm_write(timespec::from_time_value(diff))?;
        }
        Err(AxError::Interrupted)
    } else {
        Ok(0)
    }
}

pub fn sys_sched_getaffinity(pid: i32, cpusetsize: usize, user_mask: *mut u8) -> AxResult<isize> {
    if cpusetsize * 8 < ax_hal::cpu_num() {
        return Err(AxError::InvalidInput);
    }

    let task = get_task_by_sched_pid(pid)?;
    let mask = task.cpumask();
    let mask_bytes = mask.as_bytes();

    vm_write_slice(user_mask, mask_bytes)?;

    Ok(mask_bytes.len() as _)
}

pub fn sys_sched_setaffinity(pid: i32, cpusetsize: usize, user_mask: *const u8) -> AxResult<isize> {
    let size = cpusetsize.min(ax_hal::cpu_num().div_ceil(8));
    let user_mask = vm_load(user_mask, size)?;
    let mut cpu_mask = AxCpuMask::new();

    for i in 0..(size * 8).min(ax_hal::cpu_num()) {
        if user_mask[i / 8] & (1 << (i % 8)) != 0 {
            cpu_mask.set(i, true);
        }
    }

    if cpu_mask.is_empty() {
        return Err(AxError::InvalidInput);
    }

    let task = get_task_by_sched_pid(pid)?;
    if task.id() == current().id() {
        ax_task::set_current_affinity(cpu_mask);
    } else {
        task.set_cpumask(cpu_mask);
        task.interrupt();
    }

    Ok(0)
}

fn get_task_by_sched_pid(pid: i32) -> AxResult<ax_task::AxTaskRef> {
    if pid < 0 {
        return Err(AxError::InvalidInput);
    }
    get_task(pid as _)
}

fn get_sched_thread(pid: i32) -> AxResult<ax_task::AxTaskRef> {
    let task = get_task_by_sched_pid(pid)?;
    task.try_as_thread().ok_or(AxError::OperationNotPermitted)?;
    Ok(task)
}

fn validate_sched_state(policy: i32, priority: i32) -> AxResult<SchedState> {
    match policy as u32 {
        SCHED_NORMAL if priority == 0 => Ok(SchedState { policy, priority }),
        SCHED_RR if (RT_PRIORITY_MIN..=RT_PRIORITY_MAX).contains(&priority) => {
            Ok(SchedState { policy, priority })
        }
        _ => Err(AxError::InvalidInput),
    }
}

fn check_sched_permission(target: &Thread, state: SchedState) -> AxResult {
    let caller = current();
    let caller = caller
        .try_as_thread()
        .ok_or(AxError::OperationNotPermitted)?;
    let caller_cred = caller.cred();
    let target_cred = target.cred();

    if caller_cred.euid != 0
        && caller_cred.euid != target_cred.euid
        && caller_cred.uid != target_cred.uid
    {
        return Err(AxError::OperationNotPermitted);
    }

    if state.policy as u32 == SCHED_RR && !caller_cred.has_cap_sys_nice() {
        return Err(AxError::OperationNotPermitted);
    }

    Ok(())
}

pub fn sys_sched_getscheduler(pid: i32) -> AxResult<isize> {
    let task = get_sched_thread(pid)?;
    Ok(task.as_thread().sched_state().policy as _)
}

pub fn sys_sched_setscheduler(pid: i32, policy: i32, param: *const SchedParam) -> AxResult<isize> {
    let param = param.vm_read()?;
    let state = validate_sched_state(policy, param.sched_priority)?;
    let task = get_sched_thread(pid)?;
    check_sched_permission(task.as_thread(), state)?;
    let _guard = NoPreempt::new();
    if !ax_task::set_task_priority(&task, state.priority as _) {
        return Err(AxError::InvalidInput);
    }
    task.as_thread().set_sched_state(state);
    Ok(0)
}

pub fn sys_sched_getparam(pid: i32, param: *mut SchedParam) -> AxResult<isize> {
    let task = get_sched_thread(pid)?;
    let state = task.as_thread().sched_state();
    param.vm_write(SchedParam {
        sched_priority: state.priority,
    })?;
    Ok(0)
}

pub fn sys_sched_setparam(pid: i32, param: *const SchedParam) -> AxResult<isize> {
    let param = param.vm_read()?;
    let task = get_sched_thread(pid)?;
    let old_state = task.as_thread().sched_state();
    let state = validate_sched_state(old_state.policy, param.sched_priority)?;
    check_sched_permission(task.as_thread(), state)?;
    let _guard = NoPreempt::new();
    if !ax_task::set_task_priority(&task, state.priority as _) {
        return Err(AxError::InvalidInput);
    }
    task.as_thread().set_sched_state(state);
    Ok(0)
}

pub fn sys_sched_get_priority_max(policy: i32) -> AxResult<isize> {
    match policy as u32 {
        SCHED_NORMAL => Ok(0),
        SCHED_RR => Ok(RT_PRIORITY_MAX as _),
        _ => Err(AxError::InvalidInput),
    }
}

pub fn sys_sched_get_priority_min(policy: i32) -> AxResult<isize> {
    match policy as u32 {
        SCHED_NORMAL => Ok(0),
        SCHED_RR => Ok(RT_PRIORITY_MIN as _),
        _ => Err(AxError::InvalidInput),
    }
}

pub fn sys_getpriority(which: u32, who: u32) -> AxResult<isize> {
    debug!("sys_getpriority <= which: {which}, who: {who}");

    match which {
        PRIO_PROCESS => {
            if who != 0 {
                let _proc = get_process_data(who)?;
            }
            Ok(20)
        }
        PRIO_PGRP => {
            if who != 0 {
                let _pg = get_process_group(who)?;
            }
            Ok(20)
        }
        PRIO_USER => {
            if who == 0 {
                Ok(20)
            } else {
                Err(AxError::NoSuchProcess)
            }
        }
        _ => Err(AxError::InvalidInput),
    }
}
