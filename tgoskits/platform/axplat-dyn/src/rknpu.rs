use alloc::vec::Vec;
use core::sync::atomic::{AtomicUsize, Ordering};

pub use rockchip_npu::{
    GemBufferRetainer, GemPoolStats, RknpuAction, RknpuCompletionWait, RknpuError, RknpuIrqEvent,
    ioctrl::{
        RknpuMemCreate, RknpuMemDestroy, RknpuMemMap, RknpuMemSync, RknpuPendingSubmission,
        RknpuSubmit,
    },
};
use spin::Once;

type IrqHandler = fn(usize);
type IrqRegister = fn(usize, IrqHandler) -> bool;
type IrqUnregister = fn(usize) -> Option<IrqHandler>;
type IrqNotify = fn(RknpuIrqEvent);

struct RknpuIrqRuntime {
    lines: Vec<(usize, rockchip_npu::RknpuIrqHandler)>,
}

static IRQ_RUNTIME: Once<RknpuIrqRuntime> = Once::new();
static IRQ_NOTIFY: AtomicUsize = AtomicUsize::new(0);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    NotFound,
    Busy,
    Driver(RknpuError),
}

pub fn is_available() -> bool {
    rdrive::get_one::<rockchip_npu::Rknpu>().is_some()
}

pub fn obj_addr_and_size(handle: u32) -> Result<(usize, usize), Error> {
    with_npu(|npu| npu.get_obj_addr_and_size(handle).ok_or(Error::NotFound))
}

pub fn submit(args: &mut RknpuSubmit) -> Result<(), Error> {
    with_npu(|npu| npu.submit_ioctrl(args).map_err(Error::Driver))
}

pub fn submit_with_completion(
    args: &mut RknpuSubmit,
    completion: &dyn RknpuCompletionWait,
) -> Result<(), Error> {
    with_npu(|npu| {
        npu.submit_ioctrl_with_completion(args, completion)
            .map_err(Error::Driver)
    })
}

pub fn begin_submit_with_completion(
    args: &RknpuSubmit,
    completion: &dyn RknpuCompletionWait,
) -> Result<RknpuPendingSubmission, Error> {
    with_npu(|npu| {
        npu.begin_ioctrl_with_completion(args, completion)
            .map_err(Error::Driver)
    })
}

pub fn submit_next_round(
    submission: &mut RknpuPendingSubmission,
    args: &RknpuSubmit,
    completion: &dyn RknpuCompletionWait,
) -> Result<(), Error> {
    with_npu(|npu| {
        npu.submit_next_round(submission, args, completion)
            .map_err(Error::Driver)
    })
}

pub fn finish_submit_with_completion(
    args: &mut RknpuSubmit,
    submission: RknpuPendingSubmission,
) -> Result<(), Error> {
    with_npu(|npu| {
        npu.finish_ioctrl_with_completion(args, submission)
            .map_err(Error::Driver)
    })
}

pub fn install_irq_handlers(
    register: IrqRegister,
    unregister: IrqUnregister,
    notify: IrqNotify,
) -> Result<(), Error> {
    let runtime = IRQ_RUNTIME.get().ok_or(Error::NotFound)?;
    IRQ_NOTIFY.store(notify as usize, Ordering::Release);

    let mut registered_count = 0;
    for (irq_num, _) in &runtime.lines {
        if !register(*irq_num, rknpu_irq_handler) {
            for (registered_irq, _) in runtime.lines[..registered_count].iter().rev() {
                let _ = unregister(*registered_irq);
            }
            IRQ_NOTIFY.store(0, Ordering::Release);
            return Err(Error::Busy);
        }
        registered_count += 1;
    }
    Ok(())
}

pub(crate) fn init_irq_runtime(
    lines: Vec<(usize, rockchip_npu::RknpuIrqHandler)>,
) -> Result<(), Error> {
    if lines.is_empty() {
        return Err(Error::NotFound);
    }
    IRQ_RUNTIME.call_once(|| RknpuIrqRuntime { lines });
    Ok(())
}

fn rknpu_irq_handler(irq_num: usize) {
    let Some(runtime) = IRQ_RUNTIME.get() else {
        return;
    };
    let Some((_, handler)) = runtime.lines.iter().find(|(irq, _)| *irq == irq_num) else {
        return;
    };

    let event = handler.handle();
    if event.status == 0 {
        return;
    }
    let notify = IRQ_NOTIFY.load(Ordering::Acquire);
    if notify != 0 {
        // SAFETY: install_irq_handlers stores a function pointer with this
        // exact signature for the lifetime of the kernel.
        let notify: IrqNotify = unsafe { core::mem::transmute(notify) };
        notify(event);
    }
}

pub fn mem_create(args: &mut RknpuMemCreate) -> Result<(), Error> {
    with_npu(|npu| npu.create(args).map_err(Error::Driver))
}

pub fn mem_destroy(args: &RknpuMemDestroy) -> Result<(), Error> {
    with_npu(|npu| npu.destroy(args.handle).map_err(Error::Driver))
}

pub fn mem_sync(args: &mut RknpuMemSync) -> Result<(), Error> {
    with_npu(|npu| npu.mem_sync(args).map_err(Error::Driver))
}

pub fn buffer_retainer(handle: u32) -> Result<GemBufferRetainer, Error> {
    with_npu(|npu| npu.buffer_retainer(handle).ok_or(Error::NotFound))
}

pub fn gem_stats() -> Result<GemPoolStats, Error> {
    with_npu(|npu| Ok(npu.stats()))
}

pub fn mem_map_offset(handle: u32) -> Result<u64, Error> {
    with_npu(|npu| {
        npu.get_phys_addr_and_size(handle)
            .map(|_| (handle as u64) << 12)
            .ok_or(Error::Driver(RknpuError::InvalidHandle))
    })
}

pub fn action(flags: RknpuAction) -> Result<u32, Error> {
    with_npu(|npu| npu.action(flags).map_err(Error::Driver))
}

fn with_npu<F, R>(f: F) -> Result<R, Error>
where
    F: FnOnce(&mut rockchip_npu::Rknpu) -> Result<R, Error>,
{
    let mut npu = rdrive::get_one::<rockchip_npu::Rknpu>()
        .ok_or(Error::NotFound)?
        .try_lock()
        .map_err(|_| Error::Busy)?;
    f(&mut npu)
}
