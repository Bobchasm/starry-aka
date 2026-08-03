use alloc::vec::Vec;
use core::{hint::spin_loop, time::Duration};

use tock_registers::interfaces::Readable;

use crate::{
    JobMode, RKNPU_CORE_AUTO_MASK, RKNPU_CORE0_MASK, RKNPU_MAX_CORES, Rknpu, RknpuCompletionWait,
    RknpuError, RknpuTask, SubmitBase, SubmitRef, registers::rknpu_fuzz_status,
};

/// 子核心任务索引结构体
///
/// 对应 C 结构体 `rknpu_subcore_task`
/// 用于表示子核心任务的起始索引和任务数量
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RknpuSubcoreTask {
    /// 任务起始索引
    pub task_start: u32,
    /// 任务数量
    pub task_number: u32,
}

/// A structure for getting a fake-offset that can be used with mmap.
#[repr(C)]
#[derive(Debug, Clone, Default)]
pub struct RknpuMemMap {
    /// handle of gem object.
    pub handle: u32,
    /// just padding to be 64-bit aligned.
    pub reserved: u32,
    /// a fake-offset of gem object.
    pub offset: u64,
}

/// 任务提交结构体
///
/// 对应 C 结构体 `rknpu_submit`
/// 用于向 RKNPU 提交作业任务
#[repr(C)]
#[derive(Debug, Clone, Default)]
pub struct RknpuSubmit {
    /// 作业提交标志
    pub flags: u32,
    /// 提交超时时间
    pub timeout: u32,
    /// 任务起始索引
    pub task_start: u32,
    /// 任务数量
    pub task_number: u32,
    /// 任务计数器
    pub task_counter: u32,
    /// 提交优先级
    pub priority: i32,
    /// 任务对象地址
    pub task_obj_addr: u64,
    /// IOMMU 域 ID
    pub iommu_domain_id: u32,
    /// 保留字段（64位对齐）
    pub reserved: u32,
    /// 任务基地址
    pub task_base_addr: u64,
    /// 硬件运行时间
    pub hw_elapse_time: i64,
    /// RKNPU 核心掩码
    pub core_mask: u32,
    /// DMA 信号量文件描述符
    pub fence_fd: i32,
    /// 子核心任务数组（固定大小为5）
    pub subcore_task: [RknpuSubcoreTask; 5],
}

/// User-desired buffer creation information structure.
///
/// Fields correspond to the original C layout. Use `#[repr(C)]` so this type
/// can be used across the FFI boundary or when mirroring kernel structs.
#[repr(C)]
#[derive(Debug, Clone, Default)]
pub struct RknpuMemCreate {
    /// The handle of the created GEM object.
    pub handle: u32,
    /// User request for setting memory type or cache attributes.
    pub flags: u32,
    /// User-desired memory allocation size (page-aligned by caller).
    pub size: u64,
    /// Address of RKNPU memory object.
    pub obj_addr: u64,
    /// DMA address that is accessible by the RKNPU.
    pub dma_addr: u64,
    /// User-desired SRAM memory allocation size (page-aligned by caller).
    pub sram_size: u64,
    /// IOMMU domain id.
    pub iommu_domain_id: i32,
    /// Core mask (reserved/padding in original structure).
    pub core_mask: u32,
}

/// Information for destroying an RKNPU GEM buffer.
///
/// This layout matches `struct rknpu_mem_destroy` in the Rockchip userspace
/// ABI consumed by `librknnrt.so`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct RknpuMemDestroy {
    /// Handle of the GEM buffer.
    pub handle: u32,
    /// Reserved for 64-bit alignment.
    pub reserved: u32,
    /// Driver object address returned by memory creation.
    pub obj_addr: u64,
}

/// For synchronizing DMA buffer
///
/// Fields correspond to the original C layout. Use `#[repr(C)]` so this type
/// can be used across FFI boundaries if needed.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct RknpuMemSync {
    /// User request for setting memory type or cache attributes.
    pub flags: u32,
    /// Reserved for padding.
    pub reserved: u32,
    /// Address of RKNPU memory object.
    pub obj_addr: u64,
    /// Offset in bytes from start address of buffer.
    pub offset: u64,
    /// Size of memory region.
    pub size: u64,
}

#[derive(Clone, Copy, Default)]
struct CoreProgress {
    task_start: usize,
    task_number: usize,
    completed: usize,
}

struct PendingBatch {
    job: SubmitRef,
    last_task: *mut RknpuTask,
}

/// State for an IRQ-driven submission while the caller waits without holding
/// the global device lock.
pub struct RknpuPendingSubmission {
    progress: [CoreProgress; RKNPU_MAX_CORES],
    pending: [Option<PendingBatch>; RKNPU_MAX_CORES],
    timeout: Duration,
    task_number: u32,
}

#[cfg(test)]
mod abi_tests {
    use super::*;

    #[test]
    fn mem_destroy_matches_rockchip_abi() {
        assert_eq!(core::mem::size_of::<RknpuMemDestroy>(), 16);
        assert_eq!(core::mem::align_of::<RknpuMemDestroy>(), 8);
    }
}

impl RknpuPendingSubmission {
    pub fn is_complete(&self) -> bool {
        self.progress
            .iter()
            .all(|core| core.completed == core.task_number)
    }

    pub fn wait_current_round(
        &mut self,
        completion: &dyn RknpuCompletionWait,
    ) -> Result<(), RknpuError> {
        for (core_idx, pending) in self.pending.iter_mut().enumerate() {
            let Some(batch) = pending.take() else {
                continue;
            };
            let status = completion.wait(core_idx, batch.job.base.int_mask, self.timeout)?;
            if status & batch.job.base.int_mask == 0 {
                warn!(
                    "Unexpected core {core_idx} status: {status:#x}, expected={:#x}",
                    batch.job.base.int_mask
                );
                return Err(RknpuError::TaskError);
            }
            // SAFETY: the task pointer was validated against its GEM object
            // when the submission was created, and the ioctl owns it until
            // this blocking operation returns.
            unsafe { (*batch.last_task).int_status = status & batch.job.base.int_mask };
            self.progress[core_idx].completed += batch.job.task_number;
        }
        Ok(())
    }
}

impl Rknpu {
    pub fn submit_ioctrl(&mut self, args: &mut RknpuSubmit) -> Result<(), RknpuError> {
        self.submit_ioctrl_inner(args, None)
    }

    /// Submit work and use an OS-provided wait capability for completion.
    pub fn submit_ioctrl_with_completion(
        &mut self,
        args: &mut RknpuSubmit,
        completion: &dyn RknpuCompletionWait,
    ) -> Result<(), RknpuError> {
        let mut submission = self.begin_ioctrl_with_completion(args, completion)?;
        loop {
            submission.wait_current_round(completion)?;
            if submission.is_complete() {
                break;
            }
            self.submit_next_round(&mut submission, args, completion)?;
        }
        self.finish_ioctrl_with_completion(args, submission)
    }

    pub fn begin_ioctrl_with_completion(
        &mut self,
        args: &RknpuSubmit,
        completion: &dyn RknpuCompletionWait,
    ) -> Result<RknpuPendingSubmission, RknpuError> {
        let mode = JobMode::from_bits_retain(args.flags);
        if mode.contains(JobMode::NONBLOCK) {
            warn!("Non-blocking RKNPU submission is not implemented");
            return Err(RknpuError::NotSupported);
        }
        if args.task_obj_addr == 0 || args.task_number == 0 {
            return Err(RknpuError::InvalidParameter);
        }

        let progress = self.resolve_core_tasks(args)?;
        let regcmd_addrs = Self::submission_regcmd_addrs(args, &progress);
        self.gem
            .confirm_write_submission(args.task_obj_addr, &regcmd_addrs)?;
        let timeout_ms = if args.timeout == 0 {
            5_000
        } else {
            args.timeout
        };
        let mut submission = RknpuPendingSubmission {
            progress,
            pending: [None, None, None],
            timeout: Duration::from_millis(timeout_ms.into()),
            task_number: args.task_number,
        };
        self.submit_next_round(&mut submission, args, completion)?;
        Ok(submission)
    }

    pub fn submit_next_round(
        &mut self,
        submission: &mut RknpuPendingSubmission,
        args: &RknpuSubmit,
        completion: &dyn RknpuCompletionWait,
    ) -> Result<(), RknpuError> {
        if submission.pending.iter().any(Option::is_some) {
            return Err(RknpuError::DeviceBusy);
        }

        for (core_idx, core) in submission.progress.iter().enumerate() {
            if core.completed == core.task_number {
                continue;
            }
            let batch = self.build_batch(core_idx, *core, args)?;
            self.base[core_idx].handle_interrupt();
            completion.prepare(core_idx);
            submission.pending[core_idx] = Some(batch);
        }

        for (core_idx, batch) in submission.pending.iter().enumerate() {
            let Some(batch) = batch else { continue };
            self.base[core_idx].submit_pc(&self.data, &batch.job)?;
        }
        Ok(())
    }

    pub fn finish_ioctrl_with_completion(
        &mut self,
        args: &mut RknpuSubmit,
        submission: RknpuPendingSubmission,
    ) -> Result<(), RknpuError> {
        if !submission.is_complete() {
            return Err(RknpuError::DeviceBusy);
        }
        self.gem.prepare_read_by_obj_addr(args.task_obj_addr)?;
        args.task_counter = submission.task_number;
        args.hw_elapse_time = 0;
        Ok(())
    }

    fn submit_ioctrl_inner(
        &mut self,
        args: &mut RknpuSubmit,
        completion: Option<&dyn RknpuCompletionWait>,
    ) -> Result<(), RknpuError> {
        let mode = JobMode::from_bits_retain(args.flags);
        if mode.contains(JobMode::NONBLOCK) {
            warn!("Non-blocking RKNPU submission is not implemented");
            return Err(RknpuError::NotSupported);
        }
        if args.task_obj_addr == 0 || args.task_number == 0 {
            return Err(RknpuError::InvalidParameter);
        }

        let mut progress = self.resolve_core_tasks(args)?;
        self.gem.comfirm_write_all()?;

        while progress
            .iter()
            .any(|core| core.task_number > core.completed)
        {
            let mut pending: [Option<PendingBatch>; RKNPU_MAX_CORES] = [None, None, None];

            // Arm every participating core before starting any of them. This
            // prevents a fast core from completing before its event is reset.
            for (core_idx, core) in progress.iter().enumerate() {
                if core.completed == core.task_number {
                    continue;
                }
                let batch = self.build_batch(core_idx, *core, args)?;
                self.base[core_idx].handle_interrupt();
                if let Some(completion) = completion {
                    completion.prepare(core_idx);
                }
                pending[core_idx] = Some(batch);
            }

            // Submit the complete round first. Waiting inside this loop would
            // serialize RK3588's otherwise independent NPU cores.
            for (core_idx, batch) in pending.iter().enumerate() {
                let Some(batch) = batch else { continue };
                self.base[core_idx].submit_pc(&self.data, &batch.job)?;
            }

            for (core_idx, batch) in pending.iter().enumerate() {
                let Some(batch) = batch else { continue };
                let int_status = self.wait_for_batch(core_idx, &batch.job, args, completion)?;
                self.base[core_idx].pc().clean_interrupts();
                // SAFETY: build_batch derives this pointer from the caller's
                // validated task buffer, which remains owned by this ioctl.
                unsafe { (*batch.last_task).int_status = int_status };
                progress[core_idx].completed += batch.job.task_number;
            }
        }

        self.gem.prepare_read_all()?;
        args.task_counter = args.task_number;
        // The portable core has no clock capability. OS glue may measure this.
        args.hw_elapse_time = 0;
        Ok(())
    }

    fn resolve_core_tasks(
        &self,
        args: &RknpuSubmit,
    ) -> Result<[CoreProgress; RKNPU_MAX_CORES], RknpuError> {
        let core_count = self.base.len().min(RKNPU_MAX_CORES);
        if core_count == 0 {
            return Err(RknpuError::DeviceNotReady);
        }
        let available_mask = (1u32 << core_count) - 1;
        let selected_mask = match args.core_mask {
            RKNPU_CORE_AUTO_MASK => RKNPU_CORE0_MASK,
            mask if matches!(mask, 1 | 2 | 3 | 4 | 7) => mask,
            _ => return Err(RknpuError::InvalidParameter),
        };
        if selected_mask & !available_mask != 0 {
            return Err(RknpuError::InvalidParameter);
        }

        if self.data.max_submit_number == 0 {
            return Err(RknpuError::InvalidParameter);
        }
        let selected_count = selected_mask.count_ones() as usize;

        let task_buffer_size = self
            .gem
            .get_obj_size_by_addr(args.task_obj_addr)
            .ok_or(RknpuError::InvalidHandle)?;
        let task_buffer_len = task_buffer_size / core::mem::size_of::<RknpuTask>();
        let mut progress = [CoreProgress::default(); RKNPU_MAX_CORES];

        for (core_idx, core) in progress.iter_mut().enumerate().take(core_count) {
            let core_mask = 1u32 << core_idx;
            if selected_mask & core_mask == 0 {
                continue;
            }
            // Rockchip's three-core ABI stores core0/core1/core2 descriptors
            // in slots 2/3/4. One- and two-core jobs use the physical index.
            let task_slot = if selected_count == 3 {
                core_idx + 2
            } else {
                core_idx
            };
            let subcore = args.subcore_task[task_slot];
            let task_start = subcore.task_start as usize;
            let task_number = subcore.task_number as usize;
            let task_end = task_start
                .checked_add(task_number)
                .ok_or(RknpuError::InvalidParameter)?;
            // For a three-core job, RKNN's per-core ranges are independent of
            // the top-level task range. Validate against the actual GEM task
            // buffer, matching the Linux driver's ABI without trusting an
            // unchecked userspace pointer.
            if task_number == 0 || task_end > task_buffer_len {
                return Err(RknpuError::InvalidParameter);
            }
            *core = CoreProgress {
                task_start,
                task_number,
                completed: 0,
            };
        }

        Ok(progress)
    }

    fn build_batch(
        &self,
        core_idx: usize,
        progress: CoreProgress,
        args: &RknpuSubmit,
    ) -> Result<PendingBatch, RknpuError> {
        let remaining = progress.task_number - progress.completed;
        let task_number = remaining.min(self.data.max_submit_number as usize);
        let task_index = progress
            .task_start
            .checked_add(progress.completed)
            .ok_or(RknpuError::InvalidParameter)?;
        let task_ptr = args.task_obj_addr as *mut RknpuTask;
        // SAFETY: resolve_core_tasks validates this batch against the GEM task
        // buffer; the GEM object remains pinned during submit.
        let submit_tasks =
            unsafe { core::slice::from_raw_parts_mut(task_ptr.add(task_index), task_number) };
        let first = submit_tasks.first().ok_or(RknpuError::InvalidParameter)?;
        let last = submit_tasks.last().ok_or(RknpuError::InvalidParameter)?;
        if last.int_mask == 0 {
            return Err(RknpuError::InvalidParameter);
        }

        Ok(PendingBatch {
            job: SubmitRef {
                base: SubmitBase {
                    flags: JobMode::from_bits_retain(args.flags),
                    task_base_addr: args.task_base_addr as _,
                    core_idx,
                    int_mask: last.int_mask,
                    int_clear: first.int_mask,
                    regcfg_amount: first.regcfg_amount,
                },
                task_number,
                regcmd_base_addr: first.regcmd_addr as _,
            },
            last_task: submit_tasks.as_mut_ptr().wrapping_add(task_number - 1),
        })
    }

    fn submission_regcmd_addrs(
        args: &RknpuSubmit,
        progress: &[CoreProgress; RKNPU_MAX_CORES],
    ) -> Vec<u64> {
        let task_ptr = args.task_obj_addr as *const RknpuTask;
        let mut addresses = Vec::new();
        for core in progress {
            for task_index in core.task_start..core.task_start + core.task_number {
                // SAFETY: resolve_core_tasks validated every range against the
                // task GEM object. RknpuTask is packed, so read this field
                // without creating an unaligned reference.
                let address = unsafe {
                    core::ptr::addr_of!((*task_ptr.add(task_index)).regcmd_addr).read_unaligned()
                };
                if !addresses.contains(&address) {
                    addresses.push(address);
                }
            }
        }
        addresses
    }

    fn wait_for_batch(
        &self,
        core_idx: usize,
        job: &SubmitRef,
        args: &RknpuSubmit,
        completion: Option<&dyn RknpuCompletionWait>,
    ) -> Result<u32, RknpuError> {
        let status = if let Some(completion) = completion {
            let timeout_ms = if args.timeout == 0 {
                5_000
            } else {
                args.timeout
            };
            completion.wait(
                core_idx,
                job.base.int_mask,
                Duration::from_millis(timeout_ms.into()),
            )?
        } else {
            loop {
                let status = rknpu_fuzz_status(self.base[core_idx].pc().interrupt_status.get());
                if status & job.base.int_mask != 0 {
                    break status;
                }
                if status != 0 {
                    return Err(RknpuError::TaskError);
                }
                spin_loop();
            }
        };

        if status & job.base.int_mask == 0 {
            warn!(
                "Unexpected core {core_idx} status: {status:#x}, expected={:#x}",
                job.base.int_mask
            );
            return Err(RknpuError::TaskError);
        }
        Ok(status & job.base.int_mask)
    }
}
