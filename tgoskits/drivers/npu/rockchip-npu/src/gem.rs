use alloc::collections::{btree_map::BTreeMap, btree_set::BTreeSet};

use dma_api::{DArray, DeviceDma, DmaDirection};

use crate::{
    RknpuError,
    ioctrl::{RknpuMemCreate, RknpuMemSync},
};

pub struct GemPool {
    dma: DeviceDma,
    pool: BTreeMap<u32, DArray<u8>>,
    handle_counter: u32,
}

impl GemPool {
    pub fn new(dma: DeviceDma) -> Self {
        GemPool {
            dma,
            pool: BTreeMap::new(),
            handle_counter: 1,
        }
    }

    pub fn create(&mut self, args: &mut RknpuMemCreate) -> Result<(), RknpuError> {
        let data = self
            .dma
            .array_zero_with_align::<u8>(args.size as _, 0x1000, DmaDirection::Bidirectional)
            .map_err(|_| RknpuError::DmaError)?;

        let handle = self.handle_counter;
        self.handle_counter = self.handle_counter.wrapping_add(1);

        args.handle = handle;
        args.sram_size = data.len() as _;
        args.dma_addr = data.dma_addr().as_u64();
        args.obj_addr = data.as_ptr().as_ptr() as _;
        self.pool.insert(args.handle, data);
        Ok(())
    }

    /// Get the physical address and size of the memory object.
    pub fn get_phys_addr_and_size(&self, handle: u32) -> Option<(u64, usize)> {
        self.pool
            .get(&handle)
            .map(|data| (data.dma_addr().as_u64(), data.len()))
    }

    /// Get the CPU-visible virtual address and size of the memory object.
    pub fn get_obj_addr_and_size(&self, handle: u32) -> Option<(usize, usize)> {
        self.pool
            .get(&handle)
            .map(|data| (data.as_ptr().as_ptr() as usize, data.len()))
    }

    /// Get the size of a memory object from the address returned at creation.
    pub fn get_obj_size_by_addr(&self, obj_addr: u64) -> Option<usize> {
        self.pool
            .values()
            .find(|data| data.as_ptr().as_ptr() as u64 == obj_addr)
            .map(|data| data.len())
    }

    /// Flush the task descriptor object and every GEM object containing a
    /// register-command address referenced by this submission.
    pub fn confirm_write_submission(
        &mut self,
        task_obj_addr: u64,
        regcmd_addrs: &[u64],
    ) -> Result<(), RknpuError> {
        let mut handles = BTreeSet::new();
        let task_handle = self
            .pool
            .iter()
            .find(|(_, data)| data.as_ptr().as_ptr() as u64 == task_obj_addr)
            .map(|(handle, _)| *handle)
            .ok_or(RknpuError::InvalidHandle)?;
        handles.insert(task_handle);

        for &address in regcmd_addrs {
            let handle = self
                .pool
                .iter()
                .find(|(_, data)| {
                    let start = data.dma_addr().as_u64();
                    let end = start.saturating_add(data.len() as u64);
                    address >= start && address < end
                })
                .map(|(handle, _)| *handle)
                .ok_or(RknpuError::InvalidHandle)?;
            handles.insert(handle);
        }

        for handle in handles {
            self.pool
                .get_mut(&handle)
                .ok_or(RknpuError::InvalidHandle)?
                .confirm_write_all();
        }
        Ok(())
    }

    /// Invalidate the task descriptors so userspace observes interrupt status
    /// written by the NPU driver without touching unrelated contexts.
    pub fn prepare_read_by_obj_addr(&mut self, obj_addr: u64) -> Result<(), RknpuError> {
        self.pool
            .values_mut()
            .find(|data| data.as_ptr().as_ptr() as u64 == obj_addr)
            .ok_or(RknpuError::InvalidHandle)?
            .prepare_read_all();
        Ok(())
    }

    pub fn sync(&mut self, args: &mut RknpuMemSync) -> Result<(), RknpuError> {
        const RKNPU_MEM_SYNC_TO_DEVICE: u32 = 1 << 0;
        const RKNPU_MEM_SYNC_FROM_DEVICE: u32 = 1 << 1;

        let data = self
            .pool
            .values_mut()
            .find(|d| d.as_ptr().as_ptr() as u64 == args.obj_addr)
            .ok_or(RknpuError::InvalidParameter)?;

        let offset = args.offset as usize;
        let size = if args.size == 0 {
            data.len().saturating_sub(offset)
        } else {
            args.size as usize
        };

        if args.flags & RKNPU_MEM_SYNC_TO_DEVICE != 0 {
            data.confirm_write(offset, size);
        }
        if args.flags & RKNPU_MEM_SYNC_FROM_DEVICE != 0 {
            data.prepare_read(offset, size);
        }
        Ok(())
    }

    pub fn destroy(&mut self, handle: u32) {
        self.pool.remove(&handle);
    }

    pub fn comfirm_write_all(&mut self) -> Result<(), RknpuError> {
        for data in self.pool.values_mut() {
            data.confirm_write_all();
        }
        Ok(())
    }

    pub fn prepare_read_all(&mut self) -> Result<(), RknpuError> {
        for data in self.pool.values_mut() {
            data.prepare_read_all();
        }
        Ok(())
    }
}
