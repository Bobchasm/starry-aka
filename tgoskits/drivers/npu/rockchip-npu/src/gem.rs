use alloc::{
    collections::{btree_map::BTreeMap, btree_set::BTreeSet},
    sync::Arc,
};
use core::sync::atomic::{AtomicUsize, Ordering};

use dma_api::{DArray, DeviceDma, DmaDirection};
use spin::Mutex;

use crate::{
    RknpuError,
    ioctrl::{RknpuMemCreate, RknpuMemSync},
};

/// Reference-counted backing storage for a GEM handle.
///
/// The `Arc` controls the backing allocation lifetime while OS mappings exist;
/// the mutex serializes driver-side cache-maintenance operations.
pub struct GemBuffer {
    data: Mutex<DArray<u8>>,
    size: usize,
    lifetime: Arc<GemLifetimeStats>,
}

impl GemBuffer {
    fn new(data: DArray<u8>, lifetime: Arc<GemLifetimeStats>) -> Self {
        let size = data.len();
        lifetime.resident_buffers.fetch_add(1, Ordering::Relaxed);
        lifetime.resident_bytes.fetch_add(size, Ordering::Relaxed);
        Self {
            data: Mutex::new(data),
            size,
            lifetime,
        }
    }

    pub fn dma_addr(&self) -> u64 {
        self.data.lock().dma_addr().as_u64()
    }

    pub fn obj_addr(&self) -> usize {
        self.data.lock().as_ptr().as_ptr() as usize
    }

    pub fn size(&self) -> usize {
        self.size
    }

    fn contains_dma_addr(&self, address: u64) -> bool {
        let data = self.data.lock();
        let start = data.dma_addr().as_u64();
        let end = start.saturating_add(data.len() as u64);
        address >= start && address < end
    }

    fn confirm_write(&self, offset: usize, size: usize) {
        self.data.lock().confirm_write(offset, size);
    }

    fn confirm_write_all(&self) {
        self.data.lock().confirm_write_all();
    }

    fn prepare_read(&self, offset: usize, size: usize) {
        self.data.lock().prepare_read(offset, size);
    }

    fn prepare_read_all(&self) {
        self.data.lock().prepare_read_all();
    }
}

impl Drop for GemBuffer {
    fn drop(&mut self) {
        self.lifetime
            .resident_buffers
            .fetch_sub(1, Ordering::Relaxed);
        self.lifetime
            .resident_bytes
            .fetch_sub(self.size, Ordering::Relaxed);
    }
}

#[derive(Default)]
struct GemLifetimeStats {
    resident_buffers: AtomicUsize,
    resident_bytes: AtomicUsize,
}

pub type GemBufferRetainer = Arc<GemBuffer>;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct GemPoolStats {
    pub created: u64,
    pub destroyed: u64,
    pub live_handles: usize,
    pub live_bytes: usize,
    /// DMA allocations that still exist, including mappings whose handles
    /// have already been destroyed.
    pub resident_buffers: usize,
    pub resident_bytes: usize,
}

pub struct GemPool {
    dma: DeviceDma,
    pool: BTreeMap<u32, GemBufferRetainer>,
    handle_counter: u32,
    created: u64,
    destroyed: u64,
    lifetime: Arc<GemLifetimeStats>,
}

impl GemPool {
    pub fn new(dma: DeviceDma) -> Self {
        GemPool {
            dma,
            pool: BTreeMap::new(),
            handle_counter: 1,
            created: 0,
            destroyed: 0,
            lifetime: Arc::new(GemLifetimeStats::default()),
        }
    }

    pub fn create(&mut self, args: &mut RknpuMemCreate) -> Result<(), RknpuError> {
        let data = self
            .dma
            .array_zero_with_align::<u8>(args.size as _, 0x1000, DmaDirection::Bidirectional)
            .map_err(|_| RknpuError::DmaError)?;

        let data = Arc::new(GemBuffer::new(data, self.lifetime.clone()));
        let handle = self.handle_counter;
        self.handle_counter = self.handle_counter.wrapping_add(1);

        args.handle = handle;
        args.sram_size = data.size() as _;
        args.dma_addr = data.dma_addr();
        args.obj_addr = data.obj_addr() as _;
        self.pool.insert(args.handle, data);
        self.created = self.created.saturating_add(1);
        Ok(())
    }

    /// Retain a GEM buffer independently of its userspace handle.
    pub fn buffer_retainer(&self, handle: u32) -> Option<GemBufferRetainer> {
        self.pool.get(&handle).cloned()
    }

    /// Get the physical address and size of the memory object.
    pub fn get_phys_addr_and_size(&self, handle: u32) -> Option<(u64, usize)> {
        self.pool
            .get(&handle)
            .map(|data| (data.dma_addr(), data.size()))
    }

    /// Get the CPU-visible virtual address and size of the memory object.
    pub fn get_obj_addr_and_size(&self, handle: u32) -> Option<(usize, usize)> {
        self.pool
            .get(&handle)
            .map(|data| (data.obj_addr(), data.size()))
    }

    /// Get the size of a memory object from the address returned at creation.
    pub fn get_obj_size_by_addr(&self, obj_addr: u64) -> Option<usize> {
        self.pool
            .values()
            .find(|data| data.obj_addr() as u64 == obj_addr)
            .map(|data| data.size())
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
            .find(|(_, data)| data.obj_addr() as u64 == task_obj_addr)
            .map(|(handle, _)| *handle)
            .ok_or(RknpuError::InvalidHandle)?;
        handles.insert(task_handle);

        for &address in regcmd_addrs {
            let handle = self
                .pool
                .iter()
                .find(|(_, data)| data.contains_dma_addr(address))
                .map(|(handle, _)| *handle)
                .ok_or(RknpuError::InvalidHandle)?;
            handles.insert(handle);
        }

        for handle in handles {
            self.pool
                .get(&handle)
                .ok_or(RknpuError::InvalidHandle)?
                .confirm_write_all();
        }
        Ok(())
    }

    /// Invalidate the task descriptors so userspace observes interrupt status
    /// written by the NPU driver without touching unrelated contexts.
    pub fn prepare_read_by_obj_addr(&mut self, obj_addr: u64) -> Result<(), RknpuError> {
        self.pool
            .values()
            .find(|data| data.obj_addr() as u64 == obj_addr)
            .ok_or(RknpuError::InvalidHandle)?
            .prepare_read_all();
        Ok(())
    }

    pub fn sync(&mut self, args: &mut RknpuMemSync) -> Result<(), RknpuError> {
        const RKNPU_MEM_SYNC_TO_DEVICE: u32 = 1 << 0;
        const RKNPU_MEM_SYNC_FROM_DEVICE: u32 = 1 << 1;

        let data = self
            .pool
            .values()
            .find(|data| data.obj_addr() as u64 == args.obj_addr)
            .ok_or(RknpuError::InvalidParameter)?;

        let offset = args.offset as usize;
        let size = if args.size == 0 {
            data.size().saturating_sub(offset)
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

    pub fn destroy(&mut self, handle: u32) -> Result<(), RknpuError> {
        self.pool.remove(&handle).ok_or(RknpuError::InvalidHandle)?;
        self.destroyed = self.destroyed.saturating_add(1);
        Ok(())
    }

    pub fn stats(&self) -> GemPoolStats {
        GemPoolStats {
            created: self.created,
            destroyed: self.destroyed,
            live_handles: self.pool.len(),
            live_bytes: self.pool.values().map(|data| data.size()).sum(),
            resident_buffers: self.lifetime.resident_buffers.load(Ordering::Relaxed),
            resident_bytes: self.lifetime.resident_bytes.load(Ordering::Relaxed),
        }
    }

    pub fn comfirm_write_all(&mut self) -> Result<(), RknpuError> {
        for data in self.pool.values() {
            data.confirm_write_all();
        }
        Ok(())
    }

    pub fn prepare_read_all(&mut self) -> Result<(), RknpuError> {
        for data in self.pool.values() {
            data.prepare_read_all();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use alloc::alloc::{alloc_zeroed, dealloc};
    use core::{
        alloc::Layout,
        num::NonZeroUsize,
        ptr::NonNull,
        sync::atomic::{AtomicUsize, Ordering},
    };

    use dma_api::{DmaError, DmaHandle, DmaMapHandle, DmaOp};

    use super::*;

    static DEALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

    struct TestDma;

    impl DmaOp for TestDma {
        fn page_size(&self) -> usize {
            0x1000
        }

        unsafe fn map_single(
            &self,
            _dma_mask: u64,
            addr: NonNull<u8>,
            size: NonZeroUsize,
            align: usize,
            _direction: DmaDirection,
        ) -> Result<DmaMapHandle, DmaError> {
            let layout = Layout::from_size_align(size.get(), align)?;
            Ok(unsafe { DmaMapHandle::new(addr, (addr.as_ptr() as u64).into(), layout, None) })
        }

        unsafe fn unmap_single(&self, _handle: DmaMapHandle) {}

        unsafe fn alloc_coherent(&self, _dma_mask: u64, layout: Layout) -> Option<DmaHandle> {
            let ptr = NonNull::new(unsafe { alloc_zeroed(layout) })?;
            Some(unsafe { DmaHandle::new(ptr, (ptr.as_ptr() as u64).into(), layout) })
        }

        unsafe fn dealloc_coherent(&self, handle: DmaHandle) {
            unsafe { dealloc(handle.as_ptr().as_ptr(), handle.layout()) };
            DEALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        }
    }

    static TEST_DMA: TestDma = TestDma;

    #[test]
    fn destroy_drops_handle_but_retainer_keeps_dma_alive() {
        let deallocations_before = DEALLOCATIONS.load(Ordering::Relaxed);
        let mut pool = GemPool::new(DeviceDma::new(u64::MAX, &TEST_DMA));
        let mut args = RknpuMemCreate {
            size: 0x1000,
            ..Default::default()
        };

        pool.create(&mut args).unwrap();
        let retainer = pool.buffer_retainer(args.handle).unwrap();
        assert_eq!(pool.stats().live_handles, 1);

        pool.destroy(args.handle).unwrap();
        assert!(pool.buffer_retainer(args.handle).is_none());
        assert_eq!(pool.stats().live_handles, 0);
        assert_eq!(pool.stats().resident_buffers, 1);
        assert_eq!(pool.stats().resident_bytes, 0x1000);
        assert_eq!(DEALLOCATIONS.load(Ordering::Relaxed), deallocations_before);
        assert_eq!(pool.destroy(args.handle), Err(RknpuError::InvalidHandle));

        drop(retainer);
        assert_eq!(pool.stats().resident_buffers, 0);
        assert_eq!(pool.stats().resident_bytes, 0);
        assert_eq!(
            DEALLOCATIONS.load(Ordering::Relaxed),
            deallocations_before + 1
        );
    }
}
