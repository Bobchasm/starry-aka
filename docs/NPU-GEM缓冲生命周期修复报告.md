# NPU GEM 缓冲生命周期修复与验证报告

日期：2026-08-03

代码基线：`main` / `1bc186b`

开发分支：`fix/rknpu-gem-lifetime`

## 结论

主分支原实现确实存在两个相互关联的问题：

1. `RKNPU_MEM_DESTROY` ioctl 只记录日志，没有从 GEM 池删除句柄，连续创建上下文会持续泄漏 DMA 缓冲。
2. `/dev/dri/card1` 和 PRIME fd 建立物理 mmap 时，VMA 只保存物理地址，不持有 GEM 缓冲。若真正实现句柄销毁，仍存活的映射就可能指向已释放内存。

本分支同时处理这两个问题：句柄销毁会立即从 GEM 池移除；底层 DMA 缓冲由引用计数管理，并由 PRIME fd、设备 mmap 和 VMA 共同持有，直到最后一个映射关闭后才真正释放。因此它修复的是内存安全和长期稳定性问题，不应提前宣称一定能降低单次 `rknn_run` 耗时。

## 实现范围

- 按 [Rockchip 官方 `rknpu_ioctl.h`](https://github.com/rockchip-linux/kernel/blob/develop-5.10/drivers/rknpu/include/rknpu_ioctl.h) 增加 16 字节的 `RknpuMemDestroy` 参数结构，并真正执行句柄销毁。
- 将 GEM backing storage 改为引用计数对象。
- PRIME 导出对象持有 backing storage。
- 物理设备映射可携带生命周期锚点，线性 VMA 在 clone、split 和 shrink 生命周期内保留锚点。
- 增加 GEM 观测指标：
  - `gem_created` / `gem_destroyed`：累计创建、销毁的句柄数；
  - `gem_live_handles` / `gem_live_bytes`：仍可通过 ioctl 查找的句柄和字节数；
  - `gem_resident_buffers` / `gem_resident_bytes`：底层 DMA 分配的真实驻留量，包含“句柄已销毁但 mmap 仍存活”的合法延迟释放。

## 本机验证结果

| 验证项 | 结果 |
| --- | --- |
| `cargo test -p rockchip-npu --lib` | 通过，2/2 |
| GEM 句柄销毁与最后引用释放测试 | 通过 |
| `RknpuMemDestroy` ABI 大小/对齐测试 | 通过，size=16、align=8 |
| `cargo xtask clippy --package rockchip-npu` | 通过 |
| Orange Pi 5 Plus / AArch64 Starry release 构建 | 通过 |
| `cargo test -p starry-kernel --lib` | 源码编译通过，宿主测试二进制被项目现有 per-CPU 非 PIC/链接脚本约束阻塞 |

生成的板级镜像：

```text
tgoskits/target/aarch64-unknown-none-softfloat/release/starryos.bin
```

## 板上验证步骤

先保存启动后的初始状态：

```bash
mkdir -p result
cat /proc/rknpu_stats | tee result/rknpu-gem-before.txt
```

执行一次基础稳定性测试和一次分段 benchmark：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis test-npu tennis.rknn 100

sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-image tennis.rknn test-images/sample.jpg \
  --warmup 5 --repeat 100 --mode inference \
  --csv result/bench-image-gem-fix.csv

cat /proc/rknpu_stats | tee result/rknpu-gem-after-single.txt
```

再用多个独立进程验证上下文反复创建/销毁。单个进程内的 100 次推理通常会复用同一批 GEM，不能充分暴露退出路径泄漏：

```bash
rm -f result/rknpu-gem-stress.txt
i=1
while [ "$i" -le 30 ]; do
  sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
    ./tennis test-npu tennis.rknn 10 || break
  printf 'round=%s ' "$i" >> result/rknpu-gem-stress.txt
  cat /proc/rknpu_stats >> result/rknpu-gem-stress.txt
  i=$((i + 1))
done
```

## 判定标准

进程完全退出且不再持有 NPU 映射后，应满足：

- `gem_live_handles=0`；
- `gem_live_bytes=0`；
- `gem_resident_buffers=0`；
- `gem_resident_bytes=0`；
- 30 轮过程中驻留量不能单调增长；
- 推理输出应与修复前、Linux 基线一致；
- 不应出现 data abort、非法地址、随机输出或进程退出失败。

`gem_live_handles=0` 但 `gem_resident_buffers>0` 表示仍有 fd 或 VMA 正常持有缓冲；如果进程已经完全退出后仍长期不归零，则仍存在未释放引用，需要继续排查。

性能数据方面，保留 `bench-image-gem-fix.csv`，与同一模型、图片、参数下的修复前 CSV 比较 `rknn_run_us`、`outputs_get_us` 和 `total_us`。本修复的首要成功标准是消除长期泄漏和悬垂映射；若延迟同时下降，应再通过多轮重复数据确认，而不能只比较第一次推理。

## 仍需注意的边界

- 当前句柄池是全局的。如果用户进程异常终止且 RKNN Runtime 没有发送 `MemDestroy`，系统还没有按“打开的文件/进程”自动回收其全部句柄。正常退出路径可由本轮压力测试验证；异常退出清理需要后续增加 per-file 或 per-process 所有权。
- QEMU 无法执行真实 RKNPU 固件和 DMA 数据通路，因此最终的零拷贝正确性、推理输出一致性和长期驻留量必须在 RK3588 板上确认。
