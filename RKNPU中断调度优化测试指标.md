# RKNPU 中断调度优化测试指标

## 1. 测试目的

本测试用于确认 RKNPU 任务提交方式是否已经从 CPU 忙轮询改为中断等待，并确认修改没有破坏原有模型推理功能。

需要分别证明：

1. 模型能够正常推理。
2. NPU 中断能够正常注册和触发。
3. 提交任务后，当前任务进入等待状态。
4. NPU 完成后，等待任务能够被中断唤醒。
5. 程序没有退回原来的轮询路径。
6. 程序没有发生等待超时或提交错误。

> 仅仅看到 StarryOS 正常启动或模型推理成功，不能证明中断优化已经生效。模型可能在中断失败后通过原来的轮询路径完成推理。

## 2. 必须测试的指标

### 2.1 用户态推理指标

| 指标名 | 含义 | 正常结果 |
|---|---|---|
| `test_total` | 一共运行多少次推理 | 建议 50 或 100 |
| `test_success` | 推理成功次数 | 等于 `test_total` |
| `test_failed` | 推理失败次数 | 必须为 0 |
| `output_valid` | 模型输出是否正常 | 必须为 1 |

示例：

```text
test_total=100
test_success=100
test_failed=0
output_valid=1
```

`output_valid=1` 至少应当表示：

- 模型加载成功；
- `rknn_run` 执行成功；
- `rknn_outputs_get` 执行成功；
- 输出数据没有出现空指针或明显异常。

### 2.2 NPU 提交指标

| 指标名 | 含义 | 正常结果 |
|---|---|---|
| `submit_count` | 内核收到的 NPU 提交次数 | 大于 0 |
| `submit_success` | 成功提交次数 | 接近或等于 `submit_count` |
| `submit_error` | 提交失败次数 | 必须为 0 |

示例：

```text
submit_count=100
submit_success=100
submit_error=0
```

一次用户态推理可能产生多个内核提交，因此 `submit_count` 不一定与 `test_total` 完全相等。

### 2.3 NPU 中断指标

| 指标名 | 含义 | 正常结果 |
|---|---|---|
| `irq_count` | 收到的 NPU 中断总数 | 大于 0 |
| `irq_core0` | NPU Core 0 中断次数 | 使用 Core 0 时大于 0 |
| `irq_core1` | NPU Core 1 中断次数 | 使用 Core 1 时大于 0 |
| `irq_core2` | NPU Core 2 中断次数 | 使用 Core 2 时大于 0 |
| `unexpected_irq` | 无法识别或状态不正确的中断次数 | 必须为 0 |

示例：

```text
irq_count=100
irq_core0=100
irq_core1=0
irq_core2=0
unexpected_irq=0
```

Core 1 和 Core 2 的计数为 0 不一定代表错误。如果本次模型只运行在 Core 0，这是正常现象。因此测试日志还应记录本次使用的核心掩码：

```text
core_mask=0x1
```

常见核心掩码含义：

| `core_mask` | 含义 |
|---|---|
| `0x1` | 使用 Core 0 |
| `0x2` | 使用 Core 1 |
| `0x4` | 使用 Core 2 |
| `0x7` | 使用 Core 0、Core 1 和 Core 2 |

### 2.4 等待和唤醒指标

这是判断中断调度优化是否生效的关键指标。

| 指标名 | 含义 | 正常结果 |
|---|---|---|
| `wait_count` | 进入中断等待的次数 | 大于 0 |
| `wakeup_count` | 被中断成功唤醒的次数 | 接近或等于 `wait_count` |
| `timeout_count` | 等待 NPU 中断超时次数 | 必须为 0 |
| `fallback_count` | 退回原轮询路径的次数 | 必须为 0 |

示例：

```text
wait_count=100
wakeup_count=100
timeout_count=0
fallback_count=0
```

判断中断等待是否生效的核心条件：

```text
wait_count > 0
wakeup_count > 0
fallback_count = 0
timeout_count = 0
```

### 2.5 中断注册状态

| 指标名 | 含义 | 正常结果 |
|---|---|---|
| `irq_registered` | NPU 中断是否注册成功 | 必须为 1 |
| `irq_mode` | 当前使用中断还是轮询 | 必须为 `irq` |

成功示例：

```text
irq_registered=1
irq_mode=irq
```

失败或回退示例：

```text
irq_registered=0
irq_mode=polling
```

如果当前模式是 `polling`，即使模型推理成功，也不能说明中断优化已经生效。

## 3. 建议记录的时间指标

| 指标名 | 含义 |
|---|---|
| `inference_total_us` | 全部推理的总耗时，单位为微秒 |
| `inference_avg_us` | 平均单次推理耗时 |
| `inference_min_us` | 最快一次推理耗时 |
| `inference_max_us` | 最慢一次推理耗时 |
| `wait_total_us` | 内核等待 NPU 的总时间 |
| `wait_avg_us` | 平均每次等待 NPU 的时间 |

示例：

```text
inference_total_us=1250000
inference_avg_us=12500
inference_min_us=11800
inference_max_us=14200
wait_total_us=920000
wait_avg_us=9200
```

> 推理耗时不是 CPU 占用率。任务等待 10 毫秒和 CPU 忙轮询 10 毫秒，推理耗时可能相同，但 CPU 使用情况完全不同。

时间指标主要用于确认中断修改没有让推理速度明显变慢。

## 4. 修改前后对比指标

如果准备原始轮询版和中断优化版两个内核镜像，建议记录以下指标：

| 指标名 | 原始轮询版 | 中断优化版 |
|---|---:|---:|
| `polling_count` | 大于 0 | 应为 0 |
| `poll_register_reads` | 通常非常大 | 应为 0 |
| `wait_count` | 0 | 大于 0 |
| `irq_count` | 可能未使用 | 大于 0 |
| `fallback_count` | 不适用 | 必须为 0 |
| `inference_avg_us` | 记录实际结果 | 记录实际结果 |

示例对比：

```text
原始轮询版：
test_total=100
poll_register_reads=8000000
wait_count=0

中断优化版：
test_total=100
poll_register_reads=0
wait_count=100
wakeup_count=100
irq_count=100
fallback_count=0
timeout_count=0
```

`poll_register_reads` 可以直观表示原始版本为了等待 NPU 完成，CPU 重复读取了多少次状态寄存器。

## 5. 推荐的统一日志格式

为了方便测试脚本使用 `grep`、`awk` 或正则表达式提取结果，建议最终将统计信息打印为一行：

```text
RKNPU_STATS test_total=100 test_success=100 test_failed=0 output_valid=1 submit=100 submit_success=100 submit_error=0 irq=100 irq0=100 irq1=0 irq2=0 wait=100 wakeup=100 fallback=0 timeout=0 unexpected_irq=0 irq_registered=1 irq_mode=irq avg_us=12500
```

测试通过时输出：

```text
RKNPU_VERIFY_PASS
```

测试失败时输出：

```text
RKNPU_VERIFY_FAIL reason=timeout
```

其他失败示例：

```text
RKNPU_VERIFY_FAIL reason=irq_not_registered
RKNPU_VERIFY_FAIL reason=fallback_to_polling
RKNPU_VERIFY_FAIL reason=submit_error
RKNPU_VERIFY_FAIL reason=inference_error
RKNPU_VERIFY_FAIL reason=unexpected_irq
```

## 6. 测试脚本需要执行的判断

测试脚本至少需要检查：

```text
test_success == test_total
test_failed == 0
output_valid == 1
submit_count > 0
submit_error == 0
irq_registered == 1
irq_count > 0
wait_count > 0
wakeup_count > 0
fallback_count == 0
timeout_count == 0
unexpected_irq == 0
```

所有条件都满足，才能输出：

```text
RKNPU_VERIFY_PASS
```

## 7. 最小指标集合

如果现有测试脚本不方便合并太多指标，最少保留以下指标：

```text
test_total
test_success
test_failed
submit_count
irq_count
wait_count
wakeup_count
fallback_count
timeout_count
submit_error
```

最小通过条件：

```text
test_success == test_total
test_failed == 0
submit_count > 0
irq_count > 0
wait_count > 0
wakeup_count > 0
fallback_count == 0
timeout_count == 0
submit_error == 0
```

这组指标能够同时证明：

1. 模型推理功能正常；
2. NPU 任务能够正常提交；
3. NPU 中断真实到达；
4. 当前任务进入了等待路径；
5. 等待任务被中断成功唤醒；
6. 没有退回原来的 CPU 忙轮询路径。

## 8. 推荐测试规模

建议分三个阶段执行：

| 阶段 | 推理次数 | 目的 |
|---|---:|---|
| 冒烟测试 | 1～5 次 | 确认系统不崩溃、中断基本可用 |
| 功能测试 | 50～100 次 | 检查中断、唤醒、回退和超时指标 |
| 稳定性测试 | 500～1000 次 | 检查长时间运行是否出现偶发超时或丢失中断 |

第一次上板建议先运行 5 次。确认没有超时和系统崩溃后，再逐步增加到 50 次、100 次和更长时间测试。
