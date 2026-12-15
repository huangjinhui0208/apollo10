/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include "cyber/transport/shm/block.h"

#include <sys/syscall.h>
#include <unistd.h>

#include "cyber/common/log.h"
#include "cyber/common/shm_perf_trace_writer.h"

namespace apollo {
namespace cyber {
namespace transport {
namespace {

inline int32_t GetTid() {
  return static_cast<int32_t>(syscall(SYS_gettid));
}

}  // namespace

const int32_t Block::kRWLockFree = 0;
const int32_t Block::kWriteExclusive = -1;
const int32_t Block::kMaxTryLockTimes = 5;

Block::Block() : msg_size_(0), msg_info_size_(0) {}

Block::~Block() {}

bool Block::TryLockForWrite() {
  return TryLockForWrite(nullptr);
}

bool Block::TryLockForWrite(int32_t* observed_lock_num) {
  int32_t rw_lock_free = kRWLockFree;
  if (!lock_num_.compare_exchange_weak(rw_lock_free, kWriteExclusive,
                                       std::memory_order_acq_rel,
                                       std::memory_order_relaxed)) {
    if (observed_lock_num != nullptr) {
      *observed_lock_num = lock_num_.load(std::memory_order_relaxed);
    }
    ADEBUG << "lock num: " << lock_num_.load();
    return false;
  }
  if (observed_lock_num != nullptr) {
    *observed_lock_num = kWriteExclusive;
  }
  writer_pid_.store(static_cast<int32_t>(getpid()), std::memory_order_relaxed);
  writer_tid_.store(GetTid(), std::memory_order_relaxed);
  writer_start_wall_ns_.store(common::ShmPerfMonoNowNs(),
                              std::memory_order_relaxed);
  writer_start_cpu_ns_.store(common::ShmPerfThreadCpuNowNs(),
                             std::memory_order_relaxed);
  writer_cpu_id_begin_.store(common::ShmPerfCpuId(), std::memory_order_relaxed);
  return true;
}

bool Block::TryLockForRead() {
  int32_t lock_num = lock_num_.load();
  if (lock_num < kRWLockFree) {
    AINFO << "block is being written.";
    return false;
  }

  int32_t try_times = 0;
  while (!lock_num_.compare_exchange_weak(lock_num, lock_num + 1,
                                          std::memory_order_acq_rel,
                                          std::memory_order_relaxed)) {
    ++try_times;
    if (try_times == kMaxTryLockTimes) {
      AINFO << "fail to add read lock num, curr num: " << lock_num;
      return false;
    }

    lock_num = lock_num_.load();
    if (lock_num < kRWLockFree) {
      AINFO << "block is being written.";
      return false;
    }
  }

  RecordReaderHolder();
  return true;
}

void Block::ReleaseWriteLock() {
  writer_pid_.store(0, std::memory_order_relaxed);
  writer_tid_.store(0, std::memory_order_relaxed);
  writer_start_wall_ns_.store(0, std::memory_order_relaxed);
  writer_start_cpu_ns_.store(0, std::memory_order_relaxed);
  writer_cpu_id_begin_.store(-1, std::memory_order_relaxed);
  lock_num_.fetch_add(1, std::memory_order_acq_rel);
}

void Block::ReleaseReadLock() {
  ClearReaderHolder();
  lock_num_.fetch_sub(1, std::memory_order_acq_rel);
}

void Block::RecordReaderHolder() {
  const int32_t pid = static_cast<int32_t>(getpid());
  const int32_t tid = GetTid();
  const uint64_t wall_ns = common::ShmPerfMonoNowNs();
  const uint64_t cpu_ns = common::ShmPerfThreadCpuNowNs();
  const int32_t cpu_id = common::ShmPerfCpuId();

  for (int32_t i = 0; i < kMaxReaderTraceSlots; ++i) {
    int32_t empty = 0;
    if (reader_slots_[i].tid.compare_exchange_strong(
            empty, tid, std::memory_order_acq_rel, std::memory_order_relaxed)) {
      reader_slots_[i].pid.store(pid, std::memory_order_relaxed);
      reader_slots_[i].start_wall_ns.store(wall_ns, std::memory_order_relaxed);
      reader_slots_[i].start_cpu_ns.store(cpu_ns, std::memory_order_relaxed);
      reader_slots_[i].cpu_id_begin.store(cpu_id, std::memory_order_relaxed);
      return;
    }
  }
  reader_overflow_.fetch_add(1, std::memory_order_relaxed);
}

void Block::ClearReaderHolder() {
  const int32_t tid = GetTid();
  for (int32_t i = 0; i < kMaxReaderTraceSlots; ++i) {
    if (reader_slots_[i].tid.load(std::memory_order_relaxed) == tid) {
      reader_slots_[i].pid.store(0, std::memory_order_relaxed);
      reader_slots_[i].start_wall_ns.store(0, std::memory_order_relaxed);
      reader_slots_[i].start_cpu_ns.store(0, std::memory_order_relaxed);
      reader_slots_[i].cpu_id_begin.store(-1, std::memory_order_relaxed);
      reader_slots_[i].tid.store(0, std::memory_order_release);
      return;
    }
  }
}

Block::BlockHolderSnapshot Block::SnapshotHolders() const {
  BlockHolderSnapshot s;
  const uint64_t now_wall = common::ShmPerfMonoNowNs();
  const uint64_t now_cpu = common::ShmPerfThreadCpuNowNs();

  s.lock_num = lock_num_.load(std::memory_order_relaxed);
  s.writer_pid = writer_pid_.load(std::memory_order_relaxed);
  s.writer_tid = writer_tid_.load(std::memory_order_relaxed);

  const uint64_t w_wall = writer_start_wall_ns_.load(std::memory_order_relaxed);
  const uint64_t w_cpu = writer_start_cpu_ns_.load(std::memory_order_relaxed);
  if (w_wall > 0) {
    s.writer_hold_wall_ns = now_wall - w_wall;
  }
  if (w_cpu > 0) {
    s.writer_hold_cpu_ns = now_cpu - w_cpu;
  }

  s.reader_overflow = reader_overflow_.load(std::memory_order_relaxed);
  int32_t reader_count = 0;
  for (int32_t i = 0; i < kMaxReaderTraceSlots && reader_count < kMaxReaderTraceSlots;
       ++i) {
    const int32_t tid = reader_slots_[i].tid.load(std::memory_order_acquire);
    if (tid == 0) {
      continue;
    }

    const int32_t pid = reader_slots_[i].pid.load(std::memory_order_relaxed);
    const uint64_t r_wall =
        reader_slots_[i].start_wall_ns.load(std::memory_order_relaxed);
    const uint64_t r_cpu =
        reader_slots_[i].start_cpu_ns.load(std::memory_order_relaxed);

    s.readers[reader_count].pid = pid;
    s.readers[reader_count].tid = tid;
    s.readers[reader_count].cpu_id_begin =
        reader_slots_[i].cpu_id_begin.load(std::memory_order_relaxed);
    s.readers[reader_count].hold_wall_ns = r_wall > 0 ? now_wall - r_wall : 0;
    s.readers[reader_count].hold_cpu_ns = r_cpu > 0 ? now_cpu - r_cpu : 0;
    ++reader_count;
  }
  s.reader_count = reader_count;
  return s;
}

}  // namespace transport
}  // namespace cyber
}  // namespace apollo
