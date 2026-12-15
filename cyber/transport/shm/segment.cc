/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
 * Licensed under the Apache License, Version 2.0
 *****************************************************************************/

#include "cyber/transport/shm/segment.h"

#include <sstream>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include "cyber/common/log.h"
#include "cyber/common/util.h"
#include "cyber/common/global_data.h"
#include "cyber/common/shm_perf_trace_writer.h"
#include "cyber/transport/shm/shm_conf.h"

namespace apollo {
namespace cyber {
namespace transport {

namespace {
constexpr uint64_t kWritableBlockContentionThresholdNs = 200000;

inline int32_t GetTid() {
  return static_cast<int32_t>(syscall(SYS_gettid));
}

}  // namespace

// ============================================================

Segment::Segment(uint64_t channel_id)
    : init_(false),
      conf_(),
      channel_id_(channel_id),
      state_(nullptr),
      blocks_(nullptr),
      arena_blocks_(nullptr),
      managed_shm_(nullptr),
      block_buf_lock_(),
      arena_block_buf_lock_(),
      block_buf_addrs_(),
      arena_block_buf_addrs_() {}

bool Segment::AcquireBlockToWrite(std::size_t msg_size,
                                  WritableBlock* writable_block) {
  RETURN_VAL_IF_NULL(writable_block, false);
  if (!init_ && !OpenOrCreate()) {
    AERROR << "create shm failed, can't write now.";
    return false;
  }

  bool result = true;
  if (state_->need_remap()) {
    result = Remap();
  }

  if (msg_size > conf_.ceiling_msg_size()) {
    AINFO << "msg_size: " << msg_size
          << " larger than current shm_buffer_size: "
          << conf_.ceiling_msg_size() << " , need recreate.";
    result = Recreate(msg_size);
  }

  if (!result) {
    AERROR << "segment update failed.";
    return false;
  }

  uint32_t index = GetNextWritableBlockIndex();
  writable_block->index = index;
  writable_block->block = &blocks_[index];
  writable_block->buf = block_buf_addrs_[index];
  return true;
}

bool Segment::AcquireArenaBlockToWrite(std::size_t msg_size,
                                  WritableBlock* writable_block) {
  RETURN_VAL_IF_NULL(writable_block, false);
  if (!init_ && !OpenOrCreate()) {
    AERROR << "create shm failed, can't write now.";
    return false;
  }

  if (state_->need_remap()) {
    Remap();
  }

  uint32_t index = GetNextArenaWritableBlockIndex();
  writable_block->index = index;
  writable_block->block = &arena_blocks_[index];
  writable_block->buf = arena_block_buf_addrs_[index];
  return true;
}

void Segment::ReleaseWrittenBlock(const WritableBlock& writable_block) {
  auto index = writable_block.index;
  if (index >= conf_.block_num()) {
    return;
  }
  blocks_[index].ReleaseWriteLock();
}

void Segment::ReleaseArenaWrittenBlock(const WritableBlock& writable_block) {
  auto index = writable_block.index;
  if (index >= ShmConf::ARENA_BLOCK_NUM) {
    return;
  }
  arena_blocks_[index].ReleaseWriteLock();
}

bool Segment::AcquireBlockToRead(ReadableBlock* readable_block) {
  RETURN_VAL_IF_NULL(readable_block, false);
  if (!init_ && !OpenOnly()) {
    AERROR << "failed to open shared memory, can't read now.";
    return false;
  }

  auto index = readable_block->index;
  if (index >= conf_.block_num()) {
    AERROR << "invalid block_index[" << index << "].";
    return false;
  }

  bool result = true;
  if (state_->need_remap()) {
    result = Remap();
  }

  if (!result) {
    AERROR << "segment update failed.";
    return false;
  }

  if (!blocks_[index].TryLockForRead()) {
    return false;
  }
  readable_block->block = blocks_ + index;
  readable_block->buf = block_buf_addrs_[index];
  return true;
}

bool Segment::AcquireArenaBlockToRead(ReadableBlock* readable_block) {
  RETURN_VAL_IF_NULL(readable_block, false);
  if (!init_ && !OpenOnly()) {
    AERROR << "failed to open shared memory, can't read now.";
    return false;
  }

  auto index = readable_block->index;
  if (index >= ShmConf::ARENA_BLOCK_NUM) {
    AERROR << "invalid arena block_index[" << index << "].";
    return false;
  }

  bool result = true;
  if (state_->need_remap()) {
    result = Remap();
  }

  if (!result) {
    AERROR << "segment update failed.";
    return false;
  }

  if (!arena_blocks_[index].TryLockForRead()) {
    return false;
  }
  readable_block->block = arena_blocks_ + index;
  readable_block->buf = arena_block_buf_addrs_[index];
  return true;
}

void Segment::ReleaseArenaReadBlock(const ReadableBlock& readable_block) {
  auto index = readable_block.index;
  if (index >= ShmConf::ARENA_BLOCK_NUM) {
    return;
  }
  arena_blocks_[index].ReleaseReadLock();
}

void Segment::ReleaseReadBlock(const ReadableBlock& readable_block) {
  auto index = readable_block.index;
  if (index >= conf_.block_num()) {
    return;
  }
  blocks_[index].ReleaseReadLock();
}

bool Segment::InitOnly(uint64_t message_size) {
  if (init_) {
    return true;
  }
  conf_.Update(message_size);
  if (!OpenOrCreate()) {
    return false;
  }
  return true;
}

void* Segment::GetManagedShm() { return managed_shm_; }

bool Segment::LockBlockForWriteByIndex(uint64_t block_index) {
  if (block_index >= conf_.block_num()) return false;
  return blocks_[block_index].TryLockForWrite();
}

bool Segment::ReleaseBlockForWriteByIndex(uint64_t block_index) {
  if (block_index >= conf_.block_num()) return false;
  blocks_[block_index].ReleaseWriteLock();
  return true;
}

bool Segment::LockBlockForReadByIndex(uint64_t block_index) {
  if (block_index >= conf_.block_num()) return false;
  return blocks_[block_index].TryLockForRead();
}

bool Segment::ReleaseBlockForReadByIndex(uint64_t block_index) {
  if (block_index >= conf_.block_num()) return false;
  blocks_[block_index].ReleaseReadLock();
  return true;
}

bool Segment::LockArenaBlockForWriteByIndex(uint64_t block_index) {
  if (block_index >= ShmConf::ARENA_BLOCK_NUM) return false;
  return arena_blocks_[block_index].TryLockForWrite();
}

bool Segment::ReleaseArenaBlockForWriteByIndex(uint64_t block_index) {
  if (block_index >= ShmConf::ARENA_BLOCK_NUM) return false;
  arena_blocks_[block_index].ReleaseWriteLock();
  return true;
}

bool Segment::LockArenaBlockForReadByIndex(uint64_t block_index) {
  if (block_index >= ShmConf::ARENA_BLOCK_NUM) return false;
  return arena_blocks_[block_index].TryLockForRead();
}

bool Segment::ReleaseArenaBlockForReadByIndex(uint64_t block_index) {
  if (block_index >= ShmConf::ARENA_BLOCK_NUM) return false;
  arena_blocks_[block_index].ReleaseReadLock();
  return true;
}

bool Segment::Destroy() {
  if (!init_) return true;
  init_ = false;
  try {
    state_->DecreaseReferenceCounts();
    uint32_t reference_counts = state_->reference_counts();
    if (reference_counts == 0) {
      return Remove();
    }
  } catch (...) {
    AERROR << "exception.";
    return false;
  }
  ADEBUG << "destroy.";
  return true;
}

bool Segment::Remap() {
  init_ = false;
  ADEBUG << "before reset.";
  Reset();
  ADEBUG << "after reset.";
  return OpenOnly();
}

bool Segment::Recreate(const uint64_t& msg_size) {
  init_ = false;
  state_->set_need_remap(true);
  Reset();
  Remove();
  conf_.Update(msg_size);
  return OpenOrCreate();
}

uint32_t Segment::GetNextWritableBlockIndex() {
  const auto block_num = conf_.block_num();
  const uint64_t wall_begin = common::ShmPerfMonoNowNs();
  const uint64_t cpu_begin = common::ShmPerfThreadCpuNowNs();
  uint64_t try_count = 0;
  uint64_t fail_read_count = 0;
  uint64_t fail_write_count = 0;
  uint64_t fail_other_count = 0;
  uint32_t last_failed_idx = 0;
  int32_t last_observed_lock = 0;
  bool has_failed = false;
  const std::string& channel_name =
      apollo::cyber::common::GlobalData::GetChannelById(channel_id_);

  while (1) {
    ++try_count;
    uint32_t try_idx = state_->FetchAddSeq(1) % block_num;
    int32_t observed_lock = 0;
    if (blocks_[try_idx].TryLockForWrite(&observed_lock)) {
      const uint64_t now_ns = common::ShmPerfMonoNowNs();
      const uint64_t wait_wall_ns = now_ns - wall_begin;
      const uint64_t cpu_end = common::ShmPerfThreadCpuNowNs();
      const uint64_t wait_cpu_ns = cpu_end - cpu_begin;
      if (wait_wall_ns > kWritableBlockContentionThresholdNs && has_failed) {
        const auto snapshot = blocks_[last_failed_idx].SnapshotHolders();
        std::ostringstream reader_holders;
        for (int i = 0; i < snapshot.reader_count; ++i) {
          if (i > 0) {
            reader_holders << ";";
          }
          reader_holders << snapshot.readers[i].pid << ":"
                         << snapshot.readers[i].tid << ":"
                         << snapshot.readers[i].hold_wall_ns << ":"
                         << snapshot.readers[i].hold_cpu_ns << ":"
                         << snapshot.readers[i].cpu_id_begin;
        }
        common::WriteShmContentionTrace({
            common::ShmWriteTlsPeekWriteId(),
            now_ns,
            channel_name,
            channel_id_,
            static_cast<uint64_t>(last_failed_idx),
            static_cast<int32_t>(getpid()),
            GetTid(),
            wait_wall_ns,
            wait_cpu_ns,
            last_observed_lock,
            try_count,
            fail_read_count,
            fail_write_count,
            fail_other_count,
            snapshot.reader_count,
            snapshot.writer_pid,
            snapshot.writer_tid,
            reader_holders.str(),
        });
      }
      return try_idx;
    }

    has_failed = true;
    last_failed_idx = try_idx;
    last_observed_lock = observed_lock;
    if (observed_lock > 0) {
      ++fail_read_count;
    } else if (observed_lock < 0) {
      ++fail_write_count;
    } else {
      ++fail_other_count;
    }
  }
  return 0;
}

uint32_t Segment::GetNextArenaWritableBlockIndex() {
  const auto block_num = ShmConf::ARENA_BLOCK_NUM;
  while (1) {
    uint32_t try_idx = state_->FetchAddArenaSeq(1) % block_num;
    if (arena_blocks_[try_idx].TryLockForWrite()) {
      return try_idx;
    }
  }
  return 0;
}

}  // namespace transport
}  // namespace cyber
}  // namespace apollo