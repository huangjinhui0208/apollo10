/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
 * Licensed under the Apache License, Version 2.0
 *****************************************************************************/

#ifndef CYBER_TRANSPORT_TRANSMITTER_SHM_TRANSMITTER_H_
#define CYBER_TRANSPORT_TRANSMITTER_SHM_TRANSMITTER_H_

#include <cstring>
#include <memory>
#include <string>
#include <type_traits>

#include "cyber/common/global_data.h"
#include "cyber/common/log.h"
#include "cyber/common/shm_perf_trace_writer.h"
#include "cyber/common/util.h"
#include "cyber/message/arena_message_wrapper.h"
#include "cyber/message/message_traits.h"
#include "cyber/statistics/statistics.h"
#include "cyber/transport/shm/notifier_factory.h"
#include "cyber/transport/shm/protobuf_arena_manager.h"
#include "cyber/transport/shm/readable_info.h"
#include "cyber/transport/shm/segment_factory.h"
#include "cyber/transport/transmitter/transmitter.h"

namespace apollo {
namespace cyber {
namespace transport {

template <typename T, typename U>
struct type_check : std::is_same<typename std::decay<T>::type, U>::type {};

template <typename M>
class ShmTransmitter : public Transmitter<M> {
 public:
  using MessagePtr = std::shared_ptr<M>;

  explicit ShmTransmitter(const RoleAttributes& attr);
  virtual ~ShmTransmitter();

  void Enable() override;
  void Disable() override;

  void Enable(const RoleAttributes& opposite_attr);
  void Disable(const RoleAttributes& opposite_attr);

  bool Transmit(const MessagePtr& msg, const MessageInfo& msg_info) override;

  bool AcquireMessage(std::shared_ptr<M>& msg);

 private:
  bool Transmit(const M& msg, const MessageInfo& msg_info);

  SegmentPtr segment_;
  uint64_t channel_id_;
  uint64_t host_id_;
  NotifierPtr notifier_;
  std::atomic<int> serialized_receiver_count_;
  std::atomic<int> arena_receiver_count_;
  bool arena_transmit_;
};

template <typename M>
bool ShmTransmitter<M>::AcquireMessage(std::shared_ptr<M>& msg) {
  if (this->enabled_) {
    auto msg_o = msg.get();
    auto arena_manager = ProtobufArenaManager::Instance();
    if (!arena_manager->Enable() ||
        !arena_manager->EnableSegment(this->attr_.channel_id())) {
      ADEBUG << "arena manager enable failed.";
      return false;
    }
    arena_manager->AcquireArenaMessage(channel_id_, msg);
    if (msg.get() != msg_o) {
      return true;
    } else {
      return false;
    }
  }
  return false;
}

template <typename M>
ShmTransmitter<M>::ShmTransmitter(const RoleAttributes& attr)
    : Transmitter<M>(attr),
      segment_(nullptr),
      channel_id_(attr.channel_id()),
      notifier_(nullptr),
      serialized_receiver_count_(0),
      arena_receiver_count_(0) {
  host_id_ = common::Hash(attr.host_ip());
  arena_transmit_ = common::GlobalData::Instance()->IsChannelEnableArenaShm(
                        this->attr_.channel_id()) &&
                    !type_check<M, message::RawMessage>::value &&
                    !type_check<M, message::PyMessageWrap>::value;
}

template <typename M>
ShmTransmitter<M>::~ShmTransmitter() {
  Disable();
}

template <typename M>
void ShmTransmitter<M>::Enable(const RoleAttributes& opposite_attr) {
  if (arena_transmit_) {
    if (opposite_attr.message_type() ==
            message::MessageType<message::RawMessage>() ||
        opposite_attr.message_type() ==
            message::MessageType<message::PyMessageWrap>()) {
      serialized_receiver_count_.fetch_add(1);
    } else {
      arena_receiver_count_.fetch_add(1);
    }
  } else {
    serialized_receiver_count_.fetch_add(1);
  }
  if (!this->enabled_) {
    this->Enable();
  }
}

template <typename M>
void ShmTransmitter<M>::Disable(const RoleAttributes& opposite_attr) {
  if (this->enabled_) {
    if (arena_transmit_) {
      if (opposite_attr.message_type() ==
              message::MessageType<message::RawMessage>() ||
          opposite_attr.message_type() ==
              message::MessageType<message::PyMessageWrap>()) {
        serialized_receiver_count_.fetch_sub(1);
      } else {
        arena_receiver_count_.fetch_sub(1);
      }
      if (serialized_receiver_count_.load() <= 0 &&
          arena_receiver_count_.load() <= 0) {
        this->Disable();
      }
    } else {
      serialized_receiver_count_.fetch_sub(1);
      if (serialized_receiver_count_.load() <= 0) {
        this->Disable();
      }
    }
  }
}

template <typename M>
void ShmTransmitter<M>::Enable() {
  if (this->enabled_) {
    return;
  }

  if (serialized_receiver_count_.load() == 0 &&
      arena_receiver_count_.load() == 0) {
    AERROR << "please enable shm transmitter by passing role attr.";
    return;
  }

  if (arena_transmit_) {
    auto arena_manager = ProtobufArenaManager::Instance();
    if (!arena_manager->Enable() ||
        !arena_manager->EnableSegment(this->attr_.channel_id())) {
      AERROR << "arena manager enable failed.";
      return;
    }
  }

  segment_ = SegmentFactory::CreateSegment(channel_id_);
  notifier_ = NotifierFactory::CreateNotifier();
  this->enabled_ = true;
}

template <typename M>
void ShmTransmitter<M>::Disable() {
  if (this->enabled_) {
    segment_ = nullptr;
    notifier_ = nullptr;
    this->enabled_ = false;
  }
}

template <typename M>
bool ShmTransmitter<M>::Transmit(const MessagePtr& msg,
                                 const MessageInfo& msg_info) {
  return Transmit(*msg, msg_info);
}

template <typename M>
bool ShmTransmitter<M>::Transmit(const M& msg, const MessageInfo& msg_info) {
  if (!this->enabled_) {
    ADEBUG << "not enable.";
    return false;
  }

  common::ShmWriteTlsClearShmPhasesOnly();

  const std::string& channel_name =
      common::GlobalData::GetChannelById(channel_id_);

  auto push_shm = [&](const char* phase, uint64_t w0, uint64_t w1,
                      uint64_t c0, uint64_t c1, int32_t cb, int32_t ce,
                      std::size_t msize, int64_t bidx) {
    common::ShmWriteTlsPushShmPhase(
        {phase, w0, w1, w1 - w0, c1 - c0, cb, ce,
         static_cast<uint64_t>(msize), bidx});
  };

  ReadableInfo readable_info;
  WritableBlock arena_wb;
  WritableBlock wb;

  readable_info.set_host_id(host_id_);
  readable_info.set_channel_id(channel_id_);
  readable_info.set_arena_block_index(-1);
  readable_info.set_block_index(-1);

  std::size_t traced_msg_size = 0;
  int64_t traced_block_index = -1;

  if (arena_transmit_) {
    std::size_t msg_size = 1024;
    if (!segment_->AcquireArenaBlockToWrite(msg_size, &arena_wb)) {
      AERROR << "acquire block failed.";
      return false;
    }

    ADEBUG << "arena block index: " << arena_wb.index;
    auto arena_manager = ProtobufArenaManager::Instance();
    auto msg_wrapper = arena_manager->CreateMessageWrapper();
    arena_manager->SetMessageChannelId(msg_wrapper.get(), channel_id_);
    M* msg_p;
    if (!message::SerializeToArenaMessageWrapper(msg, msg_wrapper.get(),
                                                 &msg_p)) {
      AERROR << "serialize to arena message wrapper failed.";
      segment_->ReleaseArenaWrittenBlock(arena_wb);
      return false;
    }
    memcpy(arena_wb.buf, msg_wrapper->GetData(), msg_size);
    arena_wb.block->set_msg_size(msg_size);

    char* msg_info_addr = reinterpret_cast<char*>(arena_wb.buf) + msg_size;
    if (!msg_info.SerializeTo(msg_info_addr, MessageInfo::kSize)) {
      AERROR << "serialize message info failed.";
      segment_->ReleaseArenaWrittenBlock(arena_wb);
      return false;
    }
    arena_wb.block->set_msg_info_size(MessageInfo::kSize);
    readable_info.set_arena_block_index(arena_wb.index);

    if (serialized_receiver_count_.load() > 0) {
      const uint64_t t0 = common::ShmPerfMonoNowNs();
      const uint64_t t0_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t0_cpu_id = common::ShmPerfCpuId();
      std::size_t serialized_msg_size = message::ByteSize(msg);
      const uint64_t t1 = common::ShmPerfMonoNowNs();
      const uint64_t t1_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t1_cpu_id = common::ShmPerfCpuId();
      push_shm("shm_bytesize", t0, t1, t0_cpu, t1_cpu, t0_cpu_id, t1_cpu_id,
               serialized_msg_size, -1);

      const uint64_t t2 = common::ShmPerfMonoNowNs();
      const uint64_t t2_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t2_cpu_id = common::ShmPerfCpuId();
      if (!segment_->AcquireBlockToWrite(serialized_msg_size, &wb)) {
        AERROR << "acquire block failed.";
        return false;
      }
      const uint64_t t3 = common::ShmPerfMonoNowNs();
      const uint64_t t3_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t3_cpu_id = common::ShmPerfCpuId();
      push_shm("shm_acquire_block", t2, t3, t2_cpu, t3_cpu, t2_cpu_id,
               t3_cpu_id, serialized_msg_size, static_cast<int64_t>(wb.index));

      ADEBUG << "block index: " << wb.index;
      const uint64_t t4 = common::ShmPerfMonoNowNs();
      const uint64_t t4_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t4_cpu_id = common::ShmPerfCpuId();
      if (!message::SerializeToArray(msg, wb.buf,
                                     static_cast<int>(serialized_msg_size))) {
        AERROR << "serialize to array failed.";
        segment_->ReleaseWrittenBlock(wb);
        return false;
      }
      const uint64_t t5 = common::ShmPerfMonoNowNs();
      const uint64_t t5_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t5_cpu_id = common::ShmPerfCpuId();
      push_shm("shm_serialize", t4, t5, t4_cpu, t5_cpu, t4_cpu_id, t5_cpu_id,
               serialized_msg_size, static_cast<int64_t>(wb.index));
      wb.block->set_msg_size(serialized_msg_size);

      const uint64_t t6 = common::ShmPerfMonoNowNs();
      const uint64_t t6_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t6_cpu_id = common::ShmPerfCpuId();
      char* msg_info_addr2 =
          reinterpret_cast<char*>(wb.buf) + serialized_msg_size;
      if (!msg_info.SerializeTo(msg_info_addr2, MessageInfo::kSize)) {
        AERROR << "serialize message info failed.";
        segment_->ReleaseWrittenBlock(wb);
        return false;
      }
      const uint64_t t7 = common::ShmPerfMonoNowNs();
      const uint64_t t7_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t7_cpu_id = common::ShmPerfCpuId();
      push_shm("shm_msg_info", t6, t7, t6_cpu, t7_cpu, t6_cpu_id, t7_cpu_id,
               serialized_msg_size, static_cast<int64_t>(wb.index));

      wb.block->set_msg_info_size(MessageInfo::kSize);
      const uint64_t t8 = common::ShmPerfMonoNowNs();
      const uint64_t t8_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t8_cpu_id = common::ShmPerfCpuId();
      segment_->ReleaseWrittenBlock(wb);
      const uint64_t t9 = common::ShmPerfMonoNowNs();
      const uint64_t t9_cpu = common::ShmPerfThreadCpuNowNs();
      const int32_t t9_cpu_id = common::ShmPerfCpuId();
      push_shm("shm_release_block", t8, t9, t8_cpu, t9_cpu, t8_cpu_id,
               t9_cpu_id, serialized_msg_size, static_cast<int64_t>(wb.index));
      segment_->ReleaseArenaWrittenBlock(arena_wb);
      readable_info.set_block_index(wb.index);
      traced_msg_size = serialized_msg_size;
      traced_block_index = static_cast<int64_t>(wb.index);
    } else {
      segment_->ReleaseArenaWrittenBlock(arena_wb);
      traced_msg_size = msg_size;
      traced_block_index = -1;
    }

  } else {
    const uint64_t t0 = common::ShmPerfMonoNowNs();
    const uint64_t t0_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t0_cpu_id = common::ShmPerfCpuId();
    std::size_t msg_size = message::ByteSize(msg);
    const uint64_t t1 = common::ShmPerfMonoNowNs();
    const uint64_t t1_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t1_cpu_id = common::ShmPerfCpuId();
    push_shm("shm_bytesize", t0, t1, t0_cpu, t1_cpu, t0_cpu_id, t1_cpu_id,
             msg_size, -1);

    const uint64_t t2 = common::ShmPerfMonoNowNs();
    const uint64_t t2_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t2_cpu_id = common::ShmPerfCpuId();
    if (!segment_->AcquireBlockToWrite(msg_size, &wb)) {
      AERROR << "acquire block failed.";
      return false;
    }
    const uint64_t t3 = common::ShmPerfMonoNowNs();
    const uint64_t t3_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t3_cpu_id = common::ShmPerfCpuId();
    push_shm("shm_acquire_block", t2, t3, t2_cpu, t3_cpu, t2_cpu_id, t3_cpu_id,
             msg_size, static_cast<int64_t>(wb.index));

    ADEBUG << "block index: " << wb.index;

    const uint64_t t4 = common::ShmPerfMonoNowNs();
    const uint64_t t4_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t4_cpu_id = common::ShmPerfCpuId();
    if (!message::SerializeToArray(msg, wb.buf, static_cast<int>(msg_size))) {
      AERROR << "serialize to array failed.";
      segment_->ReleaseWrittenBlock(wb);
      return false;
    }
    const uint64_t t5 = common::ShmPerfMonoNowNs();
    const uint64_t t5_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t5_cpu_id = common::ShmPerfCpuId();
    push_shm("shm_serialize", t4, t5, t4_cpu, t5_cpu, t4_cpu_id, t5_cpu_id,
             msg_size, static_cast<int64_t>(wb.index));
    wb.block->set_msg_size(msg_size);

    const uint64_t t6 = common::ShmPerfMonoNowNs();
    const uint64_t t6_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t6_cpu_id = common::ShmPerfCpuId();
    char* msg_info_addr = reinterpret_cast<char*>(wb.buf) + msg_size;
    if (!msg_info.SerializeTo(msg_info_addr, MessageInfo::kSize)) {
      AERROR << "serialize message info failed.";
      segment_->ReleaseWrittenBlock(wb);
      return false;
    }
    const uint64_t t7 = common::ShmPerfMonoNowNs();
    const uint64_t t7_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t7_cpu_id = common::ShmPerfCpuId();
    push_shm("shm_msg_info", t6, t7, t6_cpu, t7_cpu, t6_cpu_id, t7_cpu_id,
             msg_size, static_cast<int64_t>(wb.index));

    wb.block->set_msg_info_size(MessageInfo::kSize);
    const uint64_t t8 = common::ShmPerfMonoNowNs();
    const uint64_t t8_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t8_cpu_id = common::ShmPerfCpuId();
    segment_->ReleaseWrittenBlock(wb);
    const uint64_t t9 = common::ShmPerfMonoNowNs();
    const uint64_t t9_cpu = common::ShmPerfThreadCpuNowNs();
    const int32_t t9_cpu_id = common::ShmPerfCpuId();
    push_shm("shm_release_block", t8, t9, t8_cpu, t9_cpu, t8_cpu_id, t9_cpu_id,
             msg_size, static_cast<int64_t>(wb.index));
    readable_info.set_block_index(wb.index);
    traced_msg_size = msg_size;
    traced_block_index = static_cast<int64_t>(wb.index);
  }

  const uint64_t t10 = common::ShmPerfMonoNowNs();
  const uint64_t t10_cpu = common::ShmPerfThreadCpuNowNs();
  const int32_t t10_cpu_id = common::ShmPerfCpuId();
  bool notify_result = notifier_->Notify(readable_info);
  const uint64_t t11 = common::ShmPerfMonoNowNs();
  const uint64_t t11_cpu = common::ShmPerfThreadCpuNowNs();
  const int32_t t11_cpu_id = common::ShmPerfCpuId();
  push_shm("shm_notify", t10, t11, t10_cpu, t11_cpu, t10_cpu_id, t11_cpu_id,
           traced_msg_size, traced_block_index);

  ADEBUG << "Writing sharedmem message: "
         << channel_name
         << " to normal block: "  << readable_info.block_index()
         << " to arena block: "   << readable_info.arena_block_index();
  return notify_result;
}

}  // namespace transport
}  // namespace cyber
}  // namespace apollo

#endif  // CYBER_TRANSPORT_TRANSMITTER_SHM_TRANSMITTER_H_
