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

#ifndef CYBER_DATA_DATA_DISPATCHER_H_
#define CYBER_DATA_DATA_DISPATCHER_H_

#include <memory>
#include <mutex>
#include <vector>

#include "cyber/common/global_data.h"
#include "modules/common/util/perf_trace_writer.h"
#include "cyber/common/log.h"
#include "cyber/common/macros.h"
#include "cyber/data/channel_buffer.h"
#include "cyber/state.h"
#include "cyber/time/time.h"

namespace apollo {
namespace cyber {
namespace data {

using apollo::cyber::Time;
using apollo::cyber::base::AtomicHashMap;

template <typename M>
auto ExtractMsgTraceIdImpl(const std::shared_ptr<M>& msg, int)
    -> decltype(msg->has_header(),
                msg->header().has_trace_id(),
                msg->header().trace_id(),
                uint64_t()) {
  if (msg != nullptr &&
      msg->has_header() &&
      msg->header().has_trace_id()) {
    return static_cast<uint64_t>(
        msg->header().trace_id());
  }

  return 0ULL;
}

template <typename M>
uint64_t ExtractMsgTraceIdImpl(
    const std::shared_ptr<M>& msg, long) {
  (void)msg;
  return 0ULL;
}

template <typename M>
uint64_t ExtractMsgTraceId(
    const std::shared_ptr<M>& msg) {
  return ExtractMsgTraceIdImpl(msg, 0);
}

template <typename T>
class DataDispatcher {
 public:
  using BufferVector =
      std::vector<std::weak_ptr<CacheBuffer<std::shared_ptr<T>>>>;
  ~DataDispatcher() {}

  void AddBuffer(const ChannelBuffer<T>& channel_buffer);

  bool Dispatch(const uint64_t channel_id, const std::shared_ptr<T>& msg);

 private:
  DataNotifier* notifier_ = DataNotifier::Instance();
  std::mutex buffers_map_mutex_;
  AtomicHashMap<uint64_t, BufferVector> buffers_map_;

  DECLARE_SINGLETON(DataDispatcher)
};

template <typename T>
inline DataDispatcher<T>::DataDispatcher() {}

template <typename T>
void DataDispatcher<T>::AddBuffer(const ChannelBuffer<T>& channel_buffer) {
  std::lock_guard<std::mutex> lock(buffers_map_mutex_);
  auto buffer = channel_buffer.Buffer();
  BufferVector* buffers = nullptr;
  if (buffers_map_.Get(channel_buffer.channel_id(), &buffers)) {
    buffers->emplace_back(buffer);
  } else {
    BufferVector new_buffers = {buffer};
    buffers_map_.Set(channel_buffer.channel_id(), new_buffers);
  }
}

template <typename T>
bool DataDispatcher<T>::Dispatch(const uint64_t channel_id,
                                 const std::shared_ptr<T>& msg) {
  BufferVector* buffers = nullptr;

  if (apollo::cyber::IsShutdown()) {
    return false;
  }

  // --------------------------------------------------
  // 只跟踪 Planning 的主触发输入 /apollo/prediction
  // --------------------------------------------------
  const bool trace_planning_input =
      common::GlobalData::GetChannelById(channel_id) ==
      "/apollo/prediction";

  uint64_t trace_id = 0;
  uint64_t reader_receive_ns = 0;
  uint64_t ready_signal_ns = 0;
  uint64_t notify_exit_ns = 0;

  // --------------------------------------------------
  // T1：/apollo/prediction 到达 DataDispatcher
  // --------------------------------------------------
  if (trace_planning_input) {
    trace_id = ExtractMsgTraceId(msg);

    if (trace_id != 0) {
      reader_receive_ns =
          ::apollo::common::util::MonoNowNs();
    }
  }

  // --------------------------------------------------
  // Apollo 原始逻辑：
  // 将消息写入对应 DataVisitor buffer
  // --------------------------------------------------
  if (buffers_map_.Get(channel_id, &buffers)) {
    for (auto& buffer_wptr : *buffers) {
      if (auto buffer = buffer_wptr.lock()) {
        std::lock_guard<std::mutex> lock(buffer->Mutex());
        buffer->Fill(msg);
      }
    }
  } else {
    return false;
  }

  // --------------------------------------------------
  // T2：消息已经进入 buffer，即将通知 Consumer
  //
  // 这个点定义为 cyber_ready_signal：
  // 从这里开始 Planning 已经具备被唤醒/调度的条件
  // --------------------------------------------------
  if (trace_id != 0) {
    ready_signal_ns =
        ::apollo::common::util::MonoNowNs();
  }

  // --------------------------------------------------
  // Apollo 原始 Notify
  //
  // 内部会经过：
  // DataNotifier
  //   -> Scheduler::NotifyProcessor()
  //   -> SetUpdateFlag()
  //   -> ChoreographyContext::Notify()
  // --------------------------------------------------
  const bool notified =
      notifier_->Notify(channel_id);

  // --------------------------------------------------
  // T3：Notify 链已经执行完成
  // --------------------------------------------------
  if (trace_id != 0) {
    notify_exit_ns =
        ::apollo::common::util::MonoNowNs();

    // 注意：
    // 真正写 trace 放到 Notify 完成之后，
    // 但是使用前面保存的原始 mono 时间戳，
    // 避免写 trace 干扰 Notify 热路径。

    APOLLO_TRACE_EVENT_AT(
        reader_receive_ns,
        "cyber",
        "cyber_reader_receive",
        trace_id,
        0);

    APOLLO_TRACE_EVENT_AT(
        ready_signal_ns,
        "cyber",
        "cyber_ready_signal",
        trace_id,
        0);

    APOLLO_TRACE_EVENT_AT(
        notify_exit_ns,
        "cyber",
        "cyber_notify_exit",
        trace_id,
        0);
  }

  return notified;
}
}  // namespace data
}  // namespace cyber
}  // namespace apollo

#endif  // CYBER_DATA_DATA_DISPATCHER_H_
