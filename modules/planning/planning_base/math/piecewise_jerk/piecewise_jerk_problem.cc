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

#include "modules/planning/planning_base/math/piecewise_jerk/piecewise_jerk_problem.h"

#include <limits>
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <sys/stat.h>
#include <chrono>
#include <cstdint>

#include "cyber/common/log.h"
#include "modules/common/util/perf_trace_writer.h"
#include "modules/planning/planning_base/gflags/planning_gflags.h"

namespace apollo {
namespace planning {

namespace {
constexpr double kMaxVariableRange = 1.0e10;

uint32_t CscNonzeroCount(const csc* matrix) {
  if (matrix == nullptr) {
    return 0U;
  }
  const c_int count =
      matrix->nz >= 0
          ? matrix->nz
          : (matrix->p != nullptr ? matrix->p[matrix->n] : matrix->nzmax);
  if (count <= 0) {
    return 0U;
  }
  const auto max_value = std::numeric_limits<uint32_t>::max();
  return static_cast<uint64_t>(count) < static_cast<uint64_t>(max_value)
             ? static_cast<uint32_t>(count)
             : max_value;
}

#if defined(PROFILING)
uint32_t SecondsToTraceMicros(c_float seconds) {
  if (seconds <= 0.0) {
    return 0;
  }
  const double micros = static_cast<double>(seconds) * 1.0e6;
  const double max_value =
      static_cast<double>(std::numeric_limits<uint32_t>::max());
  return static_cast<uint32_t>(micros < max_value ? micros : max_value);
}
#endif


namespace qp_capture {

static constexpr const char* kDataRoot =
    "/apollo/data/scb_data";

static constexpr size_t kMaxQueue = 64;
static constexpr c_int kMaxNnz = 2000000;

// 使用与 Perf、Trace 一致的 MONOTONIC 时间
int64_t MonoNs() {
  timespec ts{};
  if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
    return -1;
  }
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
         ts.tv_nsec;
}

// 读取原有采集器的 SESSION_ID
bool GetSession(std::string* session) {
  std::ifstream in(
      std::string(kDataRoot) + "/.collect_active");

  if (!in || !std::getline(in, *session) ||
      session->empty() || session->size() > 100) {
    return false;
  }

  for (char c : *session) {
    if (!((c >= '0' && c <= '9') ||
          (c >= 'A' && c <= 'Z') ||
          (c >= 'a' && c <= 'z') ||
          c == '_' || c == '-')) {
      return false;
    }
  }
  return true;
}

struct SparseMatrix {
  c_int rows = 0;
  c_int cols = 0;
  std::vector<c_int> p;
  std::vector<c_int> i;
  std::vector<c_float> x;
};

bool CopySparse(const csc* src, SparseMatrix* dst) {
  if (!src || !src->p || !src->i || !src->x ||
      src->n <= 0 || src->m <= 0 ||
      src->n > 100000 || src->m > 100000) {
    return false;
  }

  const c_int nnz = src->p[src->n];

  if (nnz < 0 || nnz > kMaxNnz || src->p[0] != 0) {
    return false;
  }

  dst->rows = src->m;
  dst->cols = src->n;

  dst->p.assign(src->p, src->p + src->n + 1);
  dst->i.assign(src->i, src->i + nnz);
  dst->x.assign(src->x, src->x + nnz);

  return true;
}

// 每一次 QP 求解对应一条独立记录
struct Record {
  std::string session;
  uint64_t id = 0;
  uint64_t trace_id = 0;

  int pid = 0;
  int64_t tid = 0;
  int64_t solve_enter_ns = 0;
  int64_t solve_exit_ns = 0;

  c_int n = 0;
  c_int m = 0;
  c_int status = 0;
  c_int iter = 0;
  c_int rho_updates = 0;

  c_float pri_res = 0;
  c_float dua_res = 0;

  OSQPSettings settings{};

  SparseMatrix P;
  SparseMatrix A;

  std::vector<c_float> q;
  std::vector<c_float> l;
  std::vector<c_float> u;
};

template <typename T>
void WriteArray(std::ostream& out,
                const std::vector<T>& values) {
  out << "[";
  for (size_t j = 0; j < values.size(); ++j) {
    if (j != 0) out << ",";
    out << values[j];
  }
  out << "]";
}

void WriteSparse(std::ostream& out,
                 const SparseMatrix& matrix) {
  out << "{\"rows\":" << matrix.rows
      << ",\"cols\":" << matrix.cols
      << ",\"p\":";

  WriteArray(out, matrix.p);
  out << ",\"i\":";
  WriteArray(out, matrix.i);
  out << ",\"x\":";
  WriteArray(out, matrix.x);
  out << "}";
}

// 保存实际 OSQP 配置，不修改配置
void WriteSettings(std::ostream& out,
                   const OSQPSettings& s) {
  out << "{"
      << "\"rho\":" << s.rho
      << ",\"sigma\":" << s.sigma
      << ",\"alpha\":" << s.alpha
      << ",\"scaling\":" << s.scaling
      << ",\"adaptive_rho\":" << s.adaptive_rho
      << ",\"adaptive_rho_interval\":"
      << s.adaptive_rho_interval
      << ",\"adaptive_rho_tolerance\":"
      << s.adaptive_rho_tolerance
      << ",\"adaptive_rho_fraction\":"
      << s.adaptive_rho_fraction
      << ",\"max_iter\":" << s.max_iter
      << ",\"eps_abs\":" << s.eps_abs
      << ",\"eps_rel\":" << s.eps_rel
      << ",\"eps_prim_inf\":" << s.eps_prim_inf
      << ",\"eps_dual_inf\":" << s.eps_dual_inf
      << ",\"polish\":" << s.polish
      << ",\"polish_refine_iter\":"
      << s.polish_refine_iter
      << ",\"delta\":" << s.delta
      << ",\"verbose\":" << s.verbose
      << ",\"scaled_termination\":"
      << s.scaled_termination
      << ",\"check_termination\":"
      << s.check_termination
      << ",\"warm_start\":" << s.warm_start
      << ",\"linsys_solver\":"
      << static_cast<int>(s.linsys_solver)
      << ",\"time_limit\":" << s.time_limit
      << "}";
}

// 后台线程执行文件写入
bool WriteRecord(const Record& r,
                 const std::string& token) {
  const std::string dir =
      std::string(kDataRoot) + "/" + r.session +
      "/trace/qp_inputs";

  if (mkdir(dir.c_str(), 0755) != 0 &&
      errno != EEXIST) {
    return false;
  }

  const std::string filename =
      dir + "/qp_" +
      std::to_string(r.pid) + "_" + token + "_" +
      std::to_string(r.id) + ".json";

  const std::string temp = filename + ".tmp";

  std::ofstream out(temp, std::ios::binary);
  if (!out) return false;

  out << std::setprecision(17);

  out << "{"
      << "\"id\":" << r.id
      << ",\"trace_id\":" << r.trace_id
      << ",\"pid\":" << r.pid
      << ",\"tid\":" << r.tid
      << ",\"solve_enter_mono_ns\":"
      << r.solve_enter_ns
      << ",\"solve_exit_mono_ns\":"
      << r.solve_exit_ns
      << ",\"n\":" << r.n
      << ",\"m\":" << r.m
      << ",\"status\":" << r.status
      << ",\"iter\":" << r.iter
      << ",\"rho_updates\":" << r.rho_updates
      << ",\"pri_res\":" << r.pri_res
      << ",\"dua_res\":" << r.dua_res
      << ",\"settings\":";

  WriteSettings(out, r.settings);

  out << ",\"P\":";
  WriteSparse(out, r.P);

  out << ",\"A\":";
  WriteSparse(out, r.A);

  out << ",\"q\":";
  WriteArray(out, r.q);

  out << ",\"l\":";
  WriteArray(out, r.l);

  out << ",\"u\":";
  WriteArray(out, r.u);

  out << "}\n";
  out.flush();

  const bool success = out.good();
  out.close();

  if (!success ||
      std::rename(temp.c_str(), filename.c_str()) != 0) {
    std::remove(temp.c_str());
    return false;
  }

  return true;
}

// 有界异步队列，避免 Planning 等待磁盘写入
class Recorder {
 public:
  static Recorder& Instance() {
    static Recorder recorder;
    return recorder;
  }

  void Capture(
      const std::string& session,
      const OSQPData* data,
      const OSQPSettings* settings,
      const OSQPInfo* info,
      uint64_t trace_id,
      int64_t tid,
      int64_t begin_ns,
      int64_t end_ns) {

    if (!data || !settings || !info ||
        !data->P || !data->A ||
        !data->q || !data->l || !data->u ||
        data->n <= 0 || data->m <= 0 ||
        data->n > 100000 || data->m > 100000) {
      return;
    }

    Record r;

    r.session = session;
    r.id = next_id_.fetch_add(1) + 1;
    r.trace_id = trace_id;
    r.pid = static_cast<int>(getpid());
    r.tid = tid;
    r.solve_enter_ns = begin_ns;
    r.solve_exit_ns = end_ns;

    r.n = data->n;
    r.m = data->m;

    r.status = info->status_val;
    r.iter = info->iter;
    r.pri_res = info->pri_res;
    r.dua_res = info->dua_res;

#if EMBEDDED != 1
    r.rho_updates = info->rho_updates;
#endif

    r.settings = *settings;

    if (!CopySparse(data->P, &r.P) ||
        !CopySparse(data->A, &r.A)) {
      return;
    }

    r.q.assign(data->q, data->q + data->n);
    r.l.assign(data->l, data->l + data->m);
    r.u.assign(data->u, data->u + data->m);

    {
      std::lock_guard<std::mutex> lock(mutex_);

      if (queue_.size() >= kMaxQueue) {
        dropped_.fetch_add(1);
        return;
      }

      queue_.push_back(std::move(r));
    }

    cv_.notify_one();
  }

 private:
  Recorder()
      : token_(std::to_string(MonoNs())),
        worker_(&Recorder::Run, this) {}

  ~Recorder() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }

    cv_.notify_one();

    if (worker_.joinable()) {
      worker_.join();
    }
  }

  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;

  void Run() {
    while (true) {
      Record r;

      {
        std::unique_lock<std::mutex> lock(mutex_);

        cv_.wait(lock, [this]() {
          return stopping_ || !queue_.empty();
        });

        if (stopping_ && queue_.empty()) {
          break;
        }

        r = std::move(queue_.front());
        queue_.pop_front();
      }

      if (!WriteRecord(r, token_)) {
        failed_.fetch_add(1);
      }
    }
  }

  std::string token_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Record> queue_;

  bool stopping_ = false;

  std::atomic<uint64_t> next_id_{0};
  std::atomic<uint64_t> dropped_{0};
  std::atomic<uint64_t> failed_{0};

  std::thread worker_;
};

// 供 Optimize() 调用的只读入口
void Capture(
    const OSQPData* data,
    const OSQPSettings* settings,
    const OSQPInfo* info,
    uint64_t trace_id,
    int64_t tid,
    int64_t begin_ns,
    int64_t end_ns) {

  std::string session;

  if (!GetSession(&session)) {
    return;
  }

  Recorder::Instance().Capture(
      session, data, settings, info,
      trace_id, tid, begin_ns, end_ns);
}

}  // namespace qp_capture


}  // namespace

PiecewiseJerkProblem::PiecewiseJerkProblem(
    const size_t num_of_knots, const double delta_s,
    const std::array<double, 3>& x_init) {
  CHECK_GE(num_of_knots, 2U);
  num_of_knots_ = num_of_knots;

  x_init_ = x_init;

  delta_s_ = delta_s;

  x_bounds_.resize(num_of_knots_,
                   std::make_pair(-kMaxVariableRange, kMaxVariableRange));

  dx_bounds_.resize(num_of_knots_,
                    std::make_pair(-kMaxVariableRange, kMaxVariableRange));

  ddx_bounds_.resize(num_of_knots_,
                     std::make_pair(-kMaxVariableRange, kMaxVariableRange));

  weight_x_ref_vec_ = std::vector<double>(num_of_knots_, 0.0);
}

bool PiecewiseJerkProblem::FormulateProblem(OSQPData* data) {
  // calculate kernel
  std::vector<c_float> P_data;
  std::vector<c_int> P_indices;
  std::vector<c_int> P_indptr;
  CalculateKernel(&P_data, &P_indices, &P_indptr);

  // calculate affine constraints
  std::vector<c_float> A_data;
  std::vector<c_int> A_indices;
  std::vector<c_int> A_indptr;
  std::vector<c_float> lower_bounds;
  std::vector<c_float> upper_bounds;
  CalculateAffineConstraint(&A_data, &A_indices, &A_indptr, &lower_bounds,
                            &upper_bounds);

  // calculate offset
  std::vector<c_float> q;
  CalculateOffset(&q);

  CHECK_EQ(lower_bounds.size(), upper_bounds.size());

  size_t kernel_dim = 3 * num_of_knots_;
  size_t num_affine_constraint = lower_bounds.size();

  data->n = kernel_dim;
  data->m = num_affine_constraint;
  data->P = csc_matrix(kernel_dim, kernel_dim, P_data.size(), CopyData(P_data),
                       CopyData(P_indices), CopyData(P_indptr));
  data->q = CopyData(q);
  data->A =
      csc_matrix(num_affine_constraint, kernel_dim, A_data.size(),
                 CopyData(A_data), CopyData(A_indices), CopyData(A_indptr));
  data->l = CopyData(lower_bounds);
  data->u = CopyData(upper_bounds);

  return CheckLowUpperBound(lower_bounds, upper_bounds);
}

bool PiecewiseJerkProblem::Optimize(const int max_iter, uint64_t trace_id) {
  const int64_t linux_tid =
      static_cast<int64_t>(::syscall(SYS_gettid));
  const auto trace = [trace_id](const char* phase) {
    if (trace_id != 0) {
      APOLLO_TRACE_EVENT("planning", phase, trace_id, 0);
    }
  };
  // Metric events reuse proc_id as a compact uint32 payload.  They are emitted
  // immediately after solve_exit, so they do not inflate the measured OSQP
  // solve interval.  The analyzer associates them with the preceding solve
  // occurrence using trace_id, TID, timestamp, and event order.
  const auto trace_metric = [trace_id](const char* metric, uint32_t value) {
    if (trace_id != 0) {
      APOLLO_TRACE_EVENT("planning", metric, trace_id, value);
    }
  };

  OSQPData* data = reinterpret_cast<OSQPData*>(c_malloc(sizeof(OSQPData)));
  trace("piecewise_qp_formulate_enter");
  const bool formulate_failed = FormulateProblem(data);
  trace("piecewise_qp_formulate_exit");
  if (formulate_failed) {
    trace("piecewise_qp_cleanup_enter");
    FreeData(data);
    trace("piecewise_qp_cleanup_exit");
    return false;
  }

  trace("piecewise_qp_osqp_setup_enter");
  OSQPSettings* settings = SolverDefaultSettings();
  settings->max_iter = max_iter;
  OSQPWorkspace* osqp_work = nullptr;
  osqp_work = osqp_setup(data, settings);
  // osqp_setup(&osqp_work, data, settings);
  trace("piecewise_qp_osqp_setup_exit");

trace("piecewise_qp_osqp_solve_enter");

const int64_t qp_solve_enter_ns =
    qp_capture::MonoNs();

osqp_solve(osqp_work);

const int64_t qp_solve_exit_ns =
    qp_capture::MonoNs();

trace("piecewise_qp_osqp_solve_exit");
  const auto* info = osqp_work->info;
  const auto status = info->status_val;
  trace_metric("piecewise_qp_metric_iterations",
               static_cast<uint32_t>(info->iter));
  trace_metric("piecewise_qp_metric_status",
               static_cast<uint32_t>(static_cast<int32_t>(status)));
  trace_metric("piecewise_qp_metric_variables",
               static_cast<uint32_t>(data->n));
  trace_metric("piecewise_qp_metric_constraints",
               static_cast<uint32_t>(data->m));
  trace_metric("piecewise_qp_metric_p_nnz",
               CscNonzeroCount(data->P));
  trace_metric("piecewise_qp_metric_a_nnz",
               CscNonzeroCount(data->A));
  trace_metric("piecewise_qp_metric_max_iter",
               static_cast<uint32_t>(max_iter));
#if defined(PROFILING)
  trace_metric("piecewise_qp_metric_profiling", 1U);
  trace_metric("piecewise_qp_metric_setup_us",
               SecondsToTraceMicros(info->setup_time));
  trace_metric("piecewise_qp_metric_solve_us",
               SecondsToTraceMicros(info->solve_time));
  trace_metric("piecewise_qp_metric_run_us",
               SecondsToTraceMicros(info->run_time));
#else
  trace_metric("piecewise_qp_metric_profiling", 0U);
#endif
#if EMBEDDED != 1
  trace_metric("piecewise_qp_metric_rho_updates",
               static_cast<uint32_t>(info->rho_updates));
#endif

 // 只读采集 QP 输入，不修改求解结果
qp_capture::Capture(
    data,
    settings,
    info,
    trace_id,
    linux_tid,
    qp_solve_enter_ns,
    qp_solve_exit_ns);

  if (status < 0 || (status != 1 && status != 2)) {
    AERROR << "failed optimization status:\t" << osqp_work->info->status;
    trace("piecewise_qp_cleanup_enter");
    osqp_cleanup(osqp_work);
    FreeData(data);
    c_free(settings);
    trace("piecewise_qp_cleanup_exit");
    return false;
  } else if (osqp_work->solution == nullptr) {
    AERROR << "The solution from OSQP is nullptr";
    trace("piecewise_qp_cleanup_enter");
    osqp_cleanup(osqp_work);
    FreeData(data);
    c_free(settings);
    trace("piecewise_qp_cleanup_exit");
    return false;
  }

  // extract primal results
  trace("piecewise_qp_solution_extract_enter");
  x_.resize(num_of_knots_);
  dx_.resize(num_of_knots_);
  ddx_.resize(num_of_knots_);
  for (size_t i = 0; i < num_of_knots_; ++i) {
    x_.at(i) = osqp_work->solution->x[i] / scale_factor_[0];
    dx_.at(i) = osqp_work->solution->x[i + num_of_knots_] / scale_factor_[1];
    ddx_.at(i) =
        osqp_work->solution->x[i + 2 * num_of_knots_] / scale_factor_[2];
  }
  trace("piecewise_qp_solution_extract_exit");

  // Cleanup
  trace("piecewise_qp_cleanup_enter");
  osqp_cleanup(osqp_work);
  FreeData(data);
  c_free(settings);
  trace("piecewise_qp_cleanup_exit");
  return true;
}

void PiecewiseJerkProblem::CalculateAffineConstraint(
    std::vector<c_float>* A_data, std::vector<c_int>* A_indices,
    std::vector<c_int>* A_indptr, std::vector<c_float>* lower_bounds,
    std::vector<c_float>* upper_bounds) {
  // 3N params bounds on x, x', x''
  // 3(N-1) constraints on x, x', x''
  // 3 constraints on x_init_
  const int n = static_cast<int>(num_of_knots_);
  const int num_of_variables = 3 * n;
  const int num_of_constraints = num_of_variables + 3 * (n - 1) + 3;
  lower_bounds->resize(num_of_constraints);
  upper_bounds->resize(num_of_constraints);

  std::vector<std::vector<std::pair<c_int, c_float>>> variables(
      num_of_variables);

  int constraint_index = 0;
  // set x, x', x'' bounds
  for (int i = 0; i < num_of_variables; ++i) {
    if (i < n) {
      variables[i].emplace_back(constraint_index, 1.0);
      lower_bounds->at(constraint_index) =
          x_bounds_[i].first * scale_factor_[0];
      upper_bounds->at(constraint_index) =
          x_bounds_[i].second * scale_factor_[0];
    } else if (i < 2 * n) {
      variables[i].emplace_back(constraint_index, 1.0);

      lower_bounds->at(constraint_index) =
          dx_bounds_[i - n].first * scale_factor_[1];
      upper_bounds->at(constraint_index) =
          dx_bounds_[i - n].second * scale_factor_[1];
    } else {
      variables[i].emplace_back(constraint_index, 1.0);
      lower_bounds->at(constraint_index) =
          ddx_bounds_[i - 2 * n].first * scale_factor_[2];
      upper_bounds->at(constraint_index) =
          ddx_bounds_[i - 2 * n].second * scale_factor_[2];
    }
    ++constraint_index;
  }
  CHECK_EQ(constraint_index, num_of_variables);

  // x(i->i+1)''' = (x(i+1)'' - x(i)'') / delta_s
  for (int i = 0; i + 1 < n; ++i) {
    variables[2 * n + i].emplace_back(constraint_index, -1.0);
    variables[2 * n + i + 1].emplace_back(constraint_index, 1.0);
    lower_bounds->at(constraint_index) =
        dddx_bound_.first * delta_s_ * scale_factor_[2];
    upper_bounds->at(constraint_index) =
        dddx_bound_.second * delta_s_ * scale_factor_[2];
    ++constraint_index;
  }

  // x(i+1)' - x(i)' - 0.5 * delta_s * x(i)'' - 0.5 * delta_s * x(i+1)'' = 0
  for (int i = 0; i + 1 < n; ++i) {
    variables[n + i].emplace_back(constraint_index, -1.0 * scale_factor_[2]);
    variables[n + i + 1].emplace_back(constraint_index, 1.0 * scale_factor_[2]);
    variables[2 * n + i].emplace_back(constraint_index,
                                      -0.5 * delta_s_ * scale_factor_[1]);
    variables[2 * n + i + 1].emplace_back(constraint_index,
                                          -0.5 * delta_s_ * scale_factor_[1]);
    lower_bounds->at(constraint_index) = 0.0;
    upper_bounds->at(constraint_index) = 0.0;
    ++constraint_index;
  }

  // x(i+1) - x(i) - delta_s * x(i)'
  // - 1/3 * delta_s^2 * x(i)'' - 1/6 * delta_s^2 * x(i+1)''
  auto delta_s_sq_ = delta_s_ * delta_s_;
  for (int i = 0; i + 1 < n; ++i) {
    variables[i].emplace_back(constraint_index,
                              -1.0 * scale_factor_[1] * scale_factor_[2]);
    variables[i + 1].emplace_back(constraint_index,
                                  1.0 * scale_factor_[1] * scale_factor_[2]);
    variables[n + i].emplace_back(
        constraint_index, -delta_s_ * scale_factor_[0] * scale_factor_[2]);
    variables[2 * n + i].emplace_back(
        constraint_index,
        -delta_s_sq_ / 3.0 * scale_factor_[0] * scale_factor_[1]);
    variables[2 * n + i + 1].emplace_back(
        constraint_index,
        -delta_s_sq_ / 6.0 * scale_factor_[0] * scale_factor_[1]);

    lower_bounds->at(constraint_index) = 0.0;
    upper_bounds->at(constraint_index) = 0.0;
    ++constraint_index;
  }

  // constrain on x_init
  variables[0].emplace_back(constraint_index, 1.0);
  lower_bounds->at(constraint_index) = x_init_[0] * scale_factor_[0];
  upper_bounds->at(constraint_index) = x_init_[0] * scale_factor_[0];
  ++constraint_index;

  variables[n].emplace_back(constraint_index, 1.0);
  lower_bounds->at(constraint_index) = x_init_[1] * scale_factor_[1];
  upper_bounds->at(constraint_index) = x_init_[1] * scale_factor_[1];
  ++constraint_index;

  variables[2 * n].emplace_back(constraint_index, 1.0);
  lower_bounds->at(constraint_index) = x_init_[2] * scale_factor_[2];
  upper_bounds->at(constraint_index) = x_init_[2] * scale_factor_[2];
  ++constraint_index;

  CHECK_EQ(constraint_index, num_of_constraints);

  int ind_p = 0;
  for (int i = 0; i < num_of_variables; ++i) {
    A_indptr->push_back(ind_p);
    for (const auto& variable_nz : variables[i]) {
      // coefficient
      A_data->push_back(variable_nz.second);

      // constraint index
      A_indices->push_back(variable_nz.first);
      ++ind_p;
    }
  }
  // We indeed need this line because of
  // https://github.com/oxfordcontrol/osqp/blob/master/src/cs.c#L255
  A_indptr->push_back(ind_p);
}

OSQPSettings* PiecewiseJerkProblem::SolverDefaultSettings() {
  // Define Solver default settings
  OSQPSettings* settings =
      reinterpret_cast<OSQPSettings*>(c_malloc(sizeof(OSQPSettings)));
  osqp_set_default_settings(settings);
  settings->polish = true;
  settings->verbose = FLAGS_enable_osqp_debug;
  settings->scaled_termination = true;
  return settings;
}

void PiecewiseJerkProblem::set_x_bounds(
    std::vector<std::pair<double, double>> x_bounds) {
  CHECK_EQ(x_bounds.size(), num_of_knots_);
  x_bounds_ = std::move(x_bounds);
}

void PiecewiseJerkProblem::set_dx_bounds(
    std::vector<std::pair<double, double>> dx_bounds) {
  CHECK_EQ(dx_bounds.size(), num_of_knots_);
  dx_bounds_ = std::move(dx_bounds);
}

void PiecewiseJerkProblem::set_ddx_bounds(
    std::vector<std::pair<double, double>> ddx_bounds) {
  CHECK_EQ(ddx_bounds.size(), num_of_knots_);
  ddx_bounds_ = std::move(ddx_bounds);
}

void PiecewiseJerkProblem::set_x_bounds(const double x_lower_bound,
                                        const double x_upper_bound) {
  for (auto& x : x_bounds_) {
    x.first = x_lower_bound;
    x.second = x_upper_bound;
  }
}

void PiecewiseJerkProblem::set_dx_bounds(const double dx_lower_bound,
                                         const double dx_upper_bound) {
  for (auto& x : dx_bounds_) {
    x.first = dx_lower_bound;
    x.second = dx_upper_bound;
  }
}

void PiecewiseJerkProblem::set_ddx_bounds(const double ddx_lower_bound,
                                          const double ddx_upper_bound) {
  for (auto& x : ddx_bounds_) {
    x.first = ddx_lower_bound;
    x.second = ddx_upper_bound;
  }
}

void PiecewiseJerkProblem::set_x_ref(const double weight_x_ref,
                                     std::vector<double> x_ref) {
  CHECK_EQ(x_ref.size(), num_of_knots_);
  weight_x_ref_ = weight_x_ref;
  // set uniform weighting
  weight_x_ref_vec_ = std::vector<double>(num_of_knots_, weight_x_ref);
  x_ref_ = std::move(x_ref);
  has_x_ref_ = true;
}

void PiecewiseJerkProblem::set_x_ref(std::vector<double> weight_x_ref_vec,
                                     std::vector<double> x_ref) {
  CHECK_EQ(x_ref.size(), num_of_knots_);
  CHECK_EQ(weight_x_ref_vec.size(), num_of_knots_);
  // set piecewise weighting
  weight_x_ref_vec_ = std::move(weight_x_ref_vec);
  x_ref_ = std::move(x_ref);
  has_x_ref_ = true;
}

void PiecewiseJerkProblem::set_towing_x_ref(const double weight_towing_x_ref,
                                            std::vector<double> towing_x_ref) {
  CHECK_EQ(towing_x_ref.size(), num_of_knots_);
  weight_towing_x_ref_vec_ =
      std::vector<double>(num_of_knots_, weight_towing_x_ref);
  towing_x_ref_ = std::move(towing_x_ref);
  has_towing_x_ref_ = true;
}

void PiecewiseJerkProblem::set_towing_x_ref(
    std::vector<double> weight_towing_x_ref_vec,
    std::vector<double> towing_x_ref) {
  CHECK_EQ(towing_x_ref.size(), num_of_knots_);
  CHECK_EQ(weight_towing_x_ref_vec.size(), num_of_knots_);
  weight_towing_x_ref_vec_ = std::move(weight_towing_x_ref_vec);
  towing_x_ref_ = std::move(towing_x_ref);
  has_towing_x_ref_ = true;
}

void PiecewiseJerkProblem::set_end_state_ref(
    const std::array<double, 3>& weight_end_state,
    const std::array<double, 3>& end_state_ref) {
  weight_end_state_ = weight_end_state;
  end_state_ref_ = end_state_ref;
  has_end_state_ref_ = true;
}

void PiecewiseJerkProblem::FreeData(OSQPData* data) {
  delete[] data->q;
  delete[] data->l;
  delete[] data->u;

  delete[] data->P->i;
  delete[] data->P->p;
  delete[] data->P->x;

  delete[] data->A->i;
  delete[] data->A->p;
  delete[] data->A->x;
}

bool PiecewiseJerkProblem::CheckLowUpperBound(
    const std::vector<c_float>& lower, const std::vector<c_float>& upper) {
  for (size_t i = 0; i < lower.size(); i++) {
    if (lower[i] > upper[i]) {
      return true;
    }
  }
  return false;
}

}  // namespace planning
}  // namespace apollo
