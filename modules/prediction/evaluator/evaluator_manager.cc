/******************************************************************************
 * Copyright 2017 The Apollo Authors. All Rights Reserved.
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

#include "modules/prediction/evaluator/evaluator_manager.h"

#include <algorithm>
#include <string>

#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/common/util/perf_trace_writer.h"
#include "modules/prediction/common/feature_output.h"
#include "modules/prediction/common/prediction_constants.h"
#include "modules/prediction/common/prediction_ftrace.h"
#include "modules/prediction/common/prediction_gflags.h"
#include "modules/prediction/common/prediction_system_gflags.h"
#include "modules/prediction/common/prediction_thread_pool.h"
#include "modules/prediction/common/prediction_trace_context.h"
#include "modules/prediction/container/container_manager.h"
#include "modules/prediction/container/obstacles/obstacles_container.h"
#include "modules/prediction/evaluator/cyclist/cyclist_keep_lane_evaluator.h"
#include "modules/prediction/evaluator/vehicle/cost_evaluator.h"
#include "modules/prediction/evaluator/vehicle/cruise_mlp_evaluator.h"
#include "modules/prediction/evaluator/vehicle/junction_map_evaluator.h"
#include "modules/prediction/evaluator/vehicle/junction_mlp_evaluator.h"
#include "modules/prediction/evaluator/vehicle/lane_aggregating_evaluator.h"
#include "modules/prediction/evaluator/vehicle/lane_scanning_evaluator.h"
#include "modules/prediction/evaluator/vehicle/mlp_evaluator.h"
#include "modules/prediction/evaluator/vehicle/semantic_lstm_evaluator.h"
#include "modules/prediction/evaluator/vehicle/jointly_prediction_planning_evaluator.h"
#include "modules/prediction/evaluator/vehicle/vectornet_evaluator.h"
#include "modules/prediction/evaluator/vehicle/multi_agent_evaluator.h"

namespace apollo {
namespace prediction {

using apollo::perception::PerceptionObstacle;
using IdObstacleListMap = std::unordered_map<int, std::list<Obstacle*>>;

namespace {

struct ModelTracePhases {
  const char* enter;
  const char* exit;
};

ModelTracePhases TracePhasesForEvaluator(Evaluator* evaluator) {
  const std::string name = evaluator->GetName();
  if (name == "SEMANTIC_LSTM_EVALUATOR") {
    return {"model_semantic_lstm_enter", "model_semantic_lstm_exit"};
  }
  if (name == "CRUISE_MLP_EVALUATOR") {
    return {"model_cruise_mlp_enter", "model_cruise_mlp_exit"};
  }
  if (name == "JUNCTION_MLP_EVALUATOR") {
    return {"model_junction_mlp_enter", "model_junction_mlp_exit"};
  }
  if (name == "JUNCTION_MAP_EVALUATOR") {
    return {"model_junction_map_enter", "model_junction_map_exit"};
  }
  if (name == "VECTORNET_EVALUATOR") {
    return {"model_vectornet_enter", "model_vectornet_exit"};
  }
  if (name == "MULTI_AGENT_EVALUATOR") {
    return {"model_multi_agent_enter", "model_multi_agent_exit"};
  }
  if (name == "JOINTLY_PREDICTION_PLANNING_EVALUATOR") {
    return {"model_jointly_prediction_planning_enter",
            "model_jointly_prediction_planning_exit"};
  }
  if (name == "LANE_SCANNING_EVALUATOR") {
    return {"model_lane_scanning_enter", "model_lane_scanning_exit"};
  }
  if (name == "LANE_AGGREGATING_EVALUATOR") {
    return {"model_lane_aggregating_enter", "model_lane_aggregating_exit"};
  }
  if (name == "MLP_EVALUATOR") {
    return {"model_mlp_enter", "model_mlp_exit"};
  }
  if (name == "CYCLIST_KEEP_LANE_EVALUATOR") {
    return {"model_cyclist_keep_lane_enter", "model_cyclist_keep_lane_exit"};
  }
  return {"model_other_enter", "model_other_exit"};
}

bool EvaluateWithTrace(Evaluator* evaluator, Obstacle* obstacle,
                       ObstaclesContainer* obstacles_container,
                       uint64_t trace_id) {
  ScopedPredictionTraceContext context(trace_id,
                                       NextPredictionModelCallId());
  const auto phases = TracePhasesForEvaluator(evaluator);
  ScopedPredictionTracePhase phase(phases.enter, phases.exit);
  return evaluator->Evaluate(obstacle, obstacles_container);
}

bool EvaluateWithTrace(Evaluator* evaluator, Obstacle* obstacle,
                       ObstaclesContainer* obstacles_container,
                       std::vector<Obstacle*> dynamic_env,
                       uint64_t trace_id) {
  ScopedPredictionTraceContext context(trace_id,
                                       NextPredictionModelCallId());
  const auto phases = TracePhasesForEvaluator(evaluator);
  ScopedPredictionTracePhase phase(phases.enter, phases.exit);
  return evaluator->Evaluate(obstacle, obstacles_container, dynamic_env);
}

bool EvaluateWithTrace(Evaluator* evaluator,
                       const ADCTrajectoryContainer* adc_trajectory_container,
                       Obstacle* obstacle,
                       ObstaclesContainer* obstacles_container,
                       uint64_t trace_id) {
  ScopedPredictionTraceContext context(trace_id,
                                       NextPredictionModelCallId());
  const auto phases = TracePhasesForEvaluator(evaluator);
  ScopedPredictionTracePhase phase(phases.enter, phases.exit);
  return evaluator->Evaluate(adc_trajectory_container, obstacle,
                             obstacles_container);
}

bool IsTrainable(const Feature& feature) {
  if (feature.id() == FLAGS_ego_vehicle_id) {
    return false;
  }
  if (feature.priority().priority() == ObstaclePriority::IGNORE ||
      feature.is_still() || feature.type() != PerceptionObstacle::VEHICLE) {
    return false;
  }
  return true;
}

bool IsNewlyStill(const Obstacle* obstacle) {
  if (obstacle->history_size() == 0 ||
      !obstacle->latest_feature().is_still()) {
    return false;
  }
  return obstacle->history_size() < 2 ||
         !obstacle->feature(1).is_still();
}

void GroupObstaclesByObstacleIds(ObstaclesContainer* const obstacles_container,
                                 IdObstacleListMap* const id_obstacle_map) {
  int caution_thread_idx = 0;
  for (int obstacle_id :
       obstacles_container->curr_frame_considered_obstacle_ids()) {
    Obstacle* obstacle_ptr = obstacles_container->GetObstacle(obstacle_id);
    if (obstacle_ptr == nullptr) {
      AERROR << "Null obstacle [" << obstacle_id << "] found";
      continue;
    }
    if (obstacle_ptr->IsStill()) {
      ADEBUG << "Ignore still obstacle [" << obstacle_id << "]";
      if (IsNewlyStill(obstacle_ptr)) {
        AINFO << "Ignore still obstacle [" << obstacle_id << "]";
      }
      continue;
    }
    const Feature& feature = obstacle_ptr->latest_feature();
    if (feature.priority().priority() == ObstaclePriority::IGNORE) {
      ADEBUG << "Skip ignored obstacle [" << obstacle_id << "]";
      continue;
    } else if (feature.priority().priority() == ObstaclePriority::CAUTION) {
      caution_thread_idx = caution_thread_idx % FLAGS_max_caution_thread_num;
      (*id_obstacle_map)[caution_thread_idx].push_back(obstacle_ptr);
      ADEBUG << "Cautioned obstacle [" << obstacle_id << "] for thread"
             << caution_thread_idx;
      ++caution_thread_idx;
    } else {
      int normal_thread_num =
          FLAGS_max_thread_num - FLAGS_max_caution_thread_num;
      int id_mod =
          obstacle_id % normal_thread_num + FLAGS_max_caution_thread_num;
      (*id_obstacle_map)[id_mod].push_back(obstacle_ptr);
      ADEBUG << "Normal obstacle [" << obstacle_id << "] for thread" << id_mod;
    }
  }
}

}  // namespace

EvaluatorManager::EvaluatorManager() {}

void EvaluatorManager::RegisterEvaluators() {
  RegisterEvaluator(ObstacleConf::MLP_EVALUATOR);
  RegisterEvaluator(ObstacleConf::COST_EVALUATOR);
  RegisterEvaluator(ObstacleConf::CRUISE_MLP_EVALUATOR);
  RegisterEvaluator(ObstacleConf::JUNCTION_MLP_EVALUATOR);
  RegisterEvaluator(ObstacleConf::CYCLIST_KEEP_LANE_EVALUATOR);
  RegisterEvaluator(ObstacleConf::LANE_SCANNING_EVALUATOR);
  RegisterEvaluator(ObstacleConf::LANE_AGGREGATING_EVALUATOR);
  RegisterEvaluator(ObstacleConf::JUNCTION_MAP_EVALUATOR);
  if (!FLAGS_enable_multi_agent_pedestrian_evaluator) {
    RegisterEvaluator(ObstacleConf::SEMANTIC_LSTM_EVALUATOR);
  }
  if (!FLAGS_enable_multi_agent_vehicle_evaluator) {
    RegisterEvaluator(ObstacleConf::JOINTLY_PREDICTION_PLANNING_EVALUATOR);
    RegisterEvaluator(ObstacleConf::VECTORNET_EVALUATOR);
  }
  if (FLAGS_enable_multi_agent_pedestrian_evaluator ||
      FLAGS_enable_multi_agent_vehicle_evaluator) {
    RegisterEvaluator(ObstacleConf::MULTI_AGENT_EVALUATOR);
  }
}

void EvaluatorManager::Init(const PredictionConf& config) {
  if (FLAGS_enable_semantic_map) {
    semantic_map_.reset(new SemanticMap());
    semantic_map_->Init();
    AINFO << "Init SemanticMap instance.";
  } else {
    AINFO << "SemanticMap is not enabled.";
  }

  RegisterEvaluators();

  for (const auto& obstacle_conf : config.obstacle_conf()) {
    if (!obstacle_conf.has_obstacle_type()) {
      AERROR << "Obstacle config [" << obstacle_conf.ShortDebugString()
             << "] has not defined obstacle type.";
      continue;
    }

    if (!obstacle_conf.has_evaluator_type()) {
      ADEBUG << "Obstacle config [" << obstacle_conf.ShortDebugString()
             << "] has not defined evaluator type.";
      continue;
    }

    if (obstacle_conf.has_obstacle_status()) {
      switch (obstacle_conf.obstacle_type()) {
        case PerceptionObstacle::VEHICLE: {
          if (obstacle_conf.obstacle_status() == ObstacleConf::ON_LANE) {
            if (obstacle_conf.priority_type() == ObstaclePriority::CAUTION) {
              vehicle_on_lane_caution_evaluator_ =
                  obstacle_conf.evaluator_type();
            } else {
              vehicle_on_lane_evaluator_ = obstacle_conf.evaluator_type();
            }
          }
          if (obstacle_conf.obstacle_status() == ObstacleConf::IN_JUNCTION) {
            if (obstacle_conf.priority_type() == ObstaclePriority::CAUTION) {
              vehicle_in_junction_caution_evaluator_ =
                  obstacle_conf.evaluator_type();
            } else {
              vehicle_in_junction_evaluator_ = obstacle_conf.evaluator_type();
            }
          }
          break;
        }
        case PerceptionObstacle::BICYCLE: {
          if (obstacle_conf.obstacle_status() == ObstacleConf::ON_LANE) {
            cyclist_on_lane_evaluator_ = obstacle_conf.evaluator_type();
          }
          break;
        }
        case PerceptionObstacle::PEDESTRIAN: {
          if (FLAGS_prediction_offline_mode ==
                  PredictionConstants::kDumpDataForLearning ||
              obstacle_conf.priority_type() == ObstaclePriority::CAUTION) {
            pedestrian_evaluator_ = obstacle_conf.evaluator_type();
            break;
          }
        }
        case PerceptionObstacle::UNKNOWN: {
          if (obstacle_conf.obstacle_status() == ObstacleConf::ON_LANE) {
            default_on_lane_evaluator_ = obstacle_conf.evaluator_type();
          }
          break;
        }
        default: {
          break;
        }
      }
    } else if (obstacle_conf.has_interactive_tag()) {
      interaction_evaluator_ = obstacle_conf.evaluator_type();
    }
  }

  AINFO << "Defined vehicle on lane obstacle evaluator ["
        << vehicle_on_lane_evaluator_ << "]";
  AINFO << "Defined cyclist on lane obstacle evaluator ["
        << cyclist_on_lane_evaluator_ << "]";
  AINFO << "Defined default on lane obstacle evaluator ["
        << default_on_lane_evaluator_ << "]";
}

Evaluator* EvaluatorManager::GetEvaluator(
    const ObstacleConf::EvaluatorType& type) {
  auto it = evaluators_.find(type);
  return it != evaluators_.end() ? it->second.get() : nullptr;
}

void EvaluatorManager::Run(
    const ADCTrajectoryContainer* adc_trajectory_container,
    ObstaclesContainer* obstacles_container, uint64_t trace_id) {
  PredictionTraceContext run_context;
  run_context.trace_id = trace_id;
  run_context.session_token =
      apollo::common::util::PerfTraceWriter::Instance().CaptureSessionToken();
  run_context.frame_instance_id = run_context.session_token != 0 ?
      NextPredictionWorkerId() : 0;
  run_context.task_id = 0;
  run_context.group_id = -1;
  run_context.obstacle_id = -1;
  run_context.model_call_id = 0;
  run_context.inference_id = 0;
  ScopedPredictionTraceContext run_scope(run_context);
  ScopedPredictionWorkerPhase run_phase("evaluator_run_begin", "evaluator_run_end");
  if (FLAGS_enable_semantic_map ||
      FLAGS_prediction_offline_mode == PredictionConstants::kDumpFrameEnv) {
    size_t max_num_frame = 10;
    if (FLAGS_prediction_offline_mode == PredictionConstants::kDumpFrameEnv) {
      max_num_frame = 20;
    }
    APOLLO_TRACE_EVENT("prediction", "semantic_map_prepare_enter", trace_id,
                       0);
    BuildObstacleIdHistoryMap(obstacles_container, max_num_frame);
    DumpCurrentFrameEnv(obstacles_container);
    APOLLO_TRACE_EVENT("prediction", "semantic_map_prepare_exit", trace_id,
                       0);
    if (FLAGS_prediction_offline_mode == PredictionConstants::kDumpFrameEnv) {
      return;
    }
    APOLLO_TRACE_EVENT("prediction", "semantic_map_run_enter", trace_id, 0);
    semantic_map_->RunCurrFrame(obstacle_id_history_map_, trace_id);
    APOLLO_TRACE_EVENT("prediction", "semantic_map_run_exit", trace_id, 0);
  }

  std::vector<Obstacle*> dynamic_env;

  if (FLAGS_enable_multi_agent_pedestrian_evaluator || 
    FLAGS_enable_multi_agent_vehicle_evaluator) {
    auto start_time_multi = std::chrono::system_clock::now();
    EvaluateMultiObstacle(adc_trajectory_container, obstacles_container,
                          trace_id);
    auto end_time_multi = std::chrono::system_clock::now();
    std::chrono::duration<double> time_cost_multi =
        end_time_multi - start_time_multi;
    AINFO << "multi agents evaluator used time: "
          << time_cost_multi.count() * 1000 << " ms.";
  }

  if (FLAGS_enable_multi_thread) {
    APOLLO_TRACE_EVENT("prediction", "thread_pool_run_enter", trace_id, 0);
    IdObstacleListMap id_obstacle_map;
    {
      ScopedPredictionWorkerPhase grouping("grouping_begin", "grouping_end");
      GroupObstaclesByObstacleIds(obstacles_container, &id_obstacle_map);
    }
    ScopedPredictionWorkerPhase pool_phase("thread_pool_run_begin", "thread_pool_run_end");
    PredictionThreadPool::ForEach(
        id_obstacle_map.begin(), id_obstacle_map.end(),
        [&](IdObstacleListMap::iterator::value_type& obstacles_iter) {
          auto evaluate_group = [&]() {
            ScopedPredictionWorkerPhase group_phase("group_begin", "group_end");
            for (auto obstacle_ptr : obstacles_iter.second) {
              EvaluateObstacle(adc_trajectory_container, obstacle_ptr,
                              obstacles_container, dynamic_env, trace_id);
            }
          };
          if (PredictionFtraceReady()) {
            PredictionCruiseFtraceRun(
                CruiseFtracePoint::kWorker, nullptr,
                [](void* context) {
                  (*static_cast<decltype(evaluate_group)*>(context))();
                }, &evaluate_group);
          } else {
            evaluate_group();
          }
        }, [](IdObstacleListMap::iterator::value_type& group) {
          auto context = MutablePredictionTraceContext();
          context.group_id = group.first;
          if (context.session_token != 0) {
            context.task_id = NextPredictionWorkerId();
          }
          for (auto* obstacle : group.second) {
            context.obstacle_id = obstacle->id();
            WritePredictionWorkerEvent(context, "group_member");
          }
          context.obstacle_id = -1;
          return context;
        });
    APOLLO_TRACE_EVENT("prediction", "thread_pool_run_exit", trace_id, 0);
  } else {
    for (int id : obstacles_container->curr_frame_considered_obstacle_ids()) {
      Obstacle* obstacle = obstacles_container->GetObstacle(id);

      if (obstacle == nullptr) {
        continue;
      }
      if (obstacle->IsStill()) {
        ADEBUG << "Ignore still obstacle [" << id << "] in evaluator_manager";
        if (IsNewlyStill(obstacle)) {
          AINFO << "Ignore still obstacle [" << id << "] in evaluator_manager";
        }
        continue;
      }

      EvaluateObstacle(adc_trajectory_container, obstacle,
                      obstacles_container, dynamic_env, trace_id);
    }
  }
}

void EvaluatorManager::EvaluateObstacle(
    const ADCTrajectoryContainer* adc_trajectory_container,
    Obstacle* obstacle,
    ObstaclesContainer* obstacles_container,
    std::vector<Obstacle*> dynamic_env, uint64_t trace_id) {
  auto obstacle_context = MutablePredictionTraceContext();
  obstacle_context.obstacle_id = obstacle->id();
  ScopedPredictionTraceContext obstacle_scope(obstacle_context);
  ScopedPredictionWorkerPhase obstacle_phase("obstacle_begin", "obstacle_end");
  Evaluator* evaluator = nullptr;
  // Select different evaluators depending on the obstacle's type.
  switch (obstacle->type()) {
    case PerceptionObstacle::VEHICLE: {
      if (FLAGS_enable_multi_agent_vehicle_evaluator) {
        AINFO << "The vehicles are evaluated by multi agent evaluator!";
        break;
      }
      if (obstacle->IsCaution() && !obstacle->IsSlow()) {
        if (obstacle->IsInteractiveObstacle()) {
          evaluator = GetEvaluator(interaction_evaluator_);
        } else if (obstacle->IsNearJunction()) {
          evaluator = GetEvaluator(vehicle_in_junction_caution_evaluator_);
        } else if (obstacle->IsOnLane()) {
          evaluator = GetEvaluator(vehicle_on_lane_caution_evaluator_);
        } else {
          evaluator = GetEvaluator(vehicle_default_caution_evaluator_);
        }
        CHECK_NOTNULL(evaluator);
        AINFO << "Caution Obstacle: id=" << obstacle->id()
              << " type=VEHICLE evaluator=" << evaluator->GetName();
        // Evaluate and break if success
        if (evaluator->GetName() == "JOINTLY_PREDICTION_PLANNING_EVALUATOR") {
          if (EvaluateWithTrace(evaluator, adc_trajectory_container, obstacle,
                                obstacles_container, trace_id)) {
            break;
          } else {
            AERROR << "Obstacle: " << obstacle->id()
                  << " interaction evaluator failed,"
                  << " downgrade to normal level!";
          }
        } else {
          if (EvaluateWithTrace(evaluator, obstacle, obstacles_container,
                                trace_id)) {
            break;
          } else {
            AERROR << "Obstacle: " << obstacle->id()
                  << " caution evaluator failed, downgrade to normal level!";
          }
        }
      }

      // if obstacle is not caution or caution_evaluator run failed
      if (obstacle->HasJunctionFeatureWithExits() &&
          !obstacle->IsCloseToJunctionExit()) {
        evaluator = GetEvaluator(vehicle_in_junction_evaluator_);
      } else if (obstacle->IsOnLane()) {
        evaluator = GetEvaluator(vehicle_on_lane_evaluator_);
      } else {
        AINFO << "Obstacle: " << obstacle->id()
               << " is neither on lane, nor in junction. Skip evaluating.";
        break;
      }
      AINFO << "Normal Obstacle: id=" << obstacle->id()
            << " type=VEHICLE evaluator=" << evaluator->GetName();
      CHECK_NOTNULL(evaluator);
      if (evaluator->GetName() == "LANE_SCANNING_EVALUATOR") {
        EvaluateWithTrace(evaluator, obstacle, obstacles_container,
                          dynamic_env, trace_id);
      } else {
        EvaluateWithTrace(evaluator, obstacle, obstacles_container, trace_id);
      }
      break;
    }
    case PerceptionObstacle::BICYCLE: {
      if (obstacle->IsOnLane()) {
        evaluator = GetEvaluator(cyclist_on_lane_evaluator_);
        CHECK_NOTNULL(evaluator);
        AINFO << "Normal Obstacle: id=" << obstacle->id()
              << " type=BICYCLE evaluator=" << evaluator->GetName();
        EvaluateWithTrace(evaluator, obstacle, obstacles_container, trace_id);
      }
      break;
    }
    case PerceptionObstacle::PEDESTRIAN: {
      if (FLAGS_prediction_offline_mode ==
              PredictionConstants::kDumpDataForLearning ||
              (!FLAGS_enable_multi_agent_pedestrian_evaluator &&
              obstacle->latest_feature().priority().priority() ==
              ObstaclePriority::CAUTION)) {
        evaluator = GetEvaluator(pedestrian_evaluator_);
        CHECK_NOTNULL(evaluator);
        auto start_time_inference = std::chrono::system_clock::now();
        EvaluateWithTrace(evaluator, obstacle, obstacles_container, trace_id);
        auto end_time_inference = std::chrono::system_clock::now();
        std::chrono::duration<double> time_cost_lstm =
            end_time_inference - start_time_inference;
        AINFO << "Caution Obstacle: id=" << obstacle->id()
              << " type=PEDESTRIAN evaluator=SEMANTIC_LSTM_EVALUATOR"
              << " time=" << time_cost_lstm.count() * 1000 << " ms.";
        break;
      }
    }
    default: {
      if (obstacle->IsOnLane()) {
        evaluator = GetEvaluator(default_on_lane_evaluator_);
        CHECK_NOTNULL(evaluator);
        AINFO << "Caution Obstacle: id=" << obstacle->id()
              << " type=UNKNOWN or UNKNOWN_MOVABLE or UNKNOWN_UNMOVABLE ,";
        EvaluateWithTrace(evaluator, obstacle, obstacles_container, trace_id);
      }
      break;
    }
  }
}

void EvaluatorManager::EvaluateMultiObstacle(
    const ADCTrajectoryContainer* adc_trajectory_container,
    ObstaclesContainer* obstacles_container, uint64_t trace_id) {
  Evaluator* evaluator = nullptr;
  evaluator = GetEvaluator(multi_agent_evaluator_);
  CHECK_NOTNULL(evaluator);
  std::vector<int> obs_ids = obstacles_container->curr_frame_considered_obstacle_ids();

  // 1. Evaluate the pedestrain
  if (FLAGS_enable_multi_agent_pedestrian_evaluator) {
    for (int id : obs_ids) {
      Obstacle* obstacle = obstacles_container->GetObstacle(id);
      // whether the pedestrian exsit in the conside obstacle list
      if (obstacle->type() == perception::PerceptionObstacle::PEDESTRIAN &&
          !obstacle->IsStill()) {
        EvaluateWithTrace(evaluator, adc_trajectory_container, obstacle,
                          obstacles_container, trace_id);
        AINFO << "Succeed to run multi agent pedestrian evaluator!";
        break;
      }
    }
  }

  // 2. Evaluate the vechicle
  if (FLAGS_enable_multi_agent_vehicle_evaluator) {
    for (int id : obs_ids) {
      Obstacle* obstacle = obstacles_container->GetObstacle(id);
      // whether the vehicle exsit in the conside obstacle list
      if (obstacle->type() == perception::PerceptionObstacle::VEHICLE &&
          !obstacle->IsStill()) {
        EvaluateWithTrace(evaluator, adc_trajectory_container, obstacle,
                          obstacles_container, trace_id);
        AINFO << "Succeed to run multi agent vehicle evaluator!";
        break;
      }
    }
  }
}

void EvaluatorManager::EvaluateObstacle(
    Obstacle* obstacle, ObstaclesContainer* obstacles_container) {
  std::vector<Obstacle*> dummy_dynamic_env;
  ADCTrajectoryContainer* adc_trajectory_container = nullptr;
  EvaluateObstacle(adc_trajectory_container, obstacle,
                   obstacles_container, dummy_dynamic_env);
}

void EvaluatorManager::BuildObstacleIdHistoryMap(
    ObstaclesContainer* obstacles_container, size_t max_num_frame) {
  obstacle_id_history_map_.clear();
  std::vector<int> obstacle_ids =
      obstacles_container->curr_frame_movable_obstacle_ids();
  obstacle_ids.push_back(FLAGS_ego_vehicle_id);
  for (int id : obstacle_ids) {
    Obstacle* obstacle = obstacles_container->GetObstacle(id);
    if (obstacle == nullptr || obstacle->history_size() == 0) {
      continue;
    }
    size_t num_frames = std::min(max_num_frame, obstacle->history_size());
    for (size_t i = 0; i < num_frames; ++i) {
      const Feature& obstacle_feature = obstacle->feature(i);
      Feature feature;
      feature.set_id(obstacle_feature.id());
      feature.set_timestamp(obstacle_feature.timestamp());
      feature.set_type(obstacle_feature.type());
      feature.mutable_position()->CopyFrom(obstacle_feature.position());
      feature.set_theta(obstacle_feature.velocity_heading());
      feature.mutable_interactive_tag()->CopyFrom(
          obstacle_feature.interactive_tag());
      feature.mutable_priority()->CopyFrom(obstacle_feature.priority());

      if (obstacle_feature.id() != FLAGS_ego_vehicle_id) {
        feature.mutable_polygon_point()->CopyFrom(
            obstacle_feature.polygon_point());
        feature.set_length(obstacle_feature.length());
        feature.set_width(obstacle_feature.width());
      } else {
        const auto& vehicle_config =
            common::VehicleConfigHelper::Instance()->GetConfig();
        feature.set_length(vehicle_config.vehicle_param().length());
        feature.set_width(vehicle_config.vehicle_param().width());
      }
      obstacle_id_history_map_[id].add_feature()->CopyFrom(feature);
    }
    obstacle_id_history_map_[id].set_is_trainable(
        IsTrainable(obstacle->latest_feature()));
  }
}

void EvaluatorManager::DumpCurrentFrameEnv(
    ObstaclesContainer* obstacles_container) {
  FrameEnv curr_frame_env;
  curr_frame_env.set_timestamp(obstacles_container->timestamp());
  for (const auto obstacle_id_history_pair : obstacle_id_history_map_) {
    int id = obstacle_id_history_pair.first;
    if (id != FLAGS_ego_vehicle_id) {
      curr_frame_env.add_obstacles_history()->CopyFrom(
          obstacle_id_history_pair.second);
    } else {
      curr_frame_env.mutable_ego_history()->CopyFrom(
          obstacle_id_history_pair.second);
    }
  }
  FeatureOutput::InsertFrameEnv(curr_frame_env);
}

std::unique_ptr<Evaluator> EvaluatorManager::CreateEvaluator(
    const ObstacleConf::EvaluatorType& type) {
  std::unique_ptr<Evaluator> evaluator_ptr(nullptr);
  switch (type) {
    case ObstacleConf::MLP_EVALUATOR: {
      evaluator_ptr.reset(new MLPEvaluator());
      break;
    }
    case ObstacleConf::CRUISE_MLP_EVALUATOR: {
      evaluator_ptr.reset(new CruiseMLPEvaluator());
      break;
    }
    case ObstacleConf::JUNCTION_MLP_EVALUATOR: {
      evaluator_ptr.reset(new JunctionMLPEvaluator());
      break;
    }
    case ObstacleConf::COST_EVALUATOR: {
      evaluator_ptr.reset(new CostEvaluator());
      break;
    }
    case ObstacleConf::CYCLIST_KEEP_LANE_EVALUATOR: {
      evaluator_ptr.reset(new CyclistKeepLaneEvaluator());
      break;
    }
    case ObstacleConf::LANE_SCANNING_EVALUATOR: {
      evaluator_ptr.reset(new LaneScanningEvaluator());
      break;
    }
    case ObstacleConf::LANE_AGGREGATING_EVALUATOR: {
      evaluator_ptr.reset(new LaneAggregatingEvaluator());
      break;
    }
    case ObstacleConf::JUNCTION_MAP_EVALUATOR: {
      evaluator_ptr.reset(new JunctionMapEvaluator(semantic_map_.get()));
      break;
    }
    case ObstacleConf::SEMANTIC_LSTM_EVALUATOR: {
      evaluator_ptr.reset(new SemanticLSTMEvaluator(semantic_map_.get()));
      break;
    }
    case ObstacleConf::JOINTLY_PREDICTION_PLANNING_EVALUATOR: {
      evaluator_ptr.reset(new JointlyPredictionPlanningEvaluator());
      break;
    }
    case ObstacleConf::VECTORNET_EVALUATOR: {
      evaluator_ptr.reset(new VectornetEvaluator());
      break;
    }
    case ObstacleConf::MULTI_AGENT_EVALUATOR: {
      evaluator_ptr.reset(new MultiAgentEvaluator());
      break;
    }
    default: {
      break;
    }
  }
  return evaluator_ptr;
}

void EvaluatorManager::RegisterEvaluator(
    const ObstacleConf::EvaluatorType& type) {
  evaluators_[type] = CreateEvaluator(type);
  AINFO << "Evaluator [" << type << "] is registered.";
}

}  // namespace prediction
}  // namespace apollo
