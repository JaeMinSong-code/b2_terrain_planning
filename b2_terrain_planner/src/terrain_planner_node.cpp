/**
 * @file terrain_planner_node.cpp
 * @brief elevation map + WBC 상태를 구독해 TAMOLS 계획을 LocomotionPlan으로 발행하는 ROS2 노드.
 * @version 0.0.71
 * @update 2026-12-30: Vision 보행의 발별 지지 비율을 계획기 설정에서 읽음.
 * @update 2026-12-29: model_path로 외장 PC 장착 B2의 동역학 모델을 선택함.
 *
 * 모든 계산은 odom 프레임에서 수행한다. 발행 궤적(몸통/네 발)은 WBC 추종 모드가 소비한다.
 * 공통 센서 기반 CoM/발 상태를 초기 조건으로 사용하고 입력 만료를 검사한다.
 */
#include "b2_terrain_planner/planner.h"
#include "b2_terrain_planner/solver_diagnostics.h"
#include "b2_terrain_planner/robot_model.h"
#include "b2_terrain_planner/support_patch.h"
#include "b2_terrain_planner/swing_reference.h"
#include "b2_terrain_planner/committed_swing.h"

#include <algorithm>
#include <atomic>
#include <array>
#include <deque>
#include <cmath>
#include <chrono>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <limits>
#include <optional>
#include <iomanip>
#include <sstream>

#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/string.hpp>

#include "b2_terrain_planner/msg/locomotion_plan.hpp"
#include "b2_terrain_planner/msg/locomotion_state.hpp"

namespace {
template <typename VectorMessage>
void AssignVector(const Eigen::Vector3d& value, VectorMessage* message) {
  message->x = value.x();
  message->y = value.y();
  message->z = value.z();
}

using namespace b2_terrain_planner;

// worker는 완료 사실만 알리고 결과 처리는 노드의 기존 직렬 callback에서 실행한다.
// pending은 wait set 구성 전 발생한 알림도 보존한다.
class SolveCompletion : public rclcpp::Waitable {
 public:
  SolveCompletion(rclcpp::Context::SharedPtr context, std::function<void()> callback)
      : guard_(std::move(context)), callback_(std::move(callback)) {}

  void Notify() {
    pending_.store(true);
    guard_.trigger();
  }

  size_t get_number_of_ready_guard_conditions() override { return 1; }

  void add_to_wait_set(rcl_wait_set_t* wait_set) override {
    guard_.add_to_wait_set(wait_set);
  }

  bool is_ready(rcl_wait_set_t*) override { return pending_.load(); }

  std::shared_ptr<void> take_data() override { return nullptr; }

  void execute(std::shared_ptr<void>&) override {
    if (pending_.exchange(false)) callback_();
  }

 private:
  rclcpp::GuardCondition guard_;
  std::function<void()> callback_;
  std::atomic<bool> pending_{false};
};

// ZYX(yaw,pitch,roll) 쿼터니언 변환.
Eigen::Vector3d QuatToZyx(const Eigen::Quaterniond& q) {
  const Eigen::Matrix3d r = q.normalized().toRotationMatrix();
  Eigen::Vector3d ypr;
  ypr[0] = std::atan2(r(1, 0), r(0, 0));
  ypr[1] = std::atan2(-r(2, 0), std::hypot(r(2, 1), r(2, 2)));
  ypr[2] = std::atan2(r(2, 1), r(2, 2));
  return ypr;  // yaw, pitch, roll
}

Eigen::Quaterniond ZyxToQuat(double yaw, double pitch, double roll) {
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}
}  // namespace

class TerrainPlannerNode : public rclcpp::Node {
 public:
  explicit TerrainPlannerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("terrain_planner_node", options) {
    state_topic_ = declare_parameter<std::string>("state_topic", "/robot/locomotion_state");
    state_frame_ = declare_parameter<std::string>("state_frame", "odom");
    use_receive_time_ = declare_parameter<bool>("use_receive_time", false);
    state_max_age_ = declare_parameter<double>("state_max_age", 0.25);
    map_max_age_ = declare_parameter<double>("map_max_age", 1.0);
    if (!std::isfinite(state_max_age_) || state_max_age_ <= 0.0 ||
        !std::isfinite(map_max_age_) || map_max_age_ <= 0.0) {
      throw std::invalid_argument("state_max_age/map_max_age must be positive and finite");
    }
    map_topic_ = declare_parameter<std::string>(
        "map_topic", "/elevation_mapping_node/elevation_map_raw");
    elevation_layer_ = declare_parameter<std::string>("elevation_layer", "elevation");
    plan_topic_ = declare_parameter<std::string>("plan_topic", "/terrain_planner/plan");
    frame_ = declare_parameter<std::string>("frame", "odom");
    // 상태 수신·계산 완료가 재계획을 시작한다. 이 주기는 입력 대기 재확인용이다.
    plan_rate_hz_ = declare_parameter<double>("plan_rate_hz", 10.0);
    sample_dt_ = declare_parameter<double>("sample_dt", 0.02);
    // 착지 확인 후 보행 재개 유예. WBC의 계획 채택 기한으로 사용하지 않는다.
    // 0 이하이면 기존 기본 재개 유예(0.1 + 2*sample_dt)를 쓴다.
    touchdown_resume_delay_ = declare_parameter<double>("touchdown_resume_delay", -1.0);
    if (std::isnan(touchdown_resume_delay_)) {
      throw std::invalid_argument("touchdown_resume_delay must not be NaN");
    }
    swing_height_ = declare_parameter<double>("swing_height", 0.10);
    step_swing_.enabled = declare_parameter<bool>("step_swing.enabled", true);
    step_swing_.proximity = declare_parameter<double>("step_swing.proximity", 0.05);
    step_swing_.height_threshold =
        declare_parameter<double>("step_swing.height_threshold", 0.05);
    step_swing_.retract_distance =
        declare_parameter<double>("step_swing.retract_distance", 0.05);
    for (double value : {step_swing_.proximity, step_swing_.height_threshold,
                         step_swing_.retract_distance}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("step_swing distances must be finite and positive");
      }
    }
    // 구형 발 반경은 착지·패치·스윙의 중심-지면 변환에 공통 사용한다.
    swing_terrain_clearance_ = declare_parameter<double>("swing_terrain_clearance", 0.03);
    foot_radius_ = declare_parameter<double>("foot_radius", kDefaultFootRadius);
    settings_.terrain.foot_radius = foot_radius_;
    require_map_ = declare_parameter<bool>("require_map", true);
    support_patch_enabled_ = declare_parameter<bool>("support_patch.enabled", false);
    support_patch_half_width_ = declare_parameter<double>("support_patch.half_width", 0.025);
    if (!std::isfinite(support_patch_half_width_) || support_patch_half_width_ <= 0) {
      throw std::invalid_argument("support_patch.half_width must be positive and finite");
    }
    support_patch_max_age_sec_ =
        declare_parameter<double>("support_patch.max_age_sec", 2.0);
    if (std::isnan(support_patch_max_age_sec_) || support_patch_max_age_sec_ <= 0) {
      throw std::invalid_argument("support_patch.max_age_sec must be positive");
    }
    // 지지발 주변 X/Y 반폭 안의 셀에 (발바닥 − 원본 지도) 높이 차를 더한다. 0이면 끈다.
    // 3×3 중앙값 전처리 뒤에도 남도록 접촉 패치보다 넓게 두며 지형 모양은 바꾸지 않는다.
    support_datum_half_width_ =
        declare_parameter<double>("support_patch.datum_half_width", 0.0);
    if (!std::isfinite(support_datum_half_width_) || support_datum_half_width_ < 0) {
      throw std::invalid_argument("support_patch.datum_half_width must be finite and nonnegative");
    }
    if (!std::isfinite(foot_radius_)) throw std::invalid_argument("invalid foot_radius");
    // 같은 직전 성공해에서 출발한 계산이 이 횟수만큼 연속 실패하면 다음 계산은 초기 추정
    // 없이 시작한다. 직전 성공해 자체는 보존하며 0이면 기존처럼 만료까지 계속 사용한다.
    warm_start_drop_after_failures_ = static_cast<int>(
        declare_parameter<int>("warm_start.drop_after_failures", 2));
    if (warm_start_drop_after_failures_ < 0) {
      throw std::invalid_argument("warm_start.drop_after_failures must be nonnegative");
    }
    // 방금 발행한 계획이 이 시간 안에 채택될 것으로 보고 다음 계산의 부모로 예측한다.
    // 계산 종료 시 WBC 실행 계획이 예측과 다르면 기존처럼 결과를 버린다. 0이면 끈다.
    parent_prediction_timeout_ = declare_parameter<double>("parent_prediction.timeout", 0.0);
    if (!std::isfinite(parent_prediction_timeout_) || parent_prediction_timeout_ < 0) {
      throw std::invalid_argument("parent_prediction.timeout must be finite and nonnegative");
    }
    const auto cmd = declare_parameter<std::vector<double>>(
        "command", std::vector<double>{0.1, 0.0, 0.0});
    if (cmd.size() != 3) throw std::invalid_argument("command must have three components");
    command_ = Eigen::Vector3d(cmd[0], cmd[1], cmd[2]);
    if (!command_.allFinite()) throw std::invalid_argument("command must be finite");
    command_topic_ = declare_parameter<std::string>("command_topic", "");
    command_timeout_ = declare_parameter<double>("command_timeout", 0.25);
    if (!std::isfinite(command_timeout_) || command_timeout_ <= 0.0) {
      throw std::invalid_argument("command_timeout must be positive and finite");
    }
    command_linear_accel_ = declare_parameter<double>("command_ramp.linear_accel", 0.5);
    command_angular_accel_ = declare_parameter<double>("command_ramp.angular_accel", 0.5);
    if (!std::isfinite(command_linear_accel_) || command_linear_accel_ <= 0.0 ||
        !std::isfinite(command_angular_accel_) || command_angular_accel_ <= 0.0) {
      throw std::invalid_argument("command_ramp acceleration must be positive and finite");
    }
    // 위치 유지(station keeping): 명령 0 유지 중 측정 CoM의 앵커 이탈을 속도 명령으로
    // 환원한다. 최적화에 몸통 위치 추종 항이 없어 생기는 제자리 random walk를 막는다.
    station_keeping_enabled_ = declare_parameter<bool>("station_keeping.enabled", false);
    station_keeping_gain_ = declare_parameter<double>("station_keeping.gain", 0.5);
    station_keeping_max_velocity_ =
        declare_parameter<double>("station_keeping.max_velocity", 0.06);
    if (!std::isfinite(station_keeping_gain_) || station_keeping_gain_ < 0.0 ||
        !std::isfinite(station_keeping_max_velocity_) ||
        station_keeping_max_velocity_ < 0.0) {
      throw std::invalid_argument(
          "station_keeping gain/max_velocity must be non-negative and finite");
    }
    effective_command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        "~/effective_command", rclcpp::QoS(1));
    if (!command_topic_.empty()) {
      command_.setZero();
      command_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
          command_topic_, rclcpp::QoS(1).reliable(),
          [this](geometry_msgs::msg::TwistStamped::SharedPtr msg) {
            OnCommand(*msg);
          });
    }

    InitRobot();
    ConfigureSettings();

    state_sub_ = create_subscription<b2_terrain_planner::msg::LocomotionState>(
        state_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this](b2_terrain_planner::msg::LocomotionState::SharedPtr msg) { OnState(*msg); });
    map_sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
        map_topic_, rclcpp::QoS(1).best_effort(),
        [this](grid_map_msgs::msg::GridMap::SharedPtr msg) { OnMap(*msg); });
    corrected_map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(
        "/terrain_planner/elevation_map_corrected",
        rclcpp::QoS(1).reliable().transient_local());
    plan_pub_ = create_publisher<b2_terrain_planner::msg::LocomotionPlan>(plan_topic_, 1);
    solve_status_pub_ = create_publisher<std_msgs::msg::String>("~/solve_status", 10);
    pipeline_status_pub_ = create_publisher<std_msgs::msg::String>("~/pipeline_status", 100);
    publish_markers_ = declare_parameter<bool>("publish_markers", true);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        declare_parameter<std::string>("marker_topic", "/terrain_planner/markers"), 1);

    timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / std::max(1.0, plan_rate_hz_)),
        [this] { OnTimer(); });
    completion_ = std::make_shared<SolveCompletion>(
        get_node_base_interface()->get_context(), [this] { CompleteSolve(); });
    get_node_waitables_interface()->add_waitable(completion_, nullptr);
    RCLCPP_INFO(get_logger(), "terrain_planner_node: state=%s map=%s plan=%s asynchronous, fallback=%.1fHz",
                state_topic_.c_str(), map_topic_.c_str(), plan_topic_.c_str(), plan_rate_hz_);
    RCLCPP_INFO(get_logger(), "use_receive_time=%d (plan stamps preserve robot time)",
                static_cast<int>(use_receive_time_));
    RCLCPP_INFO(get_logger(), "SQP line_search_projection=%d terrain.candidate_retries=%d qp_working_set=%d "
                "reuse_qp_working_set=%d reuse_qp_direction=%d time_limit=%.3f "
                "capture_gain=%.2f capture_limit=%.2f brake_fallback=%d/%.2fs",
                static_cast<int>(!settings_.skip_line_search_projection),
                static_cast<int>(settings_.terrain_candidate_retries),
                static_cast<int>(settings_.qp_working_set),
                static_cast<int>(settings_.reuse_qp_working_set),
                static_cast<int>(settings_.reuse_qp_direction),
                settings_.time_limit, settings_.capture_gain, settings_.capture_limit,
                static_cast<int>(brake_fallback_enabled_), brake_fallback_stall_sec_);
  }

  ~TerrainPlannerNode() override {
    // worker는 노드를 참조하지 않는다. 알림 객체 해제 전에 정상 종료를 기다린다.
    if (solve_worker_.valid()) solve_worker_.wait();
    get_node_waitables_interface()->remove_waitable(completion_, nullptr);
  }

 private:
  friend struct TerrainPlannerRetryTest;
  using State = b2_terrain_planner::msg::LocomotionState;
  struct PendingSolve {
    Input input;
    State state;
    builtin_interfaces::msg::Time map_stamp;
    std::uint64_t generation = 0;
    bool touchdown_stop = false;
    std::optional<HeightMap> swing_terrain;
    // 이 계산이 이어 붙일 계획. 예측이 없으면 계산 시작 상태의 실행 계획과 같다.
    std::int64_t parent_stamp_ns = 0;
    std::optional<std::chrono::steady_clock::time_point> state_receive_time;
  };

  struct PublishedPlan {
    std::int64_t stamp_ns = 0;
    Result body;
    std::array<SwingReference, 4> swings;
    std::int64_t parent_ns = 0;
  };

  const PublishedPlan* ActivePlan() const {
    if (!state_) return nullptr;
    for (const auto& plan : published_plans_) {
      if (plan.stamp_ns == state_->active_plan_stamp_ns) return &plan;
    }
    return nullptr;
  }

  // 방금 발행했고 WBC 채택 소식이 아직 오지 않은 계획. 확인된 실행 계획에 직접 이어 붙인
  // 최신 발행만 대상으로 하므로 한 단계 넘게 앞서가지 않는다. 시한이 지났거나 감속 유지
  // 계획이면 예측하지 않고 확인된 실행 계획을 쓴다.
  const PublishedPlan* PendingPublishedPlan(const State& state) const {
    if (parent_prediction_timeout_ <= 0 || published_plans_.empty() ||
        !state.gait_clock_valid) {
      return nullptr;
    }
    const auto& last = published_plans_.back();
    if (last.stamp_ns != last_published_stamp_ns_ ||
        last.stamp_ns == state.active_plan_stamp_ns || last.parent_ns <= 0 ||
        last.parent_ns != state.active_plan_stamp_ns ||
        last.body.status == "brake_fallback") {
      return nullptr;
    }
    const double waited = static_cast<double>(now().nanoseconds() - last_publish_ns_) * 1e-9;
    if (waited < 0 || waited > parent_prediction_timeout_) return nullptr;
    return &last;
  }

  static double StateBodyTime(const State& state) {
    if (state.body_clock_valid) return state.body_time;
    return state.gait_time;
  }

  void UpdateCommandRamp(const State& state) {
    double time = rclcpp::Time(state.header.stamp).seconds();
    if (state.body_clock_valid) time = state.body_time;
    if (!command_ramp_time_) {
      command_ramp_time_ = time;
      return;
    }
    const double dt = time - *command_ramp_time_;
    if (dt <= 0.0) return;
    command_ramp_time_ = time;
    // 착지 미확인의 즉시 0 목표는 유지하고, 실제 보행 정지 중에는 램프도 감속한다.
    Eigen::Vector3d target = EffectiveCommand();
    if (state.gait_clock_valid && state.gait_paused) target.setZero();
    const Eigen::Vector2d delta = target.head<2>() - applied_command_.head<2>();
    const double distance = delta.norm();
    const double step = command_linear_accel_ * dt;
    if (distance > step) {
      applied_command_.head<2>() += delta * (step / distance);
    } else {
      applied_command_.head<2>() = target.head<2>();
    }
    const double yaw_step = command_angular_accel_ * dt;
    applied_command_.z() += std::clamp(target.z() - applied_command_.z(),
                                     -yaw_step, yaw_step);
  }
  // 예정 착지가 확인되지 않으면 기존 TAMOLS 속도 목표만 0으로 낮춘다.
  bool UpdateTouchdownStop(const State& state) {
    const bool was_stopping = touchdown_stop_;
    touchdown_stop_ = false;
    // WBC는 스윙 종료 뒤 네 발 지지 구간 동안 착지 확인을 기다리며 계속 걷는다.
    // 다음 이륙 경계에서 실제로 멈췄을 때만 속도 목표를 0으로 낮춘다.
    if (state.gait_clock_valid && state.body_clock_valid && state.gait_paused) {
      const auto phases = MakeHorizon(state.gait_time, robot_.period, robot_.duty);
      for (int leg = 0; leg < 4; ++leg) {
        if (phases.front().contacts[leg] && !state.contact_confirmed[leg]) {
          touchdown_stop_ = true;
        }
      }
    }
    return was_stopping != touchdown_stop_;
  }

  Eigen::Vector3d PlanningCommand() const {
    if (touchdown_stop_) return Eigen::Vector3d::Zero();
    return applied_command_;
  }

  // 명령 0 유지 중 측정 CoM을 앵커 위치에 붙드는 보정 속도(heading 프레임 XY).
  // 사용자 XY 명령이 켜지면 앵커를 해제하고, 다시 0이 되면 그 자리에서 재설정한다.
  // 착지 대기(touchdown_stop)의 즉시 0 목표는 유지하되 앵커는 보존한다.
  Eigen::Vector2d StationKeepingCorrection() {
    if (!station_keeping_enabled_ || !state_ ||
        applied_command_.head<2>().norm() > 1e-3) {
      hold_anchor_.reset();
      return Eigen::Vector2d::Zero();
    }
    const Eigen::Vector2d com(state_->com_position.x, state_->com_position.y);
    if (!com.allFinite()) return Eigen::Vector2d::Zero();
    if (!hold_anchor_) hold_anchor_ = com;
    if (touchdown_stop_) return Eigen::Vector2d::Zero();
    Eigen::Vector2d correction = station_keeping_gain_ * (*hold_anchor_ - com);
    const double norm = correction.norm();
    if (norm > station_keeping_max_velocity_) {
      correction *= station_keeping_max_velocity_ / norm;
    }
    const Eigen::Quaterniond q(state_->base_orientation.w, state_->base_orientation.x,
                               state_->base_orientation.y, state_->base_orientation.z);
    const double yaw = QuatToZyx(q.normalized())[0];
    return Eigen::Rotation2Dd(-yaw) * correction;
  }

  // 단일 executor에서 관찰한 원래 판정 결과만 기록한다. 진단은 재계획을 유발하지 않는다.
  void PublishPipelineStatus(const char* event, const char* reason, int leg = -1,
                             std::int64_t received_stamp_ns = 0) {
    std::ostringstream out;
    out << std::setprecision(17) << "{\"event\":" << std::quoted(event)
        << ",\"reason\":" << std::quoted(reason)
        << ",\"event_seq\":" << ++pipeline_event_seq_
        << ",\"attempt_seq\":" << attempt_seq_
        << ",\"ros_ns\":" << now().nanoseconds()
        << ",\"received_stamp_ns\":" << received_stamp_ns
        << ",\"solve_state_stamp_ns\":" << solve_state_stamp_ns_
        << ",\"ramped_command\":[" << applied_command_.x() << ','
        << applied_command_.y() << ',' << applied_command_.z() << ']'
        << ",\"active_plan_stamp_ns\":" << (state_.value_or(State{}).active_plan_stamp_ns)
        << ",\"retry_requested\":" << std::boolalpha << retry_requested_
        << ",\"last_planned_ns\":" << last_planned_ns_
        << ",\"last_published_stamp_ns\":" << last_published_stamp_ns_
        << ",\"last_publish_ns\":" << last_publish_ns_
        << ",\"solve_start_ns\":" << solve_start_ns_
        << ",\"solve_end_ns\":" << solve_end_ns_
        << ",\"map_stamp_ns\":" << rclcpp::Time(map_stamp_).nanoseconds()
        << ",\"leg\":" << leg
        << ",\"touchdown_stop\":" << std::boolalpha << touchdown_stop_;
    const Eigen::Vector3d command = PlanningCommand();
    out << ",\"effective_command\":[" << command.x() << ',' << command.y() << ',' << command.z() << ']';
    if (state_) {
      out << ",\"state_stamp_ns\":" << rclcpp::Time(state_->header.stamp).nanoseconds()
          << ",\"gait_epoch_ns\":" << state_->gait_epoch_ns
          << ",\"gait_time\":";
      if (std::isfinite(state_->gait_time)) out << state_->gait_time;
      else out << "null";
      out << ",\"gait_paused\":" << std::boolalpha << state_->gait_paused
          << ",\"body_time\":" << StateBodyTime(*state_);
    }
    if (pending_solve_) {
      const auto& pending = *pending_solve_;
      out << ",\"solve_touchdown_stop\":" << pending.touchdown_stop
          << ",\"solve_command\":[" << pending.input.command.x() << ','
          << pending.input.command.y() << ',' << pending.input.command.z() << ']'
          << ",\"solve_contact_confirmed\":[";
      for (int i = 0; i < 4; ++i) {
        if (i > 0) out << ',';
        out << pending.state.contact_confirmed[i];
      }
      out << ']';
    }
    out << '}';
    std_msgs::msg::String message;
    message.data = out.str();
    pipeline_status_pub_->publish(message);
    // 결과 이벤트는 전부 저장한다. 반복 보류만 같은 이유/계산/부모에서 1초마다 요약한다.
    const std::string key = std::string(event) + ":" + reason + ":" +
        std::to_string(attempt_seq_) + ":" +
        std::to_string(state_.value_or(State{}).active_plan_stamp_ns);
    const auto log_time = std::chrono::steady_clock::now();
    const bool waiting = std::string(event) == "deferred" || std::string(event) == "state_rejected";
    if (!waiting || key != last_pipeline_log_key_ ||
        log_time - last_pipeline_log_time_ >= std::chrono::seconds(1)) {
      RCLCPP_DEBUG(get_logger(), "TAMOLS_PIPELINE %s", message.data.c_str());
      last_pipeline_log_key_ = key;
      last_pipeline_log_time_ = log_time;
    }
  }

  void PublishSolveStatus(const Result& result, const PendingSolve& pending,
                          bool published, const char* publication_reason) {
    const auto& input = pending.input;
    const auto& stamp = pending.state.header.stamp;
    const auto number = [](double value) {
      if (!std::isfinite(value)) return std::string("null");
      std::ostringstream stream;
      stream << std::setprecision(12) << value;
      return stream.str();
    };
    // solver 밖 예외 등 단계가 없는 결과는 미진입으로 단정하지 않는다.
    const char* optimization_started = "null";
    if (result.stage != "not_started") {
      optimization_started = "false";
      if (result.optimization_started) optimization_started = "true";
    }
    std::string worst;
    double worst_violation = 0;
    for (const auto& group : result.constraint_groups) {
      if (group.max_violation > worst_violation) {
        worst = group.name;
        worst_violation = group.max_violation;
      }
    }
    std::ostringstream out;
    out << std::boolalpha << "{\"status\":" << std::quoted(result.status)
        << ",\"success\":" << result.success << ",\"published\":" << published
        << ",\"stage\":" << std::quoted(result.stage)
        << ",\"optimization_started\":" << optimization_started
        << ",\"publication_reason\":" << std::quoted(publication_reason)
        << ",\"touchdown_stop\":" << pending.touchdown_stop
        << ",\"parent_plan_stamp_ns\":" << pending.parent_stamp_ns
        << ",\"parent_predicted\":"
        << (pending.parent_stamp_ns != pending.state.active_plan_stamp_ns)
        << ",\"prefix_duration\":" << number(input.prefix_duration)
        << ",\"attempt_seq\":" << attempt_seq_
        << ",\"state_stamp_ns\":" << rclcpp::Time(stamp).nanoseconds()
        << ",\"solve_start_ns\":" << solve_start_ns_
        << ",\"solve_end_ns\":" << solve_end_ns_
        << ",\"last_publish_ns\":" << last_publish_ns_
        << ",\"completion_dispatch_ns\":" << completion_dispatch_ns_
        << ",\"elapsed\":" << number(result.elapsed)
        << ",\"terrain_processing_seconds\":" << number(result.terrain_processing_seconds)
        << ",\"terrain_initialization_seconds\":" << number(result.terrain_initialization_seconds)
        << ",\"terrain_initialization_status\":" << std::quoted(result.terrain_initialization_status)
        << ",\"iterations\":" << result.iterations
        << ",\"violation\":" << number(result.violation)
        << ",\"worst_constraint\":" << std::quoted(worst)
        << ",\"worst_violation\":" << number(worst_violation)
        << ",\"warm_start\":" << std::quoted(result.warm_start.reason)
        << ",\"state_age\":" << number(InputAge(stamp, pending.state_receive_time))
        << ",\"gait_time\":" << number(input.gait_time)
        << ",\"body_time\":" << number(BodyTime(input))
        << ",\"gait_hold_duration\":" << number(input.gait_hold_duration)
        << ",\"command\":[" << number(input.command.x()) << ','
        << number(input.command.y()) << ',' << number(input.command.z()) << ']'
        << ",\"average_velocity\":";
    if (input.average_velocity) {
      out << '[' << number(input.average_velocity->x()) << ','
          << number(input.average_velocity->y()) << ']';
    } else {
      out << "null";
    }
    out << ",\"foot_z\":[";
    for (int leg = 0; leg < 4; ++leg) {
      if (leg > 0) out << ',';
      out << number(input.feet(leg, 2));
    }
    out << "],\"contact_confirmed\":[";
    for (int leg = 0; leg < 4; ++leg) {
      if (leg > 0) out << ',';
      out << pending.state.contact_confirmed[leg];
    }
    out << "],\"contact_estimated\":[";
    for (int leg = 0; leg < 4; ++leg) {
      if (leg > 0) out << ',';
      out << pending.state.contact_estimated[leg];
    }
    out << "],\"terrain_attempts\":[";
    for (std::size_t i = 0; i < result.terrain_attempts.size(); ++i) {
      if (i > 0) out << ',';
      const auto& attempt = result.terrain_attempts[i];
      out << "{\"leg\":" << attempt.leg << ",\"status\":" << std::quoted(attempt.status)
          << ",\"success\":" << attempt.success << ",\"elapsed\":" << number(attempt.elapsed) << '}';
    }
    out << "],\"solver_attempts\":[";
    for (std::size_t i = 0; i < result.solver_attempts.size(); ++i) {
      if (i > 0) out << ',';
      const auto& attempt = result.solver_attempts[i];
      const auto& profile = attempt.profile;
      out << "{\"layer\":" << std::quoted(attempt.layer)
          << ",\"leg\":" << attempt.leg << ",\"status\":" << std::quoted(attempt.status)
          << ",\"elapsed\":" << number(attempt.elapsed)
          << ",\"iterations\":" << attempt.iterations
          << ",\"qp_solve_seconds\":" << number(profile.qp_solve_seconds)
          << ",\"qp_prepare_seconds\":" << number(profile.qp_prepare_seconds)
          << ",\"qp_setup_seconds\":" << number(profile.qp_setup_seconds)
          << ",\"projection_seconds_inclusive\":" << number(profile.projection_seconds)
          << ",\"line_search_seconds_inclusive\":" << number(profile.line_search_seconds)
          << ",\"svd_seconds\":" << number(profile.svd_seconds)
          << ",\"qp_calls\":" << profile.qp_calls
          << ",\"qp_working_set_reuses\":" << profile.qp_working_set_reuses
          << ",\"qp_iterations\":" << profile.qp_iterations
          << ",\"line_search_trials\":" << attempt.line_search.size() << '}';
    }
    out << "],\"line_search_projection\":" << !settings_.skip_line_search_projection
        << ",\"terrain_candidate_retries\":" << settings_.terrain_candidate_retries
        << ",\"qp_working_set\":" << settings_.qp_working_set
        << ",\"reuse_qp_working_set\":" << settings_.reuse_qp_working_set
        << ",\"reuse_qp_direction\":" << settings_.reuse_qp_direction
        << ",\"solver_diagnostic_directory\":" << std::quoted(diagnostic_directory_);
    if (snapshot_writer_) {
      out << ",\"diagnostic_jobs_dropped\":" << snapshot_writer_->dropped()
          << ",\"diagnostic_write_errors\":" << snapshot_writer_->errors();
    }
    out << ",\"foothold_diagnostics\":{\"schema_version\":1,\"enabled\":"
        << settings_.foothold_diagnostics << ",\"frame\":" << std::quoted(input.frame)
        << ",\"map_stamp_ns\":" << rclcpp::Time(pending.map_stamp).nanoseconds()
        << ",\"capture_seconds\":" << number(result.foothold_diagnostic_seconds);
    if (input.terrain) {
      out << ",\"map_origin\":[" << number(input.terrain->origin.x()) << ','
          << number(input.terrain->origin.y()) << "],\"resolution\":"
          << number(input.terrain->resolution);
    }
    out << ",\"cost_names\":[";
    for (std::size_t k = 0; k < kFootholdCostNames.size(); ++k) {
      if (k > 0) out << ',';
      out << std::quoted(kFootholdCostNames[k]);
    }
    out << "],\"candidate_cost_names\":[\"nominal\",\"backward\",\"edge\","
           "\"occlusion\",\"curvature\",\"virtual_height\",\"separation\"],\"stages\":[";
    for (std::size_t k = 0; k < result.foothold_trace.size(); ++k) {
      if (k > 0) out << ',';
      const auto& trace = result.foothold_trace[k];
      out << "{\"stage\":" << std::quoted(trace.stage) << ",\"layer\":" << std::quoted(trace.layer)
          << ",\"attempt_leg\":" << trace.attempt_leg << ",\"iteration\":" << trace.iteration
          << ",\"crossing_leg\":" << trace.crossing_leg
          << ",\"sqp_valid\":" << trace.sqp_valid << ",\"sqp_cost\":";
      if (trace.sqp_valid) out << number(trace.total_cost);
      else out << "null";
      out << ",\"sqp_cost_terms\":[";
      for (std::size_t j = 0; j < trace.sqp_costs.size(); ++j) {
        if (j > 0) out << ',';
        if (trace.sqp_valid) out << number(trace.sqp_costs[j]);
        else out << "null";
      }
      out << "],\"violation\":";
      if (trace.sqp_valid) out << number(trace.violation);
      else out << "null";
      if (trace.crossing_leg >= 0) {
        out << ",\"merit\":" << number(trace.merit)
            << ",\"scaled_violation\":" << number(trace.scaled_violation)
            << ",\"alpha\":" << number(trace.alpha)
            << ",\"penalty\":" << number(trace.penalty);
      } else {
        out << ",\"merit\":null,\"scaled_violation\":null,\"alpha\":null,\"penalty\":null";
      }
      out << ",\"feet\":[";
      for (int leg = 0; leg < 4; ++leg) {
        if (leg > 0) out << ',';
        const auto& point = trace.terrain[leg];
        out << "{\"leg\":" << leg << ",\"source\":" << std::quoted(trace.sources[leg])
            << ",\"xyz\":[" << number(trace.feet(leg, 0)) << ',' << number(trace.feet(leg, 1))
            << ',' << number(trace.feet(leg, 2)) << "],\"map_valid\":" << point.valid
            << ",\"height\":";
        if (point.valid) out << number(point.height);
        else out << "null";
        out << ",\"occlusion\":";
        if (point.valid) out << number(point.occlusion);
        else out << "null";
        out << ",\"candidate_cost_valid\":" << trace.candidate_valid[leg]
            << ",\"candidate_costs\":[";
        for (int j = 0; j < 7; ++j) {
          if (j > 0) out << ',';
          if (trace.candidate_valid[leg]) out << number(trace.candidate_costs[leg][j]);
          else out << "null";
        }
        out << "],\"cells\":[";
        if (point.valid) {
          for (int j = 0; j < 4; ++j) {
            if (j > 0) out << ',';
            const int col = point.lower_cell.x() + j % 2;
            const int row = point.lower_cell.y() + j / 2;
            out << "{\"col\":" << col << ",\"row\":" << row
                << ",\"weight\":" << number(point.weights[j])
                << ",\"input_observed\":" << point.observed[j] << ",\"input_height\":";
            if (point.observed[j]) out << number(point.input_heights[j]);
            else out << "null";
            out << ",\"processed_height\":" << number(point.processed_heights[j])
                << ",\"sensor_observed\":";
            bool sensor_available = false;
            bool sensor_observed = false;
            if (pending.swing_terrain) {
              const auto& raw = *pending.swing_terrain;
              sensor_available = col >= 0 && row >= 0 && col < raw.heights.cols() &&
                  row < raw.heights.rows();
              if (sensor_available) {
                sensor_observed = raw.valid(row, col) && std::isfinite(raw.heights(row, col));
              }
            }
            if (sensor_available) out << sensor_observed;
            else out << "null";
            out << ",\"sensor_height\":";
            if (sensor_observed) {
              out << number(pending.swing_terrain->heights(row, col));
            } else out << "null";
            out << '}';
          }
        }
        out << "]}";
      }
      out << "]}";
    }
    out << "]}}";
    std_msgs::msg::String message;
    message.data = out.str();
    solve_status_pub_->publish(message);
    RCLCPP_DEBUG(get_logger(), "TAMOLS_SOLVE %s", message.data.c_str());
  }

  void OnCommand(const geometry_msgs::msg::TwistStamped& message) {
    const auto received = std::chrono::steady_clock::now();
    const auto& v = message.twist;
    if (message.header.frame_id != "base_heading" ||
        !FreshInput(message.header.stamp, received, command_timeout_) ||
        !std::isfinite(v.linear.x) || !std::isfinite(v.linear.y) ||
        !std::isfinite(v.linear.z) || !std::isfinite(v.angular.x) ||
        !std::isfinite(v.angular.y) || !std::isfinite(v.angular.z)) {
      command_.setZero();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                          "Rejected invalid, stale, future or wrong-frame locomotion command");
      return;
    }
    if (command_stamp_ && rclcpp::Time(message.header.stamp) <=
                          rclcpp::Time(*command_stamp_)) return;
    command_stamp_ = message.header.stamp;
    command_receive_time_ = received;
    command_ << v.linear.x, v.linear.y, v.angular.z;
  }

  Eigen::Vector3d EffectiveCommand() const {
    if (!command_topic_.empty() &&
        (!command_stamp_ || !FreshInput(*command_stamp_, command_receive_time_, command_timeout_))) {
      return Eigen::Vector3d::Zero();
    }
    return command_;
  }

  void InitRobot() {
    const auto model_path = declare_parameter<std::string>(
        "model_path", DefaultModelPath(B2_BUILD_MODEL_PATH));
    auto model = std::make_shared<RobotModel>(model_path);
    ModelState state;
    for (int leg = 0; leg < 4; ++leg) {
      state.joints.segment<3>(3 * leg) << 0, 44.30 * M_PI / 180, -85.94 * M_PI / 180;
    }
    state.base_position.z() = -model->Evaluate(state).feet.col(2).mean();
    model->PopulatePlanner(state, &robot_, &nominal_input_);
    robot_.duty = declare_parameter<double>("gait_duty", robot_.duty);
    // CoM 기준 중립 발 배치의 XY 중심을 맞춰 명목 자세의 편심을 물려주지 않는다.
    // 실제 초기 발 위치와 운동학 기준 다리, 발 높이는 모델 값을 유지한다.
    const Eigen::RowVector2d neutral_center =
        robot_.nominal_offsets.leftCols<2>().colwise().mean();
    robot_.nominal_offsets.leftCols<2>().rowwise() -= neutral_center;
  }

  void ConfigureSettings() {
    // solve_main --fast-replanning 프리셋 + generate_stairs에서 검증된 실시간 QP 값.
    settings_.qp_reuse = QpReuseMode::kWarmStart;
    settings_.qp_working_set = declare_parameter<bool>("qp_working_set", true);
    settings_.reuse_qp_working_set = declare_parameter<bool>("reuse_qp_working_set", true);
    settings_.reuse_qp_direction = false;
    settings_.structured_equalities = true;
    settings_.block_assembly = true;
    settings_.polynomial_tail = true;
    settings_.lapack_svd = true;
    settings_.equality_rank_tolerance = 1e-10;
    settings_.projection_rank_tolerance = 1e-9;
    settings_.projection_residual_tolerance = 5e-7;
    settings_.qp_regularization = 0.3;
    settings_.realtime_iterations = 2;
    settings_.sample_intervals = 6;
    settings_.qp_eps_abs = 1e-3;
    settings_.qp_eps_rel = 1e-3;
    settings_.qp_max_iterations = 4000;
    settings_.time_limit = declare_parameter<double>("time_limit", 0.0);
    // nominal capture 보정. 0이면 기존 명령속도 투영만 사용한다.
    settings_.capture_gain = declare_parameter<double>("capture_gain", 0.0);
    settings_.capture_limit = declare_parameter<double>("capture_limit", 0.12);
    // 착지 대기(pause) 중 solve 연속 실패로 발행이 정체되면 SQP 없이 감속 유지
    // 계획을 공급한다. 기본 비활성 — 실행 YAML이 켠다.
    brake_fallback_enabled_ = declare_parameter<bool>("brake_fallback.enabled", false);
    brake_fallback_stall_sec_ = declare_parameter<double>("brake_fallback.stall_sec", 0.25);
    settings_.skip_line_search_projection =
        !declare_parameter<bool>("line_search_projection", true);
    settings_.terrain_candidate_retries =
        declare_parameter<bool>("terrain.candidate_retries", true);
    const auto diagnostic_root = declare_parameter<std::string>(
        "solver_diagnostic_directory", "/tmp/b2_sqp_diagnostics");
    if (!diagnostic_root.empty()) {
      const auto run_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
      diagnostic_directory_ = (std::filesystem::path(diagnostic_root) /
          std::to_string(run_ns)).string();
      snapshot_writer_ = std::make_shared<SolverSnapshotWriter>(diagnostic_directory_);
    }
    settings_.foothold_diagnostics = declare_parameter<bool>("foothold_diagnostics", true);
    settings_.orientation_limit =
        declare_parameter<double>("orientation_limit_deg", 60.0) * M_PI / 180.0;
    settings_.max_reach_margin = declare_parameter<double>("max_reach_margin", 0.0);
    settings_.pitch_weight = declare_parameter<double>("pitch_weight", 10.0);
    settings_.nominal_kinematics_weight =
        declare_parameter<double>("nominal_kinematics_weight", 7.0);
    settings_.foothold_backward_weight =
        declare_parameter<double>("foothold_backward_weight", 1.4);
    settings_.previous_foothold_weight =
        declare_parameter<double>("previous_foothold_weight", 0.01);
    settings_.vz_weight = declare_parameter<double>("vz_weight", 0.0);
    settings_.graduated_initialization = declare_parameter<bool>("terrain.graduated_initialization", true);
    settings_.graduated_budget_fraction = declare_parameter<double>("terrain.graduated_budget_fraction", 0.25);
    auto& terrain = settings_.terrain;
    terrain.pipeline_enabled = declare_parameter<bool>("terrain.pipeline_enabled", true);
    terrain.median_iterations = declare_parameter<int>("terrain.median_iterations", 1);
    terrain.smoothing_sigma = declare_parameter<double>("terrain.smoothing_sigma", 0.05);
    terrain.virtual_floor_sigma = declare_parameter<double>("terrain.virtual_floor_sigma", 0.2);
    terrain.virtual_floor_radius = declare_parameter<double>("terrain.virtual_floor_radius", 0.15);
    terrain.occlusion_weight = declare_parameter<double>("terrain.occlusion_weight", 10.0);
    terrain.curvature_weight = declare_parameter<double>("terrain.curvature_weight", 0.001);
    terrain.virtual_height_weight = declare_parameter<double>("terrain.virtual_height_weight", 100.0);
    terrain.body_alignment_weight = declare_parameter<double>("terrain.body_alignment_weight", 100.0);
    terrain.foot_separation_weight = declare_parameter<double>("terrain.foot_separation_weight", 0.0);
    terrain.foot_separation_distance_y = declare_parameter<double>("terrain.foot_separation_distance_y", 0.08);
    terrain.foot_separation_scale = declare_parameter<double>("terrain.foot_separation_scale", 0.01);

  }

  // grid_map_msgs를 직접 디코딩한다(grid_map_core의 전역 Eigen 플러그인 오염 회피).
  // 규약: grid_map 논리 index (i=row→-x, j=col→-y). 버퍼는 (outer,inner) start로 순환.
  static int LayerIndex(const grid_map_msgs::msg::GridMap& m, const std::string& name) {
    for (size_t k = 0; k < m.layers.size(); ++k) if (m.layers[k] == name) return static_cast<int>(k);
    return -1;
  }

  void RememberSupportContacts() {
    if (!support_patch_enabled_ || !terrain_ || !state_ ||
        !StateFresh()) return;
    std::array<Eigen::Vector3d, 4> feet;
    std::array<bool, 4> contacts{};
    for (int leg = 0; leg < 4; ++leg) {
      const auto& foot = state_->foot_position[leg];
      feet[leg] << foot.x, foot.y, foot.z;
      contacts[leg] = state_->contact_confirmed[leg] && state_->contact_estimated[leg];
    }
    const double stamp_sec = rclcpp::Time(state_->header.stamp).seconds();
    support_patch_memory_.Observe(feet, contacts, support_patch_half_width_, stamp_sec,
                                  foot_radius_);
    if (support_datum_half_width_ <= 0) return;
    // 원본 지도 기준의 높이 차만 기억한다. 값 자체가 차이이므로 반경은 다시 빼지 않는다.
    std::array<Eigen::Vector3d, 4> offsets;
    std::array<bool, 4> offset_contacts{};
    for (int leg = 0; leg < 4; ++leg) {
      offsets[leg].setZero();
      double offset = 0.0;
      if (!contacts[leg] || !SupportDatumOffset(*terrain_, feet[leg], foot_radius_, &offset)) {
        continue;
      }
      offsets[leg] << feet[leg].x(), feet[leg].y(), offset;
      offset_contacts[leg] = true;
    }
    support_datum_memory_.Observe(offsets, offset_contacts, support_datum_half_width_,
                                  stamp_sec, 0.0);
  }

  void OnMap(const grid_map_msgs::msg::GridMap& msg) {
    if (msg.header.frame_id != frame_ || !Fresh(msg.header.stamp, map_max_age_)) return;
    const int ev = LayerIndex(msg, elevation_layer_);
    if (ev < 0 || static_cast<size_t>(ev) >= msg.data.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "elevation layer '%s' missing", elevation_layer_.c_str());
      return;
    }
    const double res = msg.info.resolution;
    if (!std::isfinite(res) || !(res > 0.0)) return;
    const int gm_rows = static_cast<int>(std::round(msg.info.length_x / res));  // x축 셀 수
    const int gm_cols = static_cast<int>(std::round(msg.info.length_y / res));  // y축 셀 수
    const auto& fa = msg.data[ev];
    if (gm_rows < 3 || gm_cols < 3 ||
        static_cast<int>(fa.data.size()) != gm_rows * gm_cols) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "unexpected grid_map layout");
      return;
    }
    const int var = LayerIndex(msg, "variance");
    if (var >= 0 && (static_cast<size_t>(var) >= msg.data.size() ||
                    msg.data[var].data.size() != fa.data.size())) return;
    const double cx = msg.info.pose.position.x, cy = msg.info.pose.position.y;
    const int os = msg.outer_start_index, is = msg.inner_start_index;

    HeightMap hm;
    hm.resolution = res;
    hm.frame = msg.header.frame_id;
    if (hm.frame.empty()) hm.frame = frame_;
    // 내 격자: col↔x(증가), row↔y(증가), origin=(0,0) 셀 중심.
    hm.origin = Eigen::Vector2d(cx - msg.info.length_x / 2.0 + 0.5 * res,
                               cy - msg.info.length_y / 2.0 + 0.5 * res);
    hm.heights = Eigen::MatrixXd::Zero(gm_cols, gm_rows);  // (Y=gm_cols) × (X=gm_rows)
    hm.variance = Eigen::MatrixXd::Zero(gm_cols, gm_rows);
    hm.valid = Eigen::ArrayXXi::Zero(gm_cols, gm_rows);
    for (int li = 0; li < gm_rows; ++li) {       // 논리 row → -x
      const int bi = (li + os) % gm_rows;        // 버퍼 row(순환)
      const int my_col = gm_rows - 1 - li;       // x 증가 방향으로 뒤집기
      for (int lj = 0; lj < gm_cols; ++lj) {     // 논리 col → -y
        const int bj = (lj + is) % gm_cols;      // 버퍼 col(순환)
        const int my_row = gm_cols - 1 - lj;
        const float h = fa.data[static_cast<size_t>(bi) + static_cast<size_t>(bj) * gm_rows];
        if (std::isfinite(h)) {
          hm.heights(my_row, my_col) = h;
          hm.valid(my_row, my_col) = 1;
          if (var >= 0) {
            const float v = msg.data[var].data[static_cast<size_t>(bi) +
                                               static_cast<size_t>(bj) * gm_rows];
            if (std::isfinite(v)) hm.variance(my_row, my_col) = v;
          }
        }
      }
    }
    terrain_ = std::move(hm);
    if (support_patch_enabled_) {
      support_patch_memory_.SyncLayout(*terrain_);
      support_datum_memory_.SyncLayout(*terrain_);
      RememberSupportContacts();
    }
    map_stamp_ = msg.header.stamp;
  }

  // 실제 SQP 입력을 표시한다. 원본 시각을 보존하고 미관측 셀은 NaN으로 유지한다.
  // 진단 발행만 최대 10 Hz로 제한하며 계산·계획 발행 조건에는 관여하지 않는다.
  void PublishCorrectedMap(const HeightMap& map,
                           const builtin_interfaces::msg::Time& stamp,
                           const TerrainModel* terrain = nullptr) {
    const auto wall_now = std::chrono::steady_clock::now();
    if (last_corrected_map_publish_ &&
        wall_now - *last_corrected_map_publish_ < std::chrono::milliseconds(100)) return;
    last_corrected_map_publish_ = wall_now;
    grid_map_msgs::msg::GridMap msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = map.frame;
    const int rows = map.heights.cols();  // grid_map row는 -X 방향이다.
    const int cols = map.heights.rows();  // grid_map col은 -Y 방향이다.
    msg.info.resolution = map.resolution;
    msg.info.length_x = rows * map.resolution;
    msg.info.length_y = cols * map.resolution;
    msg.info.pose.position.x = map.origin.x() + (rows - 1) * map.resolution / 2.0;
    msg.info.pose.position.y = map.origin.y() + (cols - 1) * map.resolution / 2.0;
    msg.info.pose.orientation.w = 1.0;
    msg.layers = {"elevation", "variance"};
    if (terrain) msg.layers = {"elevation", "variance", "h", "h_s1", "h_s2", "observed"};
    msg.basic_layers = {"elevation"};
    msg.data.resize(msg.layers.size());
    for (auto& layer : msg.data) {
      layer.layout.dim.resize(2);
      layer.layout.dim[0].label = "column_index";
      layer.layout.dim[0].size = cols;
      layer.layout.dim[0].stride = rows * cols;
      layer.layout.dim[1].label = "row_index";
      layer.layout.dim[1].size = rows;
      layer.layout.dim[1].stride = rows;
      layer.data.resize(rows * cols, std::numeric_limits<float>::quiet_NaN());
    }
    for (int col = 0; col < cols; ++col) {
      for (int row = 0; row < rows; ++row) {
        const int x = rows - 1 - row;
        const int y = cols - 1 - col;
        const int index = row + col * rows;
        if (map.valid(y, x)) {
          msg.data[0].data[index] = map.heights(y, x);
          msg.data[1].data[index] = map.variance(y, x);
        }
        if (terrain) {
          msg.data[5].data[index] = map.valid(y, x);
          if (terrain->processed_map().valid(y, x)) {
            msg.data[2].data[index] = terrain->processed_map().heights(y, x);
            msg.data[3].data[index] = terrain->smooth_heights()(y, x);
            msg.data[4].data[index] = terrain->virtual_map().heights(y, x);
          }
        }
      }
    }
    corrected_map_pub_->publish(msg);
  }

  // leg의 time t 발끝 p/v/a(odom)와 접지 여부. 스탠스 미분값은 0이다.
  std::pair<SwingReference::Kinematics, bool> FootAt(const Result& r, const Feet& feet0,
                                          int leg, double t) const {
    Eigen::Vector3d planted = feet0.row(leg).transpose();  // 정착(착지 전) 위치
    const Eigen::Vector3d target = r.footholds.row(leg).transpose();
    int phase_idx = static_cast<int>(r.phases.size()) - 1;
    for (int k = 0; k < static_cast<int>(r.phases.size()); ++k) {
      if (t < r.phases[k].start + r.phases[k].duration - 1e-9) { phase_idx = k; break; }
    }
    // 착지 이전이면 planted, 이미 착지했으면 target.
    for (int k = 0; k <= phase_idx; ++k) {
      if (r.phases[k].landed[leg]) planted = target;
    }
    const auto& phase = r.phases[phase_idx];
    if (phase.contacts[leg]) {
      SwingReference::Kinematics sample;
      sample.position = planted;
      return {sample, true};
    }
    return {swing_references_[leg].SampleKinematics(r.seed_context.gait_time + t), false};
  }

  void UpdateSwingReferences(const Result& r, const Feet& feet0,
                             const b2_terrain_planner::msg::LocomotionState& state,
                             const HeightMap* swing_terrain = nullptr) {
    const double now_phase = r.seed_context.gait_time;
    for (int leg = 0; leg < 4; ++leg) {
      for (std::size_t k = 0; k < r.phases.size(); ++k) {
        const auto& phase = r.phases[k];
        if (phase.contacts[leg]) continue;
        SwingReference next;
        next.start = now_phase + phase.start;
        next.end = next.start + phase.duration;
        // 몸통 연결 때문에 분할된 같은 접촉 위상은 하나의 스윙으로 취급한다.
        for (std::size_t j = k + 1; j < r.phases.size() && !r.phases[j].contacts[leg]; ++j) {
          next.end = now_phase + r.phases[j].start + r.phases[j].duration;
        }
        next.apex_time = next.end - robot_.period * (1.0 - robot_.duty) * 0.5;
        next.position = feet0.row(leg).transpose();
        next.target = r.footholds.row(leg).transpose();
        next.apex_z = next.target.z() + swing_height_;
        const auto& old = swing_references_[leg];
        if (phase.start < 1e-9 && old.ActiveAt(now_phase) &&
            std::abs(old.end - next.end) < 1e-6) {
          // 이륙한 발은 남은 곡선 전체를 유지한다. Solve에도 같은 착지점을 고정했다.
          break;
        }
        // 이륙 전 후보는 같은 착지 시각이어도 현재 측정 위치에서 다시 만든다.
        // 이전 곡선의 시작점을 이어받으면 지지 중 실제 발 이동을 다음 스윙까지 숨긴다.
        if (phase.start < 1e-9) {
          const auto& v = state.foot_velocity[leg];
          next.velocity = Eigen::Vector3d(v.x, v.y, v.z);
        } else {
          next.apex_z = std::max(next.position.z(), next.target.z()) + swing_height_;
        }
        if (swing_terrain) {
          // 진행 중인 발의 첫 수신에서는 새 후퇴 동작을 시작하지 않는다.
          if (phase.start >= 1e-9 || state.contact_confirmed[leg]) {
            next.SelectStepShape(*swing_terrain, step_swing_, foot_radius_);
          }
          next.ShapeOverTerrain(*swing_terrain, swing_terrain_clearance_,
                                foot_radius_);
        }
        swing_references_[leg] = next;
        break;
      }
    }
  }

  // 상태 발행자는 이미 센서 기반 전신 운동학을 수행한다. base/명목 자세로 재근사하지 않는다.
  bool Fresh(const builtin_interfaces::msg::Time& stamp, double max_age) const {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return false;
    const double age = (now() - rclcpp::Time(stamp)).seconds();
    return age >= 0.0 && age <= max_age;
  }

  // 수신 후 경과 시간만 로컬 단조 시계로 측정하고 계획 ID/위상의 원본 stamp는 보존한다.
  double InputAge(const builtin_interfaces::msg::Time& stamp,
                  const std::optional<std::chrono::steady_clock::time_point>& received) const {
    if (!use_receive_time_) return (now() - rclcpp::Time(stamp)).seconds();
    if (!received) return std::numeric_limits<double>::infinity();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - *received).count();
  }

  bool FreshInput(const builtin_interfaces::msg::Time& stamp,
                  const std::optional<std::chrono::steady_clock::time_point>& received,
                  double max_age) const {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return false;
    const double age = InputAge(stamp, received);
    return age >= 0.0 && age <= max_age;
  }

  bool StateFresh() const {
    return state_ && FreshInput(state_->header.stamp, state_receive_time_, state_max_age_);
  }

  void OnState(const b2_terrain_planner::msg::LocomotionState& msg) {
    const auto received = std::chrono::steady_clock::now();
    auto finite = [](const auto& v) {
      return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    const auto& q = msg.base_orientation;
    const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    bool valid = msg.header.frame_id == state_frame_ && FreshInput(msg.header.stamp, received, state_max_age_) &&
        finite(msg.com_position) && finite(msg.com_velocity) &&
        finite(msg.base_angular_velocity) && std::isfinite(norm) && std::abs(norm - 1.0) < 1e-3;
    for (int leg = 0; leg < 4; ++leg) {
      valid = valid && finite(msg.foot_position[leg]) && finite(msg.foot_velocity[leg]);
    }
    if (msg.gait_clock_valid) {
      valid = valid && msg.gait_epoch_ns > 0 && std::isfinite(msg.gait_time) && msg.gait_time >= 0.0;
    }
    if (msg.body_clock_valid) {
      valid = valid && msg.gait_clock_valid && std::isfinite(msg.body_time) &&
          msg.body_time >= 0;
    }
    if (!valid) {
      const auto stamp_ns = static_cast<std::int64_t>(msg.header.stamp.sec) * 1000000000 +
          msg.header.stamp.nanosec;
      PublishPipelineStatus("state_rejected", "invalid_stale_future_or_frame", -1, stamp_ns);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                          "Rejected invalid, stale, future or wrong-frame locomotion state");
      return;
    }
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (state_ && stamp <= rclcpp::Time(state_->header.stamp).nanoseconds()) {
      PublishPipelineStatus("state_rejected", "duplicate_or_out_of_order", -1, stamp);
      return;
    }
    if (state_ && (msg.body_clock_valid != state_->body_clock_valid ||
        (msg.body_clock_valid && msg.body_time < state_->body_time) ||
        msg.gait_clock_valid != state_->gait_clock_valid ||
        (msg.gait_clock_valid && (msg.gait_epoch_ns != state_->gait_epoch_ns ||
                                 msg.gait_time < state_->gait_time)))) {
      ++generation_;
      retry_requested_ = true;
      previous_.reset();
      published_plans_.clear();
      command_ramp_time_.reset();
      applied_command_.setZero();
      hold_anchor_.reset();
      touchdown_stop_ = false;
      swing_references_ = {};
      velocity_history_.clear();
    }
    bool replan = state_ && state_->gait_paused != msg.gait_paused;
    if (state_ && msg.plan_adoption_status > 1 &&
        (msg.candidate_plan_stamp_ns != state_->candidate_plan_stamp_ns ||
         msg.plan_adoption_status != state_->plan_adoption_status)) replan = true;
    if (state_ && msg.gait_clock_valid && msg.gait_epoch_ns == state_->gait_epoch_ns) {
      for (int leg = 0; leg < 4; ++leg) {
        if (!state_->contact_confirmed[leg] && msg.contact_confirmed[leg]) replan = true;
      }
    }
    state_ = msg;
    state_receive_time_ = received;
    // capture 보정용 측정 CoM XY 속도 기록. 보행주기 창 평균으로 트롯 출렁임을
    // 걸러낸다(순간 속도 사용 금지 — aliasing으로 발 배치가 요동한다).
    const double stamp_sec = static_cast<double>(stamp) * 1e-9;
    velocity_history_.emplace_back(stamp_sec,
        Eigen::Vector2d(msg.com_velocity.x, msg.com_velocity.y));
    while (!velocity_history_.empty() &&
           velocity_history_.front().first < stamp_sec - robot_.period) {
      velocity_history_.pop_front();
    }
    RememberSupportContacts();
    if (UpdateTouchdownStop(msg)) {
      replan = true;
      const char* event = "touchdown_stop_released";
      if (touchdown_stop_) event = "touchdown_stop_entered";
      PublishPipelineStatus(event, "landing_confirmation", -1, stamp);
    }
    UpdateCommandRamp(msg);
    // 후보를 발행했다고 실행된 것으로 간주하지 않는다. WBC가 확인한 스윙만 고정한다.
    if (const auto* active = ActivePlan()) swing_references_ = active->swings;
    // 위상을 멈추기 전에 착지해도 즉시 재계획한다. 미확인 지지는 OnTimer가 계획에서 제외한다.
    if (replan) retry_requested_ = true;
    // 계산 중에는 최신 상태만 보관하고, 유휴 상태이면 주기 타이머를 기다리지 않는다.
    if (retry_requested_ || !solve_future_.valid()) OnTimer();
  }

  void OnTimer() {
    const auto current_time = now().nanoseconds();
    if (last_clock_ns_ > current_time) {
      PublishPipelineStatus("reset", "clock_reversed");
      ++generation_;
      retry_requested_ = false;
      swing_references_ = {};
      state_.reset();
      state_receive_time_.reset();
      terrain_.reset();
      support_patch_memory_.Reset();
      support_datum_memory_.Reset();
      previous_.reset();
      published_plans_.clear();
      command_ramp_time_.reset();
      applied_command_.setZero();
      hold_anchor_.reset();
      touchdown_stop_ = false;
      epoch_ns_.reset();
      last_planned_ns_ = -1;
      command_stamp_.reset();
      command_receive_time_.reset();
      if (!command_topic_.empty()) command_.setZero();
    }
    last_clock_ns_ = current_time;
    if (state_) {
      UpdateTouchdownStop(*state_);
      UpdateCommandRamp(*state_);
    }
    // 램프한 사용자 목표를 사용하며 착지 대기는 속도 목표만 즉시 0으로 낮춘다.
    Eigen::Vector3d effective_command = PlanningCommand();
    effective_command.head<2>() += StationKeepingCorrection();
    geometry_msgs::msg::TwistStamped command_message;
    command_message.header.stamp = now();
    command_message.header.frame_id = "base_heading";
    command_message.twist.linear.x = effective_command.x();
    command_message.twist.linear.y = effective_command.y();
    command_message.twist.angular.z = effective_command.z();
    effective_command_pub_->publish(command_message);
    // worker는 입력 복사본만 사용한다. 수신 callback과 결과 채택은 이 executor에서 직렬 실행한다.
    if (solve_future_.valid()) return;
    if (!state_) {
      PublishPipelineStatus("deferred", "no_state");
      return;
    }
    if (!StateFresh()) {
      PublishPipelineStatus("deferred", "state_not_fresh");
      return;
    }
    if (terrain_ && !Fresh(map_stamp_, map_max_age_)) {
      PublishPipelineStatus("deferred", "map_not_fresh");
      return;
    }
    if (require_map_ && !terrain_) {
      PublishPipelineStatus("deferred", "no_map");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for elevation map");
      return;
    }
    const auto& state = *state_;
    // 일괄 pause 차단은 하지 않는다. 아래에서 미확인 예정 지지를 차단하되,
    // 몸통 시각을 제공하는 경우 현재 지지를 유지하는 유한 horizon을 다시 계산한다.
    const auto stamp_ns = rclcpp::Time(state.header.stamp).nanoseconds();
    if (stamp_ns <= last_planned_ns_) {
      PublishPipelineStatus("deferred", "state_already_planned");
      return;
    }
    if (!epoch_ns_) epoch_ns_ = stamp_ns;
    const Eigen::Quaterniond q(state.base_orientation.w, state.base_orientation.x,
                               state.base_orientation.y, state.base_orientation.z);
    const Eigen::Vector3d ypr = QuatToZyx(q);
    Input input = nominal_input_;
    input.frame = frame_;
    input.terrain = terrain_;
    input.command = effective_command;
    if (state.body_clock_valid) input.body_time = state.body_time;
    input.gait_time = static_cast<double>(stamp_ns - *epoch_ns_) * 1e-9;
    if (state.gait_clock_valid) {
      input.gait_time = state.gait_time;
      const auto nominal = MakeHorizon(input.gait_time, robot_.period, robot_.duty);
      // WBC stance를 지지로 유지하고, 아직 stance가 아닌 예정 지지만 기다린다.
      // 추정 접촉이 OFF로 바뀌어도 이미 확인된 stance를 취소하지 않는다.
      bool missing_support = false;
      std::array<bool, 4> supports{};
      for (int leg = 0; leg < 4; ++leg) {
        supports[leg] = state.contact_confirmed[leg];
        if (nominal.front().contacts[leg] && !supports[leg]) missing_support = true;
      }
      // 몸통 시각을 제공하는 WBC가 아직 걷고 있으면 스윙을 마친 발은 곧 닿을 지지로 보고
      // 예정 접촉 순서대로 계획한다. WBC가 이륙 경계에서 멈춘 뒤에만 유지 계획으로 바꾼다.
      if (missing_support && state.body_clock_valid && !state.gait_paused) {
        missing_support = false;
      }
      if (missing_support) {
        if (!state.body_clock_valid) {
          PublishPipelineStatus("deferred", "support_unconfirmed");
          return;
        }
        if (std::count(supports.begin(), supports.end(), true) < 2) {
          PublishPipelineStatus("deferred", "fewer_than_two_confirmed_supports");
          return;
        }
        // 착지 시각을 예측해 지지로 가정하지 않는다. 이번 0.8초 계획은 현재
        // 지지를 유지하며, 실제 착지가 확인되면 즉시 다음 스윙 계획으로 갱신한다.
        input.gait_hold_duration = robot_.period;
        input.hold_contacts = supports;
      }
    }
    std::int64_t parent_stamp_ns = state.active_plan_stamp_ns;
    const std::array<SwingReference, 4>* committed_swings = &swing_references_;
    if (state.gait_clock_valid && state.active_plan_stamp_ns >= state.gait_epoch_ns &&
        !published_plans_.empty()) {
      const auto* active = ActivePlan();
      if (!active) {
        PublishPipelineStatus("deferred", "active_plan_not_in_history");
        return;
      }
      // 채택 소식을 기다리지 않고 방금 발행한 계획에 이어 붙인다. 재개 시각과 진행 중인
      // 스윙 목표도 그 계획에서 읽어야 채택 후 실행과 일치한다.
      if (const auto* pending_plan = PendingPublishedPlan(state)) {
        active = pending_plan;
        parent_stamp_ns = pending_plan->stamp_ns;
        committed_swings = &pending_plan->swings;
      }
      // 몸통 궤적은 측정 상태에서 다시 시작한다(폐루프). 이전 계획에 하드 고정하던
      // reference_prefix는 추적 오차를 영원히 누적시켜 제거했다. prefix_duration은
      // 착지 재개 시각을 계산한다. WBC의 계획 채택 마감으로 사용하지 않는다.
      input.prefix_duration = 0.1 + 2 * sample_dt_;
      if (touchdown_resume_delay_ > 0) input.prefix_duration = touchdown_resume_delay_;
      // legacy는 정지한 기준점에 연결한다. 별도 몸통 시각은 계산 중에도 진행한다.
      if (state.gait_paused && !state.body_clock_valid) input.prefix_duration = 0;
      if (state.body_clock_valid && state.gait_paused &&
          input.gait_hold_duration == 0) {
        input.gait_hold_duration = input.prefix_duration;
        input.hold_contacts = state.contact_confirmed;
        const auto& context = active->body.seed_context;
        // 이미 채택한 재개 계획의 시각을 유지한다. 매 재계획마다 prefix만큼
        // 재개를 연기하면 발이 영원히 멈추므로 몸통 인계 시각과 구분한다.
        if (context.body_time && context.gait_hold_duration > 0 &&
            context.gait_hold_duration < robot_.period &&
            context.hold_contacts == input.hold_contacts) {
          input.gait_hold_duration = std::max(0.0,
              BodyTime(context) + context.gait_hold_duration - BodyTime(input));
        }
      }
      // prefix 고정이 없으므로 이전 계획 horizon이 짧아도 재계획을 막지 않는다.
    }
    input.contact_estimated = state.contact_estimated;
    input.position << state.com_position.x, state.com_position.y, state.com_position.z,
                      ypr[0], ypr[1], ypr[2];
    // wire는 world 각속도, 최적화 변수는 ZYX Euler 변화율이다.
    const Eigen::Vector3d omega_body = q.normalized().conjugate() * Eigen::Vector3d(
        state.base_angular_velocity.x, state.base_angular_velocity.y, state.base_angular_velocity.z);
    const double pitch = ypr[1], roll = ypr[2];
    if (std::abs(std::cos(pitch)) < 0.1) {
      PublishPipelineStatus("deferred", "euler_singularity");
      return;
    }
    const double yaw_rate = (std::sin(roll) * omega_body.y() +
                             std::cos(roll) * omega_body.z()) / std::cos(pitch);
    const double pitch_rate = std::cos(roll) * omega_body.y() - std::sin(roll) * omega_body.z();
    const double roll_rate = omega_body.x() + std::sin(pitch) * yaw_rate;
    input.velocity << state.com_velocity.x, state.com_velocity.y, state.com_velocity.z,
                      yaw_rate, pitch_rate, roll_rate;
    // 반주기 이상 쌓인 경우에만 capture 보정을 활성화한다(기립 직후 과도 상태 배제).
    if (!velocity_history_.empty() &&
        velocity_history_.back().first - velocity_history_.front().first >=
            0.5 * robot_.period) {
      Eigen::Vector2d velocity_sum = Eigen::Vector2d::Zero();
      for (const auto& sample : velocity_history_) velocity_sum += sample.second;
      input.average_velocity =
          velocity_sum / static_cast<double>(velocity_history_.size());
    }
    for (int leg = 0; leg < 4; ++leg) {
      const auto& foot = state.foot_position[leg];
      input.feet.row(leg) << foot.x, foot.y, foot.z;
    }
    // 높이 기준 보정은 지형 모양을 보존하므로 스윙 지도와 착지 지도에 함께 적용한다.
    if (support_patch_enabled_ && support_datum_half_width_ > 0 && input.terrain) {
      support_datum_memory_.AddTo(
          &*input.terrain, rclcpp::Time(state.header.stamp).seconds(),
          support_patch_max_age_sec_);
    }
    const auto swing_terrain = input.terrain;
    if (support_patch_enabled_ && input.terrain) {
      const int count = support_patch_memory_.ApplyTo(
          &*input.terrain, rclcpp::Time(state.header.stamp).seconds(),
          support_patch_max_age_sec_);
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
                          "Support contact memory: %d cells, half-width %.3f m (planner input only)",
                          count, support_patch_half_width_);
    }
    if (state.gait_clock_valid && !CommitActiveSwingFootholds(robot_, *committed_swings, &input)) {
      PublishPipelineStatus("deferred", "active_swing_reference_missing");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                          "waiting: no matching committed reference for active swing");
      return;
    }
    // 성공·실패와 관계없이 같은 상태는 한 번만 계산한다.
    last_planned_ns_ = stamp_ns;
    retry_requested_ = false;
    pending_solve_ = PendingSolve{input, state, map_stamp_, generation_,
                                  touchdown_stop_, swing_terrain};
    pending_solve_->state_receive_time = state_receive_time_;
    pending_solve_->parent_stamp_ns = parent_stamp_ns;
    ++attempt_seq_;
    solve_state_stamp_ns_ = stamp_ns;
    solve_start_ns_ = now().nanoseconds();
    solve_end_ns_ = 0;
    completion_dispatch_ns_ = 0;
    PublishPipelineStatus("solve_started", "none");
    std::optional<Result> seed = previous_;
    if (seed && warm_start_drop_after_failures_ > 0 &&
        consecutive_solve_failures_ >= warm_start_drop_after_failures_) {
      seed.reset();
      PublishPipelineStatus("warm_start_dropped", "consecutive_solve_failures");
    }
    std::promise<std::pair<Result, std::int64_t>> completed;
    solve_future_ = completed.get_future();
    solve_worker_ = std::async(std::launch::async,
        [robot = robot_, input = std::move(input), settings = settings_,
         previous = std::move(seed), solver = solver_, clock = get_clock(),
         writer = snapshot_writer_, start_ns = solve_start_ns_, state_ns = stamp_ns,
         map_ns = rclcpp::Time(map_stamp_).nanoseconds(),
         completed = std::move(completed), completion = completion_]() mutable {
          Result result;
          try {
            const Result* seed = nullptr;
            if (previous) seed = &*previous;
            result = solver(robot, input, settings, seed);
          } catch (const std::exception& error) {
            result.status = std::string("solve_exception: ") + error.what();
          }
          const auto end_ns = clock->now().nanoseconds();
          std::optional<SolverSnapshot> snapshot;
          // 100ms는 저장 선별값이다. 계산·발행·채택 마감이 아니다.
          if (writer && (!result.success || result.elapsed >= 0.1)) {
            snapshot.emplace();
            snapshot->solve_start_ns = start_ns;
            snapshot->state_stamp_ns = state_ns;
            snapshot->map_stamp_ns = map_ns;
            snapshot->robot = std::move(robot);
            snapshot->input = std::move(input);
            snapshot->settings = settings;
            snapshot->previous = std::move(previous);
            snapshot->status = result.status;
            snapshot->elapsed = result.elapsed;
            snapshot->attempts = result.solver_attempts;
          }
          // 파일 직렬화·쓰기 전에 완료를 알린다. 진단 오류로 계획을 취소하지 않는다.
          completed.set_value(std::make_pair(std::move(result), end_ns));
          completion->Notify();
          if (snapshot) writer->Submit(std::move(*snapshot));
        });
  }

  // SQP 없이 만드는 감속 유지 계획: 현재 측정 상태에서 등감속으로 horizon 끝
  // 속도 0, 발은 측정 위치 고정, 접촉은 확인 지지 유지(hold 계약). 보행 재개는
  // 여전히 실제 solve가 담당하며, 이 계획은 공급 공백 동안 몸만 세운다.
  static Result BuildBrakePlan(const Robot& robot, const Input& input) {
    Result plan;
    Phase phase;
    phase.start = 0.0;
    phase.duration = robot.period;
    phase.contacts = {true, true, true, true};
    if (input.hold_contacts) phase.contacts = *input.hold_contacts;
    plan.phases.push_back(phase);
    Eigen::Matrix<double, 6, 5> coefficients = Eigen::Matrix<double, 6, 5>::Zero();
    for (int axis = 0; axis < 6; ++axis) {
      coefficients(axis, 0) = input.position[axis];
      coefficients(axis, 1) = input.velocity[axis];
      // v(T) = 0 등감속. 0.6 m/s에서 0.75 m/s² 수준의 완만한 제동이다.
      coefficients(axis, 2) = -input.velocity[axis] / (2.0 * robot.period);
    }
    plan.coefficients.push_back(coefficients);
    plan.margins.push_back(0.0);
    plan.footholds = input.feet;
    plan.success = true;
    plan.status = "brake_fallback";
    plan.stage = "complete";
    plan.seed_context = {input.gait_time, robot.period, robot.duty, input.frame,
                         RobotSignature(robot), input.terrain.has_value(), input.feet,
                         TerrainSignature(input.terrain), input.body_time,
                         input.gait_hold_duration, input.hold_contacts};
    return plan;
  }

  // 착지 대기 중 재개 solve가 연속 실패하면 감속 유지 계획을 공급한다. 명령 램프
  // 감속(self-delivering)만으로는 극한 상태의 solve가 살아나지 않는 사례를 끊는다
  // (2026-11-09 21:37 전도: 접촉 확인 후 764ms 동결, 몸 0.42m 선행).
  void MaybePublishBrakeFallback() {
    if (!brake_fallback_enabled_ || !state_) return;
    const auto state = *state_;
    if (!state.gait_clock_valid || !state.body_clock_valid || !state.gait_paused) return;
    if (!StateFresh()) return;
    if (last_published_stamp_ns_ <= 0) return;
    const double stall =
        static_cast<double>(rclcpp::Time(state.header.stamp).nanoseconds() -
                            last_published_stamp_ns_) * 1e-9;
    if (stall < brake_fallback_stall_sec_) return;
    int supports = 0;
    for (int leg = 0; leg < 4; ++leg) {
      if (state.contact_confirmed[leg]) ++supports;
    }
    if (supports < 2) return;
    const Eigen::Quaterniond q(state.base_orientation.w, state.base_orientation.x,
                               state.base_orientation.y, state.base_orientation.z);
    const Eigen::Vector3d ypr = QuatToZyx(q.normalized());
    const double pitch = ypr[1], roll = ypr[2];
    if (std::abs(std::cos(pitch)) < 0.1) return;
    Input input = nominal_input_;
    input.frame = frame_;
    input.command.setZero();
    input.gait_time = state.gait_time;
    input.body_time = state.body_time;
    input.gait_hold_duration = robot_.period;
    input.hold_contacts = state.contact_confirmed;
    input.contact_estimated = state.contact_estimated;
    input.position << state.com_position.x, state.com_position.y, state.com_position.z,
                      ypr[0], ypr[1], ypr[2];
    const Eigen::Vector3d omega_body = q.normalized().conjugate() * Eigen::Vector3d(
        state.base_angular_velocity.x, state.base_angular_velocity.y,
        state.base_angular_velocity.z);
    const double yaw_rate = (std::sin(roll) * omega_body.y() +
                             std::cos(roll) * omega_body.z()) / std::cos(pitch);
    const double pitch_rate = std::cos(roll) * omega_body.y() -
                              std::sin(roll) * omega_body.z();
    const double roll_rate = omega_body.x() + std::sin(pitch) * yaw_rate;
    input.velocity << state.com_velocity.x, state.com_velocity.y, state.com_velocity.z,
                      yaw_rate, pitch_rate, roll_rate;
    for (int leg = 0; leg < 4; ++leg) {
      const auto& foot = state.foot_position[leg];
      input.feet.row(leg) << foot.x, foot.y, foot.z;
    }
    if (!input.position.allFinite() || !input.velocity.allFinite() ||
        !input.feet.allFinite()) return;
    const Result plan = BuildBrakePlan(robot_, input);
    active_frame_ = state.header.frame_id;
    Publish(plan, input, state);
    // previous_(다음 solve warm start)는 마지막 실제 성공해를 유지한다.
    PublishPipelineStatus("brake_fallback", "published");
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "brake fallback plan published after %.0f ms publish stall",
                         stall * 1000.0);
  }

  void CompleteSolve() {
    if (!solve_future_.valid() ||
        solve_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    completion_dispatch_ns_ = now().nanoseconds();
    // 시각 역행은 완료 직전에도 검사해 이전 실행의 결과를 채택하지 않는다.
    if (last_clock_ns_ > now().nanoseconds()) OnTimer();
    auto completed = solve_future_.get();
    Result& result = completed.first;
    solve_end_ns_ = completed.second;
    auto pending = std::move(*pending_solve_);
    pending_solve_.reset();
    const auto& state = pending.state;
    const auto& input = pending.input;
    bool publishable = result.success;
    const char* reason = "solve_failed";
    if (publishable) {
      publishable = pending.generation == generation_ && state_.has_value();
      reason = "state_reset_during_solve";
    }
    if (publishable) {
      // 시작 snapshot의 나이를 계산 기한으로 사용하지 않는다. 최신 입력만 확인한다.
      publishable = StateFresh();
      reason = "state_not_fresh_after_solve";
    }
    if (publishable) {
      publishable = pending.touchdown_stop == touchdown_stop_;
      reason = "touchdown_stop_changed_after_solve";
    }
    if (publishable && state.gait_clock_valid) {
      publishable = pending.parent_stamp_ns == state_->active_plan_stamp_ns;
      reason = "active_plan_changed_after_solve";
      if (pending.parent_stamp_ns != state.active_plan_stamp_ns) {
        reason = "predicted_parent_not_adopted";
      }
      if (publishable) {
        const auto before = MakeHorizon(state.gait_time, robot_.period, robot_.duty);
        const auto after = MakeHorizon(state_->gait_time, robot_.period, robot_.duty);
        // 추정 접촉 변동만으로 WBC stance가 유지된 계획을 버리지 않는다.
        publishable = before.front().contacts == after.front().contacts &&
                      state.contact_confirmed == state_->contact_confirmed &&
                      (!state.body_clock_valid || state.gait_paused == state_->gait_paused);
        reason = "contact_phase_changed_after_solve";
      }
    }
    if (publishable) {
      publishable = !input.terrain || (terrain_ && Fresh(map_stamp_, map_max_age_));
      reason = "map_not_fresh_after_solve";
    }
    // 명령은 계산 입력의 snapshot이다. 새 명령 수신은 성공해 발행을 취소하지 않는다.
    if (result.success) consecutive_solve_failures_ = 0;
    if (!result.success) {
      ++consecutive_solve_failures_;
      // 실패 결과는 보관하지 않는다. 다음 상태에서는 마지막 발행 성공해를 사용한다.
      PublishSolveStatus(result, pending, false, "solve_failed");
      PublishPipelineStatus("solve_failed", result.status.c_str());
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "solve failed: %s", result.status.c_str());
      retry_requested_ = true;
      // 착지 대기 중 실패가 이어져 발행이 정체되면 감속 유지 계획으로 공백을 메운다.
      MaybePublishBrakeFallback();
    } else if (!publishable) {
      PublishSolveStatus(result, pending, false, reason);
      PublishPipelineStatus("publish_deferred", reason);
      retry_requested_ = true;
    } else {
      active_frame_ = state.header.frame_id;
      const HeightMap* swing_terrain = nullptr;
      if (pending.swing_terrain) {
        swing_terrain = &*pending.swing_terrain;
      }
      // 큰 진단 배열이 실행 계획 이력과 다음 warm start에 복제되지 않게 분리한다.
      auto diagnostics = std::move(result.solver_attempts);
      // 발행 메시지의 부모는 이 계산이 이어 붙인 계획이다(예측 포함).
      State publish_state = state;
      publish_state.active_plan_stamp_ns = pending.parent_stamp_ns;
      Publish(result, input, publish_state, swing_terrain);
      result.solver_attempts = std::move(diagnostics);
      // 실제 발행한 몸통 곡선을 다음 계산의 초기값으로 보관한다.
      previous_ = published_plans_.back().body;
      PublishSolveStatus(result, pending, true, "published");
    }
    // 진단 지도는 계획 전송 뒤 발행한다. 실패한 계산의 지도 진단도 보존한다.
    if (input.terrain && pending.generation == generation_) {
      PublishCorrectedMap(*input.terrain, pending.map_stamp, result.terrain_snapshot.get());
    }
    // 실패해도 마지막 성공해는 보존한다. Solve 내부가 시간·모델·지형 호환성을 재검사한다.
    // 성공·실패 모두 최신 상태가 있으면 즉시 이어서 계산한다. 없으면 새 상태를 기다린다.
    OnTimer();
  }

  void Publish(const Result& solved, const Input& input,
               const b2_terrain_planner::msg::LocomotionState& state,
               const HeightMap* swing_terrain = nullptr) {
    const rclcpp::Time stamp(state.header.stamp);
    const Feet& feet0 = input.feet;
    // 발 접촉 스케줄은 원래 solver 결과로 만들고 몸통만 정확히 이어 붙인다.
    Result foot_plan = solved;
    if (state.body_clock_valid) {
      foot_plan.phases = MakeHorizon(input.gait_time, robot_.period, robot_.duty);
    }
    const bool hold_gait = input.gait_hold_duration >= robot_.period;
    if (!hold_gait) UpdateSwingReferences(foot_plan, feet0, state, swing_terrain);
    Result r = solved;
    if (input.reference_prefix) {
      r = SpliceBody(*input.reference_prefix,
          BodyTime(input) - BodyTime(input.reference_prefix->seed_context),
          solved, input.prefix_duration);
    }
    double horizon = 0.0;
    for (const auto& p : r.phases) horizon += p.duration;
    const int n = std::max(1, static_cast<int>(std::round(horizon / sample_dt_)) + 1);

    b2_terrain_planner::msg::LocomotionPlan msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = active_frame_;
    // WBC가 활성 계획을 들고 있으면 거기에 체이닝한다. prefix 고정과는 무관하다.
    const bool has_parent = state.gait_clock_valid &&
        state.active_plan_stamp_ns >= state.gait_epoch_ns && state.active_plan_stamp_ns > 0;
    msg.parent_plan_stamp_ns = 0;
    if (has_parent) msg.parent_plan_stamp_ns = state.active_plan_stamp_ns;
    msg.handover_gait_time = input.gait_time;
    if (has_parent && !state.body_clock_valid) {
      msg.handover_gait_time += input.prefix_duration;
    }
    msg.body_clock_valid = state.body_clock_valid;
    msg.body_time = BodyTime(input);
    msg.handover_body_time = BodyTime(input) + input.prefix_duration;
    msg.gait_resume_body_time = BodyTime(input) + input.gait_hold_duration;
    msg.gait_duration = robot_.period - input.gait_hold_duration;
    msg.hold_gait = hold_gait;
    for (std::size_t k = 0; k < r.phases.size(); ++k) {
      msg.body_breaks.push_back(r.phases[k].start);
      for (int axis = 0; axis < 6; ++axis) {
        for (int power = 0; power < 5; ++power) {
          msg.body_coefficients.push_back(r.coefficients[k](axis, power));
        }
      }
    }
    msg.body_breaks.push_back(horizon);
    msg.dt = sample_dt_;
    msg.gait_clock_valid = state.gait_clock_valid;
    msg.gait_epoch_ns = state.gait_epoch_ns;
    msg.gait_time = r.seed_context.gait_time;
    msg.gait_period = robot_.period;
    msg.gait_duty = robot_.duty;
    msg.num_samples = n;
    msg.base_pose.resize(n);
    msg.base_twist.resize(n);
    msg.foot_position.resize(static_cast<size_t>(4) * n);
    msg.foot_velocity.resize(static_cast<size_t>(4) * n);
    msg.foot_acceleration.resize(static_cast<size_t>(4) * n);
    msg.foot_contact.resize(static_cast<size_t>(4) * n);
    for (int i = 0; i < n; ++i) {
      const double t = std::min(static_cast<double>(i) * sample_dt_, horizon);
      const Vector6 pose = Evaluate(r, t, 0);
      const Vector6 vel = Evaluate(r, t, 1);
      auto& bp = msg.base_pose[i];
      bp.position.x = pose[0]; bp.position.y = pose[1]; bp.position.z = pose[2];
      const Eigen::Quaterniond bq = ZyxToQuat(pose[3], pose[4], pose[5]);
      bp.orientation.x = bq.x(); bp.orientation.y = bq.y();
      bp.orientation.z = bq.z(); bp.orientation.w = bq.w();
      auto& bt = msg.base_twist[i];
      bt.linear.x = vel[0]; bt.linear.y = vel[1]; bt.linear.z = vel[2];
      bt.angular.x = vel[5]; bt.angular.y = vel[4]; bt.angular.z = vel[3];  // euler rate (roll,pitch,yaw)
      for (int leg = 0; leg < 4; ++leg) {
        double foot_time = t;
        if (state.body_clock_valid) foot_time = std::min(t, msg.gait_duration);
        SwingReference::Kinematics foot;
        foot.position = feet0.row(leg).transpose();
        bool contact = state.contact_confirmed[leg];
        if (!hold_gait) {
          const auto sample = FootAt(foot_plan, feet0, leg, foot_time);
          foot = sample.first;
          contact = sample.second;
        }
        const size_t fi = static_cast<size_t>(i) * 4 + leg;
        AssignVector(foot.position, &msg.foot_position[fi]);
        AssignVector(foot.velocity, &msg.foot_velocity[fi]);
        AssignVector(foot.acceleration, &msg.foot_acceleration[fi]);
        msg.foot_contact[fi] = contact;
      }
    }
    published_plans_.push_back(PublishedPlan{stamp.nanoseconds(), r, swing_references_,
                                             msg.parent_plan_stamp_ns});
    if (published_plans_.size() > 32) published_plans_.pop_front();
    plan_pub_->publish(msg);
    last_publish_ns_ = now().nanoseconds();
    last_published_stamp_ns_ = stamp.nanoseconds();
    PublishPipelineStatus("published", "none");
    if (publish_markers_) PublishMarkers(msg, r, stamp);
  }

  static std_msgs::msg::ColorRGBA Color(double r, double g, double b, double a = 1.0) {
    std_msgs::msg::ColorRGBA c;
    c.r = r; c.g = g; c.b = b; c.a = a;
    return c;
  }

  // RViz 마커: 몸통 궤적(라인), 네 발 궤적(라인), footholds(구). odom 프레임으로 elevation map 위에 겹침.
  void PublishMarkers(const b2_terrain_planner::msg::LocomotionPlan& plan,
                      const Result& r, const rclcpp::Time& stamp) {
    static const std::array<std_msgs::msg::ColorRGBA, 4> leg_color{
        Color(0.2, 0.4, 1.0), Color(0.2, 0.85, 1.0),
        Color(0.2, 0.9, 0.3), Color(1.0, 0.35, 0.2)};
    static const std::array<std::string, 4> leg_name{"FL", "FR", "RL", "RR"};
    const int n = static_cast<int>(plan.base_pose.size());
    visualization_msgs::msg::MarkerArray arr;

    // RViz 전용 시각은 로컬 표시 시계에 맞춘다. LocomotionPlan은 원본 시각을 유지한다.
    rclcpp::Time marker_stamp = stamp;
    if (use_receive_time_) marker_stamp = now();
    auto make = [&](const std::string& ns, int id, int type) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = active_frame_;
      m.header.stamp = marker_stamp;
      m.ns = ns; m.id = id; m.type = type;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.lifetime = rclcpp::Duration::from_seconds(2.0 / std::max(1.0, plan_rate_hz_));
      return m;
    };

    // 몸통 궤적.
    auto body = make("body_path", 0, visualization_msgs::msg::Marker::LINE_STRIP);
    body.scale.x = 0.012;
    body.color = Color(1.0, 0.95, 0.1);
    for (int i = 0; i < n; ++i) body.points.push_back(plan.base_pose[i].position);
    arr.markers.push_back(body);

    // 네 발 궤적(스윙 arc 포함).
    for (int leg = 0; leg < 4; ++leg) {
      auto path = make("foot_path_" + leg_name[leg], leg,
                       visualization_msgs::msg::Marker::LINE_STRIP);
      path.scale.x = 0.008;
      path.color = leg_color[leg];
      for (int i = 0; i < n; ++i)
        path.points.push_back(plan.foot_position[static_cast<size_t>(i) * 4 + leg]);
      arr.markers.push_back(path);
    }

    // footholds(최종 착지점) 구.
    auto fh = make("footholds", 0, visualization_msgs::msg::Marker::SPHERE_LIST);
    fh.scale.x = fh.scale.y = fh.scale.z = 0.05;
    fh.color = Color(1.0, 0.5, 0.0);
    for (int leg = 0; leg < 4; ++leg) {
      geometry_msgs::msg::Point p;
      p.x = r.footholds(leg, 0); p.y = r.footholds(leg, 1); p.z = r.footholds(leg, 2);
      fh.points.push_back(p);
      fh.colors.push_back(leg_color[leg]);
    }
    arr.markers.push_back(fh);

    marker_pub_->publish(arr);
  }

  std::string last_pipeline_log_key_;
  std::chrono::steady_clock::time_point last_pipeline_log_time_;

  // 상태.
  Robot robot_;
  Input nominal_input_;
  Settings settings_;
  Eigen::Vector3d command_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d applied_command_ = Eigen::Vector3d::Zero();
  bool touchdown_stop_ = false;
  std::optional<double> command_ramp_time_;
  double command_linear_accel_ = 0.5;
  double command_angular_accel_ = 0.5;
  bool station_keeping_enabled_ = false;
  double station_keeping_gain_ = 0.5;
  double station_keeping_max_velocity_ = 0.06;
  std::optional<Eigen::Vector2d> hold_anchor_;
  // capture 보정용 (stamp_sec, CoM XY 속도) 기록. 보행주기 창으로 유지한다.
  std::deque<std::pair<double, Eigen::Vector2d>> velocity_history_;
  // 착지 대기 중 solve 연속 실패 시 감속 유지 계획 공급.
  bool brake_fallback_enabled_ = false;
  double brake_fallback_stall_sec_ = 0.25;
  std::deque<PublishedPlan> published_plans_;
  std::string command_topic_;
  double command_timeout_ = 0.25;
  std::optional<builtin_interfaces::msg::Time> command_stamp_;
  std::optional<std::chrono::steady_clock::time_point> command_receive_time_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr effective_command_pub_;
  std::optional<HeightMap> terrain_;
  std::optional<b2_terrain_planner::msg::LocomotionState> state_;
  std::optional<std::chrono::steady_clock::time_point> state_receive_time_;
  builtin_interfaces::msg::Time map_stamp_;
  std::optional<int64_t> epoch_ns_;
  int64_t last_clock_ns_ = 0, last_planned_ns_ = -1;
  std::optional<Result> previous_;
  int warm_start_drop_after_failures_ = 2;
  double parent_prediction_timeout_ = 0.0;
  int consecutive_solve_failures_ = 0;
  std::function<Result(const Robot&, const Input&, const Settings&, const Result*)> solver_ = Solve;
  std::future<std::pair<Result, std::int64_t>> solve_future_;
  std::shared_ptr<SolverSnapshotWriter> snapshot_writer_;
  std::string diagnostic_directory_;
  std::future<void> solve_worker_;
  std::shared_ptr<SolveCompletion> completion_;
  std::int64_t completion_dispatch_ns_ = 0;
  std::optional<PendingSolve> pending_solve_;
  std::uint64_t generation_ = 0;
  bool retry_requested_ = false;
  std::int64_t solve_state_stamp_ns_ = 0;

  // 파라미터.
  std::string state_topic_, state_frame_, map_topic_, elevation_layer_, plan_topic_, frame_;
  std::string active_frame_ = "odom";
  StepSwingSettings step_swing_;
  double swing_terrain_clearance_ = 0.03;
  double foot_radius_ = kDefaultFootRadius;
  double plan_rate_hz_ = 10.0, sample_dt_ = 0.02, swing_height_ = 0.10;
  double touchdown_resume_delay_ = -1.0;
  bool require_map_ = true;
  bool support_patch_enabled_ = false;
  double support_patch_half_width_ = 0.025;
  double support_patch_max_age_sec_ = 2.0;
  SupportPatchMemory support_patch_memory_;
  double support_datum_half_width_ = 0.0;
  SupportPatchMemory support_datum_memory_;
  bool use_receive_time_ = false;
  double state_max_age_ = 0.25, map_max_age_ = 1.0;

  rclcpp::Subscription<b2_terrain_planner::msg::LocomotionState>::SharedPtr state_sub_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr map_sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr corrected_map_pub_;
  std::optional<std::chrono::steady_clock::time_point> last_corrected_map_publish_;
  rclcpp::Publisher<b2_terrain_planner::msg::LocomotionPlan>::SharedPtr plan_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr solve_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pipeline_status_pub_;
  std::uint64_t pipeline_event_seq_ = 0, attempt_seq_ = 0;
  std::int64_t solve_start_ns_ = 0, solve_end_ns_ = 0;
  std::int64_t last_publish_ns_ = 0, last_published_stamp_ns_ = 0;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  bool publish_markers_ = true;
  rclcpp::TimerBase::SharedPtr timer_;
  std::array<SwingReference, 4> swing_references_{};

};

#ifndef B2_TERRAIN_PLANNER_NO_MAIN
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TerrainPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
