#include "indooruav_core/event_response.h"
#include "indooruav_core/event.h"
#include "indooruav_core/state_machine.h"
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <cstdint>
#include <cmath>
#include <map>

namespace {
constexpr uint64_t kStageTimeoutNs = 2000000000ULL;

bool IsTracking(State state) {
    return state == State::Cruise || state == State::Return;
}
const char* RouteDirection(State state) {
    return state == State::Return ? "return" : "forward";
}
}

EventResponder::EventResponder()
    : state_machine_([this](State next) { OnStateTransition(next); }) {
    LoadParameters();
    InitializeServers();
    PublishState();  // Publish initial state (Await)
    PublishCruiseStage("NONE");
}

EventResponder::~EventResponder() {
    // No dynamic memory to clean up.
}

void EventResponder::LoadParameters() {
    nh_.param<std::string>("/indooruav_core/state_machine_event/takeoff_command",
                           event_takeoff_command_service_name_,
                           "indooruav_core/state_machine_event/takeoff_command");
    nh_.param<std::string>("/indooruav_core/state_machine_event/check_passed",
                           event_check_passed_service_name_,
                           "indooruav_core/state_machine_event/check_passed");
    nh_.param<std::string>("/indooruav_core/state_machine_event/takeoff_complete",
                           event_takeoff_complete_service_name_,
                           "indooruav_core/state_machine_event/takeoff_complete");
    nh_.param<std::string>("/indooruav_core/state_machine_event/cruise_complete",
                           event_cruise_complete_service_name_,
                           "indooruav_core/state_machine_event/cruise_complete");
    nh_.param<std::string>("/indooruav_core/state_machine_event/land_complete",
                           event_land_complete_service_name_,
                           "indooruav_core/state_machine_event/land_complete");
    nh_.param<std::string>("/indooruav_core/state_machine_event/charge_complete",
                           event_charge_complete_service_name_,
                           "indooruav_core/state_machine_event/charge_complete");
    nh_.param<std::string>("/indooruav_core/state_machine_event/data_collection_start",
                           event_data_collection_start_service_name_,
                           "indooruav_core/state_machine_event/data_collection_start");
    nh_.param<std::string>("/indooruav_core/state_machine_event/data_collection_complete",
                           event_data_collection_complete_service_name_,
                           "indooruav_core/state_machine_event/data_collection_complete");
    nh_.param<std::string>("/indooruav_core/state_machine_event/check_failed",
                           event_check_failed_service_name_,
                           "indooruav_core/state_machine_event/check_failed");
    nh_.param<std::string>("/indooruav_core/state_machine_event/pause",
                           event_pause_service_name_,
                           "indooruav_core/state_machine_event/pause");
    nh_.param<std::string>("/indooruav_core/state_machine_event/resume",
                           event_resume_service_name_,
                           "indooruav_core/state_machine_event/resume");
    nh_.param<std::string>("/indooruav_core/state_machine_event/return",
                           event_return_service_name_,
                           "indooruav_core/state_machine_event/return");
    nh_.param<std::string>("/indooruav_core/state_machine_event/return_complete",
                           event_return_complete_service_name_,
                           "indooruav_core/state_machine_event/return_complete");
}

void EventResponder::InitializeServers() {
    state_pub_ = nh_.advertise<std_msgs::String>(
        "/indooruav_core/state_machine/state", 1, true);
    cruise_stage_pub_ = nh_.advertise<std_msgs::String>(
        "/indooruav_core/state_machine/cruise_stage", 1, true);
    cruise_stage_sub_ = nh_.subscribe("/indooruav_controller/waypoint_tracker/cruise_stage",
                                      1, &EventResponder::OnCruiseStage, this);
    cruise_stage_timer_ = nh_.createSteadyTimer(ros::WallDuration(0.1),
        &EventResponder::ExpireCruiseStage, this, false, false);

    forward_health_sub_ = nh_.subscribe("/indooruav/avoidance/forward_pause/status",
                                        5, &EventResponder::OnForwardHealth, this);
    forward_health_timer_ = nh_.createSteadyTimer(ros::WallDuration(.05),
        &EventResponder::MonitorForwardHealth, this);

    detour_health_sub_ = nh_.subscribe("/indooruav/avoidance/detour/status",
                                      5, &EventResponder::OnDetourHealth, this);
    detour_tracker_sub_ = nh_.subscribe("/indooruav/avoidance/detour/tracker_status",
                                       5, &EventResponder::OnDetourTrackerStatus, this);
    detour_health_timer_ = nh_.createSteadyTimer(ros::WallDuration(.05),
        &EventResponder::MonitorDetourHealth, this);

    event_takeoff_command_server_ =
        nh_.advertiseService(event_takeoff_command_service_name_,
                             &EventResponder::HandleTakeoffCommand,
                             this);
    event_check_passed_server_ =
        nh_.advertiseService(event_check_passed_service_name_,
                             &EventResponder::HandleCheckPassed,
                             this);
    event_takeoff_complete_server_ =
        nh_.advertiseService(event_takeoff_complete_service_name_,
                             &EventResponder::HandleTakeoffComplete,
                             this);
    event_cruise_complete_server_ =
        nh_.advertiseService(event_cruise_complete_service_name_,
                             &EventResponder::HandleCruiseComplete,
                             this);
    event_land_complete_server_ =
        nh_.advertiseService(event_land_complete_service_name_,
                             &EventResponder::HandleLandComplete,
                             this);
    event_charge_complete_server_ =
        nh_.advertiseService(event_charge_complete_service_name_,
                             &EventResponder::HandleChargeComplete,
                             this);
    event_data_collection_start_server_ =
        nh_.advertiseService(event_data_collection_start_service_name_,
                             &EventResponder::HandleDataCollectionStart,
                             this);
    event_data_collection_complete_server_ =
        nh_.advertiseService(event_data_collection_complete_service_name_,
                             &EventResponder::HandleDataCollectionComplete,
                             this);
    event_check_failed_server_ =
        nh_.advertiseService(event_check_failed_service_name_,
                             &EventResponder::HandleCheckFailed,
                             this);
    event_pause_server_ =
        nh_.advertiseService(event_pause_service_name_,
                             &EventResponder::HandlePause,
                             this);
    event_resume_server_ =
        nh_.advertiseService(event_resume_service_name_,
                             &EventResponder::HandleResume,
                             this);
    event_return_server_ =
        nh_.advertiseService(event_return_service_name_,
                             &EventResponder::HandleReturn,
                             this);
    event_return_complete_server_ =
        nh_.advertiseService(event_return_complete_service_name_,
                             &EventResponder::HandleReturnComplete,
                             this);
}

bool EventResponder::HandleTakeoffCommand(std_srvs::Empty::Request& request,
                                          std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    if (state_machine_.GetState() == State::Await) {
        BeginCruiseTask();
    }
    state_machine_.HandleEvent(Event::TakeoffCommand);
    PublishState();
    return true;
}

bool EventResponder::HandleCheckPassed(std_srvs::Empty::Request& request,
                                       std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    // TODO: implement check passed event handling.
    state_machine_.HandleEvent(Event::CheckPassed);
    PublishState();
    return true;
}

bool EventResponder::HandleTakeoffComplete(std_srvs::Empty::Request& request,
                                           std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    // TODO: implement takeoff complete event handling.
    state_machine_.HandleEvent(Event::TakeoffComplete);
    PublishState();
    return true;
}

bool EventResponder::HandleCruiseComplete(
    ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>& event) {
    const auto& headers = event.getConnectionHeader();
    const auto task = headers.find("indooruav_task_id");
    if (task != headers.end() &&
        (cruise_task_id_.empty() || task->second != cruise_task_id_ ||
         state_machine_.GetState() != State::Cruise)) {
        ROS_WARN("Cruise completion rejected: missing or superseded task.");
        return false;
    }
    state_machine_.HandleEvent(Event::CruiseComplete);
    PublishState();
    return true;
}

bool EventResponder::HandleLandComplete(std_srvs::Empty::Request& request,
                                        std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    // TODO: implement land complete event handling.
    state_machine_.HandleEvent(Event::LandComplete);
    PublishState();
    return true;
}

bool EventResponder::HandleChargeComplete(std_srvs::Empty::Request& request,
                                          std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    // TODO: implement charge complete event handling.
    state_machine_.HandleEvent(Event::ChargeComplete);
    PublishState();
    return true;
}

bool EventResponder::HandleDataCollectionStart(std_srvs::Empty::Request& request,
                                               std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    // TODO: implement data collection start event handling.
    state_machine_.HandleEvent(Event::DataCollectionStart);
    PublishState();
    return true;
}

bool EventResponder::HandleDataCollectionComplete(std_srvs::Empty::Request& request,
                                                  std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    // TODO: implement data collection complete event handling.
    state_machine_.HandleEvent(Event::DataCollectionComplete);
    PublishState();
    return true;
}

bool EventResponder::HandleCheckFailed(std_srvs::Empty::Request& request,
                                        std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    state_machine_.HandleEvent(Event::CheckFailed);
    PublishState();
    return true;
}

bool EventResponder::HandlePause(
    ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>& event) {
    const auto& headers = event.getConnectionHeader();
    const auto task = headers.find("indooruav_task_id");
    const auto direction = headers.find("indooruav_route_direction");
    const auto previous = state_machine_.GetState();
    if (task != headers.end() &&
        (task->second.empty() || task->second != cruise_task_id_ || !IsTracking(previous) ||
         (direction == headers.end() ? previous == State::Return :
                                      direction->second != RouteDirection(previous)))) {
        return false;
    }
    // Legacy operator pause is still a Cruise command. In Return, only the
    // matched detector request (or the internal health timer) can pause.
    if (previous == State::Return && task == headers.end()) return false;
    state_machine_.HandleEvent(Event::PauseCommand);
    PublishState();
    return !IsTracking(previous) || state_machine_.GetState() == State::Paused;
}

bool EventResponder::HandleResume(std_srvs::Empty::Request& request,
                                  std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    const bool was_paused = state_machine_.GetState() == State::Paused;
    state_machine_.HandleEvent(Event::ResumeCommand);
    PublishState();
    return !was_paused || state_machine_.GetState() == State::Cruise;
}

bool EventResponder::HandleReturn(std_srvs::Empty::Request& request,
                                  std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    state_machine_.HandleEvent(Event::ReturnCommand);
    PublishState();
    return state_machine_.GetState() == State::Return;
}

bool EventResponder::HandleReturnComplete(std_srvs::Empty::Request& request,
                                          std_srvs::Empty::Response& response) {
    (void)request;
    (void)response;
    state_machine_.HandleEvent(Event::ReturnComplete);
    PublishState();
    return true;
}

void EventResponder::PublishState() {
    std_msgs::String msg;
    msg.data = ToString(state_machine_.GetState());
    state_pub_.publish(msg);
}

void EventResponder::BeginCruiseTask() {
    LoadForwardFaultMonitor();
    cruise_task_id_ = boost::uuids::to_string(boost::uuids::random_generator()());
    // The legacy Tracker service header requires a three-stage mask alongside the task ID.
    state_machine_.SetCruiseHeaders({{"indooruav_task_id", cruise_task_id_},
                                    {"indooruav_avoidance_mask", "000"}});
}

void EventResponder::OnStateTransition(State state) {
    forward_monitor_stage_.clear();
    detour_monitor_stage_.clear();
    if (IsTracking(state)) {
        // Stage reports must be produced after this direction starts or resumes.
        cruise_entered_at_ = ros::Time::now();
        last_stage_stamp_ = ros::Time();
        if (state == State::Return && !detour_recovery_stage_.empty()) {
            // A retreat intentionally reports NONE until it rejoins the route.
            // Supervise its own evidence rather than requiring an ordinary stage.
            ArmDetourMonitor(detour_recovery_stage_, cruise_entered_at_, true);
        }
        return;
    }
    PublishCruiseStage("NONE");
    if (state == State::Await || state == State::Land) {
        cruise_task_id_.clear();
        state_machine_.SetCruiseHeaders({});
    }
}

void EventResponder::OnCruiseStage(const indooruav_msgs::CruiseStage::ConstPtr& report) {
    if (!IsTracking(state_machine_.GetState()) || cruise_task_id_.empty() ||
        report->task_id != cruise_task_id_) {
        return;
    }
    const auto& stamp = report->header.stamp;
    const auto now = ros::Time::now();
    if (stamp.isZero() || stamp <= cruise_entered_at_ || stamp < last_stage_stamp_ || stamp > now) {
        return;
    }
    const uint64_t age_ns = now.toNSec() - stamp.toNSec();
    if (age_ns >= kStageTimeoutNs) {
        return;
    }
    const auto& stage = report->stage;
    if (stage != "ASCENT" && stage != "ROOF_CRUISE" && stage != "DESCENT" && stage != "NONE") {
        return;
    }
    last_stage_stamp_ = stamp;
    ros::WallDuration remaining;
    remaining.fromNSec(kStageTimeoutNs - age_ns);
    stage_deadline_ = ros::SteadyTime::now() + remaining;
    PublishCruiseStage(stage);
    ObserveForwardStage(*report);
    ObserveDetourStage(*report);
}

void EventResponder::ExpireCruiseStage(const ros::SteadyTimerEvent&) {
    if (ros::SteadyTime::now() >= stage_deadline_) {
        PublishCruiseStage("NONE");
    }
}

void EventResponder::PublishCruiseStage(const std::string& stage) {
    if (stage == cruise_stage_) {
        return;
    }
    cruise_stage_ = stage;
    std_msgs::String msg;
    msg.data = stage;
    cruise_stage_pub_.publish(msg);
    if (stage == "NONE") {
        cruise_stage_timer_.stop();
    } else {
        cruise_stage_timer_.start();
    }
}

// This monitor uses the existing pause event/action on Core's own callback
// queue. It never calls a Core service from a Core callback or issues motion.
void EventResponder::LoadForwardFaultMonitor() {
    forward_monitor_stage_.clear();
    forward_hover_stages_.fill(false);
    forward_detour_stages_.fill(false);
    detour_monitor_stage_.clear();
    detour_recovery_stage_.clear();
    detour_tracker_stamp_ = ros::Time();
    nh_.param("/indooruav_waypoint/waypoint_tracker/forward_fault_monitor_enabled",
              forward_fault_monitor_enabled_, false);
    if (!forward_fault_monitor_enabled_) return;
    bool detour_enabled = false;
    nh_.param("/indooruav_waypoint/waypoint_tracker/forward_detour_enabled", detour_enabled, false);
    const std::string prefix = "/forward_obstacle_pause/";
    const std::array<std::string, 3> stages{{"climb", "roof_cruise", "descend"}};
    for (std::size_t i = 0; i < stages.size(); ++i) {
        std::string mode;
        nh_.param<std::string>(prefix + "forward_pause_modes/" + stages[i], mode, "off");
        forward_hover_stages_[i] = mode == "hover_only";
        forward_detour_stages_[i] = detour_enabled && i != 2 && mode == "stage_avoidance";
    }
    nh_.param(prefix + "max_source_age_s", forward_source_timeout_, .5);
    nh_.param(prefix + "heartbeat_timeout_s", forward_heartbeat_timeout_, .75);
    // 绕行规划包含停稳测量和障碍上方净空确认，允许配置比普通悬停更宽的观察时限；
    // 未配置时保持原有时限不变，普通悬停监视器不受影响。
    detour_source_timeout_ = forward_source_timeout_;
    detour_heartbeat_timeout_ = forward_heartbeat_timeout_;
    nh_.param(prefix + "detour_monitor_source_timeout_s",
              detour_source_timeout_, detour_source_timeout_);
    nh_.param(prefix + "detour_monitor_heartbeat_timeout_s",
              detour_heartbeat_timeout_, detour_heartbeat_timeout_);
    if (!std::isfinite(forward_source_timeout_) || forward_source_timeout_ <= 0 ||
        !std::isfinite(forward_heartbeat_timeout_) || forward_heartbeat_timeout_ <= 0 ||
        !std::isfinite(detour_source_timeout_) || detour_source_timeout_ <= 0 ||
        !std::isfinite(detour_heartbeat_timeout_) || detour_heartbeat_timeout_ <= 0) {
        forward_fault_monitor_enabled_ = false; // Invalid config remains a launch/startup failure.
        ROS_ERROR("Forward fault monitor unavailable: invalid detector freshness configuration.");
    }
}

void EventResponder::ObserveForwardStage(const indooruav_msgs::CruiseStage& report) {
    const std::array<std::string, 3> stages{{"ASCENT", "ROOF_CRUISE", "DESCENT"}};
    bool hover = false;
    for (std::size_t i = 0; i < stages.size(); ++i) {
        if (report.stage == stages[i]) {
            hover = forward_hover_stages_[i] ||
                (state_machine_.GetState() == State::Return && forward_detour_stages_[i]);
        }
    }
    // The hover detector owns the legacy route in either direction.
    // Protected avoidance and temporary routes retain their own fault behavior.
    if (!forward_fault_monitor_enabled_ || !hover || report.avoidance_enabled ||
        report.avoidance_mode != "off") {
        forward_monitor_stage_.clear();
        return;
    }
    if (forward_monitor_stage_ == report.stage) return;
    forward_monitor_stage_ = report.stage;
    forward_stage_started_ = report.header.stamp;
    forward_status_stamp_ = ros::Time();
    const auto now = ros::SteadyTime::now();
    // A fresh scan/TF pair can arrive after the stage report. Grant only the
    // existing sample/heartbeat tolerances, including after a human resume.
    forward_pause_retry_at_ = now;
    forward_observation_deadline_ = now + ros::WallDuration(forward_source_timeout_);
    forward_heartbeat_deadline_ = now + ros::WallDuration(forward_heartbeat_timeout_);
}

void EventResponder::OnForwardHealth(const diagnostic_msgs::DiagnosticArray::ConstPtr& report) {
    const auto state = state_machine_.GetState();
    if (!IsTracking(state) || forward_monitor_stage_.empty()) return;
    const auto now = ros::Time::now();
    if (report->header.stamp.isZero() || report->header.stamp <= forward_status_stamp_ ||
        report->header.stamp > now || (now - report->header.stamp).toSec() >= forward_heartbeat_timeout_) return;
    const diagnostic_msgs::DiagnosticStatus* status = nullptr;
    for (const auto& candidate : report->status) {
        if (candidate.name != "indooruav_avoidance/forward_pause") continue;
        if (status) return;
        status = &candidate;
    }
    if (!status || status->hardware_id != "/forward_obstacle_pause") return;
    std::map<std::string, std::string> fields;
    for (const auto& value : status->values) {
        if (!fields.emplace(value.key, value.value).second) return;
    }
    const auto direction = fields.find("direction");
    if (fields["task_id"] != cruise_task_id_ || fields["stage"] != forward_monitor_stage_ ||
        (direction == fields.end() ? state == State::Return :
                                     direction->second != RouteDirection(state))) return;
    forward_status_stamp_ = report->header.stamp;
    const auto steady = ros::SteadyTime::now();
    forward_heartbeat_deadline_ = steady + ros::WallDuration(
        forward_heartbeat_timeout_ - (now - report->header.stamp).toSec());
    if (fields["observation_valid"] != "true") return;
    const auto& text = fields["source_stamp_ns"];
    if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) return;
    try {
        ros::Time source;
        source.fromNSec(std::stoull(text));
        if (source < forward_stage_started_ || source > now) return;
        const double remaining = forward_source_timeout_ - (now - source).toSec();
        if (remaining > 0) forward_observation_deadline_ = steady + ros::WallDuration(remaining);
    } catch (const std::exception&) {
        // An invalid field cannot refresh the previous scan's original expiry.
    }
}

void EventResponder::MonitorForwardHealth(const ros::SteadyTimerEvent&) {
    const auto now = ros::SteadyTime::now();
    const auto state = state_machine_.GetState();
    if (!IsTracking(state) || forward_monitor_stage_.empty()) return;
    const bool stage_current = cruise_stage_ == forward_monitor_stage_ && now < stage_deadline_;
    if (state == State::Cruise && !stage_current) return;
    if (stage_current && now < forward_observation_deadline_ && now < forward_heartbeat_deadline_) return;
    if (now < forward_pause_retry_at_) return;
    forward_pause_retry_at_ = now + ros::WallDuration(.2);
    ROS_ERROR_THROTTLE(1.0, "Route hover_only observation unavailable; requesting Core pause.");
    state_machine_.HandleEvent(Event::PauseCommand);
    PublishState();
}

void EventResponder::ArmDetourMonitor(const std::string& stage, const ros::Time& started,
                                      bool recovery) {
    detour_monitor_stage_ = stage;
    detour_stage_started_ = started;
    detour_return_recovery_ = recovery;
    detour_status_stamp_ = ros::Time();
    detour_tracker_stamp_ = ros::Time();
    detour_failed_ = false;
    const auto now = ros::SteadyTime::now();
    detour_pause_retry_at_ = now;
    detour_observation_deadline_ = now + ros::WallDuration(detour_source_timeout_);
    detour_heartbeat_deadline_ = now + ros::WallDuration(detour_heartbeat_timeout_);
}

void EventResponder::ObserveDetourStage(const indooruav_msgs::CruiseStage& report) {
    if (!forward_fault_monitor_enabled_) return;
    // NONE is expected while the Tracker is retreating; it must not cancel
    // detour supervision. A verified normal Return stage ends that recovery.
    if (report.stage == "NONE") return;
    if (state_machine_.GetState() == State::Return) {
        detour_monitor_stage_.clear();
        detour_recovery_stage_.clear();
        return;
    }
    bool detour = (report.stage == "ASCENT" && forward_detour_stages_[0]) ||
                  (report.stage == "ROOF_CRUISE" && forward_detour_stages_[1]);
    if (!detour || report.avoidance_enabled || report.avoidance_mode != "off") {
        detour_monitor_stage_.clear();
        detour_recovery_stage_.clear();
        return;
    }
    detour_recovery_stage_ = report.stage;
    if (detour_monitor_stage_ != report.stage) {
        ArmDetourMonitor(report.stage, report.header.stamp, false);
    }
}

namespace {
const diagnostic_msgs::DiagnosticStatus* DetourStatus(
    const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event,
    const char* publisher, const char* name, std::map<std::string, std::string>& fields) {
    const auto report = event.getMessage();
    if (event.getPublisherName() != publisher || !report || report->status.size() != 1) return nullptr;
    const auto& status = report->status.front();
    if (status.name != name) return nullptr;
    for (const auto& value : status.values) {
        if (!fields.emplace(value.key, value.value).second) return nullptr;
    }
    return &status;
}
}

void EventResponder::OnDetourHealth(
    const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event) {
    const auto state = state_machine_.GetState();
    if (!IsTracking(state) || detour_monitor_stage_.empty()) return;
    std::map<std::string, std::string> fields;
    const auto* status = DetourStatus(event, "/forward_detour", "indooruav_avoidance/detour", fields);
    if (!status) {
        ROS_WARN_STREAM_THROTTLE(1.0, "Detour status rejected: name/namespace mismatch (need indooruav_avoidance/detour @" <<
            "/forward_detour); stage=" << detour_monitor_stage_);
        return;
    }
    if (status->hardware_id != "/forward_detour") {
        ROS_WARN_STREAM_THROTTLE(1.0, "Detour status rejected: hardware_id=" << status->hardware_id);
        return;
    }
    const auto report = event.getMessage();
    const auto now = ros::Time::now();
    const auto stamp = report->header.stamp;
    if (stamp.isZero() || stamp <= cruise_entered_at_ || stamp < detour_stage_started_ ||
        stamp <= detour_status_stamp_ || stamp > now ||
        (now - stamp).toSec() >= detour_heartbeat_timeout_) {
        ROS_WARN_STREAM_THROTTLE(1.0, "Detour status rejected: stamp gate stamp=" << stamp
            << " cruise_entered=" << cruise_entered_at_ << " stage_started=" << detour_stage_started_
            << " prev=" << detour_status_stamp_ << " now=" << now
            << " age=" << (now - stamp).toSec() << " hb_timeout=" << detour_heartbeat_timeout_);
        return;
    }
    const auto direction = fields.find("direction");
    if (fields["task_id"] != cruise_task_id_ || fields["stage"] != detour_monitor_stage_ ||
        fields["return_recovery"] != (detour_return_recovery_ ? "true" : "false") ||
        (direction != fields.end() && direction->second != RouteDirection(state))) {
        ROS_WARN_STREAM_THROTTLE(1.0, "Detour status rejected: field gate task_id=" << fields["task_id"]
            << " expect=" << cruise_task_id_ << " stage=" << fields["stage"]
            << " monitor_stage=" << detour_monitor_stage_
            << " recovery=" << fields["return_recovery"] << " expect=" << (detour_return_recovery_ ? "true" : "false")
            << " direction=" << fields["direction"]);
        return;
    }
    detour_status_stamp_ = stamp;
    detour_seen_valid_ = fields["observation_valid"] == "true";
    detour_seen_source_ns_ = fields["source_stamp_ns"];
    detour_seen_message_ = status->message;
    const auto steady = ros::SteadyTime::now();
    detour_heartbeat_deadline_ = steady + ros::WallDuration(
        detour_heartbeat_timeout_ - (now - stamp).toSec());
    if (status->level >= diagnostic_msgs::DiagnosticStatus::ERROR || fields["human_pause"] == "true") {
        detour_failed_ = true;
        MonitorDetourHealth(ros::SteadyTimerEvent());
        return;
    }
    if (fields["observation_valid"] != "true") return;
    const auto& text = fields["source_stamp_ns"];
    if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) return;
    try {
        ros::Time source;
        source.fromNSec(std::stoull(text));
        if (source < detour_stage_started_ || source > now) return;
        const double remaining = detour_source_timeout_ - (now - source).toSec();
        if (remaining > 0) detour_observation_deadline_ = steady + ros::WallDuration(remaining);
    } catch (const std::exception&) {
        // Bad source metadata cannot extend the last real observation's life.
    }
}

void EventResponder::OnDetourTrackerStatus(
    const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event) {
    const auto state = state_machine_.GetState();
    if (!IsTracking(state) || detour_monitor_stage_.empty()) return;
    std::map<std::string, std::string> fields;
    const auto* status = DetourStatus(event, "/waypoint_tracker_node",
                                     "indooruav_avoidance/detour_tracker", fields);
    if (!status) return;
    const auto stamp = event.getMessage()->header.stamp;
    const auto now = ros::Time::now();
    if (stamp.isZero() || stamp <= cruise_entered_at_ || stamp < detour_stage_started_ ||
        stamp <= detour_tracker_stamp_ || stamp > now ||
        (now - stamp).toSec() >= detour_heartbeat_timeout_ ||
        fields["task_id"] != cruise_task_id_ || fields["stage"] != detour_monitor_stage_ ||
        fields["return_recovery"] != (detour_return_recovery_ ? "true" : "false") ||
        fields["human_pause"] != "true") return;
    const auto direction = fields.find("direction");
    if (direction != fields.end() && direction->second != RouteDirection(state)) return;
    detour_tracker_stamp_ = stamp;
    detour_failed_ = true;
    MonitorDetourHealth(ros::SteadyTimerEvent());
}

void EventResponder::MonitorDetourHealth(const ros::SteadyTimerEvent&) {
    if (!IsTracking(state_machine_.GetState()) || detour_monitor_stage_.empty()) return;
    const auto now = ros::SteadyTime::now();
    const bool obs_expired = now >= detour_observation_deadline_;
    const bool hb_expired = now >= detour_heartbeat_deadline_;
    if (!detour_failed_ && !obs_expired && !hb_expired) return;
    if (now < detour_pause_retry_at_) return;
    detour_pause_retry_at_ = now + ros::WallDuration(.2);
    ROS_ERROR_STREAM_THROTTLE(1.0, "Detour pause: failed=" << detour_failed_
        << " obs_expired=" << obs_expired << " hb_expired=" << hb_expired
        << " obs_margin=" << (detour_observation_deadline_ - now).toSec()
        << " hb_margin=" << (detour_heartbeat_deadline_ - now).toSec()
        << " stage=" << detour_monitor_stage_
        << " last_status_stamp=" << detour_status_stamp_
        << " stage_started=" << detour_stage_started_
        << " last_obs_valid=" << detour_seen_valid_
        << " last_source_ns=" << detour_seen_source_ns_
        << " last_status_msg=" << detour_seen_message_
        << " src_timeout=" << detour_source_timeout_ << " hb_timeout=" << detour_heartbeat_timeout_);
    state_machine_.HandleEvent(Event::PauseCommand);
    PublishState();
}
