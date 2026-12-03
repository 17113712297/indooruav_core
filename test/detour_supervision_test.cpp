// Real Core callbacks and pause service; use a dedicated ROS master.
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <std_srvs/Empty.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <indooruav_msgs/CruiseStage.h>
#include <array>
#include <atomic>
#include <functional>
#include <iostream>
#include <map>
#include <sstream>
#define private public
#include <indooruav_core/event_response.h>
#undef private
#include <stdexcept>

void Check(bool condition, const char* text) {
    if (!condition) throw std::runtime_error(text);
}
using DiagnosticEvent = ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>;
DiagnosticEvent Status(const char* caller, bool tracker, bool recovery,
                       const char* task = "task-current", const char* stage = "ASCENT",
                       uint8_t level = diagnostic_msgs::DiagnosticStatus::OK) {
    diagnostic_msgs::DiagnosticArray::Ptr msg(new diagnostic_msgs::DiagnosticArray);
    msg->header.stamp = ros::Time::now();
    diagnostic_msgs::DiagnosticStatus status;
    status.name = tracker ? "indooruav_avoidance/detour_tracker" : "indooruav_avoidance/detour";
    status.hardware_id = "/forward_detour";
    status.level = level;
    for (const auto& entry : std::map<std::string, std::string>{
        {"task_id", task}, {"stage", stage}, {"observation_valid", "true"},
        {"source_stamp_ns", std::to_string(msg->header.stamp.toNSec())},
        {"return_recovery", recovery ? "true" : "false"},
        {"human_pause", tracker ? "true" : "false"}}) {
        diagnostic_msgs::KeyValue value;
        value.key = entry.first;
        value.value = entry.second;
        status.values.push_back(value);
    }
    msg->status.push_back(status);
    boost::shared_ptr<ros::M_string> headers(new ros::M_string{{"callerid", caller}});
    return DiagnosticEvent(msg, headers, ros::Time::now());
}
void Stage(EventResponder& core, const char* text, const char* task = "task-current") {
    ros::WallDuration(.002).sleep();
    indooruav_msgs::CruiseStage::Ptr stage(new indooruav_msgs::CruiseStage);
    stage->header.stamp = ros::Time::now();
    stage->task_id = task;
    stage->stage = text;
    stage->avoidance_mode = "off";
    core.OnCruiseStage(stage);
}
void Begin(EventResponder& core, State state, const char* stage) {
    core.cruise_task_id_ = "task-current";
    core.state_machine_.state_ = state;
    core.OnStateTransition(state);
    Stage(core, stage);
}
int main(int argc, char** argv) {
    ros::init(argc, argv, "detour_supervision_test");
    ros::NodeHandle nh;
    nh.setParam("/indooruav_waypoint/waypoint_tracker/forward_fault_monitor_enabled", true);
    nh.setParam("/forward_obstacle_pause/forward_pause_modes/climb", "stage_avoidance");
    nh.setParam("/forward_obstacle_pause/forward_pause_modes/roof_cruise", "hover_only");
    nh.setParam("/forward_obstacle_pause/forward_pause_modes/descend", "off");
    nh.setParam("/indooruav_core/action/wait_timeout_sec", .2);
    // The service lives on its own queue; Core's callbacks are driven explicitly.
    ros::CallbackQueue service_queue;
    ros::NodeHandle service_nh;
    service_nh.setCallbackQueue(&service_queue);
    std::atomic<int> pauses{0};
    boost::function<bool(std_srvs::Empty::Request&, std_srvs::Empty::Response&)> pause =
        [&pauses](std_srvs::Empty::Request&, std_srvs::Empty::Response&) { ++pauses; return true; };
    auto server = service_nh.advertiseService("/indooruav_controller/waypoint_tracker/pause", pause);
    ros::AsyncSpinner spinner(1, &service_queue);
    spinner.start();
    EventResponder core;
    nh.setParam("/indooruav_waypoint/waypoint_tracker/forward_detour_enabled", false);
    core.LoadForwardFaultMonitor();
    Begin(core, State::Return, "ASCENT");
    Check(core.forward_monitor_stage_.empty() && core.detour_monitor_stage_.empty(),
          "omitted or false detour launch switch preserves old stage_avoidance bypass");
    nh.setParam("/indooruav_waypoint/waypoint_tracker/forward_detour_enabled", true);
    core.LoadForwardFaultMonitor();

    Begin(core, State::Return, "ASCENT");
    Check(core.forward_monitor_stage_ == "ASCENT",
          "stage_avoidance must use hover supervision on conventional Return");
    Check(core.detour_monitor_stage_.empty(), "ordinary Return does not plan detours");
    Begin(core, State::Cruise, "ROOF_CRUISE");
    Check(core.forward_monitor_stage_ == "ROOF_CRUISE" && core.detour_monitor_stage_.empty(),
          "actual hover remains on its historical watchdog");
    Begin(core, State::Cruise, "DESCENT");
    Check(core.forward_monitor_stage_.empty() && core.detour_monitor_stage_.empty(), "off unchanged");

    Begin(core, State::Cruise, "ASCENT");
    Check(core.forward_monitor_stage_.empty() && core.detour_monitor_stage_ == "ASCENT",
          "forward detour supervision is isolated from hover");
    const auto original = core.detour_heartbeat_deadline_;
    core.OnDetourHealth(Status("/wrong_publisher", false, false));
    core.OnDetourHealth(Status("/forward_detour", false, false, "old-task"));
    core.OnDetourHealth(Status("/forward_detour", false, true));
    core.OnDetourHealth(Status("/forward_detour", false, false, "task-current", "ROOF_CRUISE"));
    Check(core.detour_heartbeat_deadline_ == original, "wrong identity/task/direction/stage rejected");
    auto stale = Status("/forward_detour", false, false);
    boost::const_pointer_cast<diagnostic_msgs::DiagnosticArray>(stale.getMessage())->header.stamp =
        ros::Time::now() - ros::Duration(2);
    core.OnDetourHealth(stale);
    auto future = Status("/forward_detour", false, false);
    boost::const_pointer_cast<diagnostic_msgs::DiagnosticArray>(future.getMessage())->header.stamp =
        ros::Time::now() + ros::Duration(2);
    core.OnDetourHealth(future);
    Check(core.detour_heartbeat_deadline_ == original, "stale/future heartbeat rejected");
    Stage(core, "ROOF_CRUISE", "old-task");
    Check(core.detour_monitor_stage_ == "ASCENT", "superseded task cannot switch monitoring stage");
    core.OnDetourHealth(Status("/forward_detour", false, false));
    Check(!core.detour_status_stamp_.isZero(), "current planner heartbeat accepted");
    const auto observed_deadline = core.detour_observation_deadline_;
    const auto accepted = core.detour_status_stamp_;
    auto malformed = Status("/forward_detour", false, false);
    auto changed = boost::const_pointer_cast<diagnostic_msgs::DiagnosticArray>(malformed.getMessage());
    for (auto& value : changed->status[0].values) {
        if (value.key == "source_stamp_ns") value.value = "not-a-time";
    }
    core.OnDetourHealth(malformed);
    Check(core.detour_observation_deadline_ == observed_deadline, "bad source cannot refresh scans");
    changed->header.stamp = accepted;
    core.OnDetourHealth(malformed);
    Check(core.detour_status_stamp_ > accepted, "replayed heartbeat rejected");
    core.MonitorDetourHealth(ros::SteadyTimerEvent());
    Check(core.state_machine_.GetState() == State::Cruise, "healthy detour remains in Cruise");

    core.detour_heartbeat_deadline_ = ros::SteadyTime::now() - ros::WallDuration(.01);
    core.MonitorDetourHealth(ros::SteadyTimerEvent());
    Check(core.state_machine_.GetState() == State::Paused && pauses == 1,
          "missing heartbeat uses ordinary Core pause");
    Begin(core, State::Cruise, "ASCENT");
    core.detour_observation_deadline_ = ros::SteadyTime::now() - ros::WallDuration(.01);
    core.MonitorDetourHealth(ros::SteadyTimerEvent());
    Check(core.state_machine_.GetState() == State::Paused && pauses == 2, "missing scan pauses");
    Begin(core, State::Cruise, "ASCENT");
    core.OnDetourHealth(Status("/forward_detour", false, false, "task-current", "ASCENT",
                               diagnostic_msgs::DiagnosticStatus::ERROR));
    Check(core.state_machine_.GetState() == State::Paused && pauses == 3, "planner terminal failure pauses");

    // Saved detour context survives Pause -> Return. Public stage stays NONE.
    Begin(core, State::Return, "NONE");
    Check(core.detour_return_recovery_ && core.detour_monitor_stage_ == "ASCENT" &&
          core.forward_monitor_stage_.empty(), "retreat arms its own supervision without a cruise stage");
    core.OnDetourHealth(Status("/forward_detour", false, true));
    core.MonitorDetourHealth(ros::SteadyTimerEvent());
    Check(core.state_machine_.GetState() == State::Return, "fresh retreat remains in Return");
    core.OnDetourTrackerStatus(Status("/waypoint_tracker_node", true, false));
    core.OnDetourTrackerStatus(Status("/wrong_tracker", true, true));
    core.OnDetourTrackerStatus(Status("/waypoint_tracker_node", true, true, "old-task"));
    Check(core.state_machine_.GetState() == State::Return, "bad terminal latches rejected");
    core.OnDetourTrackerStatus(Status("/waypoint_tracker_node", true, true));
    Check(core.state_machine_.GetState() == State::Paused && pauses == 4,
          "tracker terminal hold pauses Return even with public stage NONE");
    Begin(core, State::Return, "NONE");
    core.detour_heartbeat_deadline_ = ros::SteadyTime::now() - ros::WallDuration(.01);
    core.MonitorDetourHealth(ros::SteadyTimerEvent());
    Check(core.state_machine_.GetState() == State::Paused && pauses == 5,
          "lost retreat planner pauses Return without a public cruise stage");
    Begin(core, State::Return, "ASCENT");
    Check(core.detour_monitor_stage_.empty() && core.forward_monitor_stage_ == "ASCENT",
          "verified retreat rejoins ordinary hover Return supervision");
    std::cout << "PASS detour task/direction/publisher/stage freshness, scan/heartbeat loss, failure and recovery\n";
}
