#ifndef EVENT_RESPONSE_H
#define EVENT_RESPONSE_H

#include <array>
#include <cstdint>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <string>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_srvs/Empty.h>
#include <indooruav_core/state_machine.h>
#include <indooruav_msgs/CruiseStage.h>

class EventResponder {

public:
    EventResponder();
    ~EventResponder();

private:
    void LoadParameters();
    void InitializeServers();
    void BeginCruiseTask();
    void OnStateTransition(State state);
    void OnCruiseStage(const indooruav_msgs::CruiseStage::ConstPtr& report);
    void ExpireCruiseStage(const ros::SteadyTimerEvent&);
    void PublishCruiseStage(const std::string& stage);
    void LoadForwardFaultMonitor();
    void OnForwardHealth(const diagnostic_msgs::DiagnosticArray::ConstPtr& report);
    void MonitorForwardHealth(const ros::SteadyTimerEvent&);
    void ObserveForwardStage(const indooruav_msgs::CruiseStage& report);
    void ObserveDetourStage(const indooruav_msgs::CruiseStage& report);
    void ArmDetourMonitor(const std::string& stage, const ros::Time& started, bool recovery);
    void OnDetourHealth(const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event);
    void OnDetourTrackerStatus(const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event);
    void MonitorDetourHealth(const ros::SteadyTimerEvent&);

    
    bool HandleTakeoffCommand(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleCheckPassed(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleTakeoffComplete(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleCruiseComplete(
        ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>& event);
    bool HandleLandComplete(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleChargeComplete(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleDataCollectionStart(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleDataCollectionComplete(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleCheckFailed(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);

    // 人工干预事件（遥控器下发）
    bool HandlePause(ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>&);
    bool HandleResume(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleReturn(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    bool HandleReturnComplete(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);

private:
    IndooruavStateMachine state_machine_;
    void PublishState();

    std::string event_takeoff_command_service_name_;
    std::string event_check_passed_service_name_;
    std::string event_takeoff_complete_service_name_;
    std::string event_cruise_complete_service_name_;
    std::string event_land_complete_service_name_;
    std::string event_charge_complete_service_name_;
    std::string event_data_collection_start_service_name_;
    std::string event_data_collection_complete_service_name_;
    std::string event_check_failed_service_name_;
    std::string event_pause_service_name_;
    std::string event_resume_service_name_;
    std::string event_return_service_name_;
    std::string event_return_complete_service_name_;

    ros::NodeHandle nh_;
    ros::Publisher state_pub_;
    ros::Publisher cruise_stage_pub_;
    ros::Subscriber cruise_stage_sub_;
    ros::SteadyTimer cruise_stage_timer_;
    std::string cruise_task_id_;
    std::string cruise_stage_;
    ros::Time cruise_entered_at_;
    ros::Time last_stage_stamp_;
    ros::SteadyTime stage_deadline_;
    // Fixed at task creation from this Tracker launch; never changes mid-flight.
    bool forward_fault_monitor_enabled_ = false;
    std::array<bool, 3> forward_hover_stages_{{false, false, false}};
    std::array<bool, 3> forward_detour_stages_{{false, false, false}};
    double forward_source_timeout_ = .5, forward_heartbeat_timeout_ = .75;
    // 绕行监视器专用时限；缺省沿用 forward_source_timeout_/forward_heartbeat_timeout_。
    double detour_source_timeout_ = .5, detour_heartbeat_timeout_ = .75;
    std::string forward_monitor_stage_;
    ros::Time forward_stage_started_, forward_status_stamp_;
    ros::SteadyTime forward_observation_deadline_, forward_heartbeat_deadline_, forward_pause_retry_at_;
    ros::Subscriber forward_health_sub_;
    ros::SteadyTimer forward_health_timer_;
    // Detours never refresh or weaken the historical hover watchdog.
    std::string detour_monitor_stage_, detour_recovery_stage_;
    bool detour_return_recovery_ = false, detour_failed_ = false;
    ros::Time detour_stage_started_, detour_status_stamp_, detour_tracker_stamp_;
    bool detour_seen_valid_ = false;
    std::string detour_seen_source_ns_;
    std::string detour_seen_message_;
    ros::SteadyTime detour_observation_deadline_, detour_heartbeat_deadline_, detour_pause_retry_at_;
    ros::Subscriber detour_health_sub_, detour_tracker_sub_;
    ros::SteadyTimer detour_health_timer_;
    ros::ServiceServer event_takeoff_command_server_;
    ros::ServiceServer event_check_passed_server_;
    ros::ServiceServer event_takeoff_complete_server_;
    ros::ServiceServer event_cruise_complete_server_;
    ros::ServiceServer event_land_complete_server_; 
    ros::ServiceServer event_charge_complete_server_;
    ros::ServiceServer event_data_collection_start_server_;
    ros::ServiceServer event_data_collection_complete_server_;
    ros::ServiceServer event_check_failed_server_;
    ros::ServiceServer event_pause_server_;
    ros::ServiceServer event_resume_server_;
    ros::ServiceServer event_return_server_;
    ros::ServiceServer event_return_complete_server_;
};


#endif // EVENT_RESPONSE_H
