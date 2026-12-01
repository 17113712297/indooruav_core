#ifndef EVENT_RESPONSE_H
#define EVENT_RESPONSE_H

#include <cstdint>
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
