#include <gripper_control.h>
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <iostream>
#include "std_msgs/MultiArrayLayout.h"
#include "std_msgs/MultiArrayDimension.h"
#include "std_msgs/Int32MultiArray.h"


int main(int argc, char *argv[])
{
        ros::init(argc, argv, "gripper_control");
        ros::NodeHandle nh;

        //Create gripper object instance
        inspire_gripper::gripper_serial gripper(&nh);

        //Initialize user interface
        ros::ServiceServer set_id_service = nh.advertiseService("inspire_gripper/set_id", &inspire_gripper::gripper_serial::setIDCallback, &gripper);
        ros::ServiceServer set_redu_ratio_service = nh.advertiseService("inspire_gripper/set_redu_ratio", &inspire_gripper::gripper_serial::setREDU_RATIOCallback, &gripper);
        ros::ServiceServer set_clear_error_service = nh.advertiseService("inspire_gripper/set_clear_error", &inspire_gripper::gripper_serial::setCLEAR_ERRORCallback, &gripper);
        ros::ServiceServer set_save_flash_service = nh.advertiseService("inspire_gripper/set_save_flash", &inspire_gripper::gripper_serial::setSAVE_FLASHCallback, &gripper);
        ros::ServiceServer set_reset_para_service = nh.advertiseService("inspire_gripper/set_reset_para", &inspire_gripper::gripper_serial::setRESET_PARACallback, &gripper);
        ros::ServiceServer set_drop_detection_service = nh.advertiseService("inspire_gripper/set_drop_detection", &inspire_gripper::gripper_serial::setDROP_DETECTIONCallback, &gripper);
        ros::ServiceServer set_pos_service = nh.advertiseService("inspire_gripper/set_pos", &inspire_gripper::gripper_serial::setPOSCallback, &gripper);
        ros::ServiceServer set_force_service = nh.advertiseService("inspire_gripper/set_force", &inspire_gripper::gripper_serial::setFORCECallback, &gripper);
        ros::ServiceServer set_speed_service = nh.advertiseService("inspire_gripper/set_speed", &inspire_gripper::gripper_serial::setSPEEDCallback, &gripper);
        ros::ServiceServer get_pos_act_service = nh.advertiseService("inspire_gripper/get_pos_act", &inspire_gripper::gripper_serial::getPOS_ACTCallback, &gripper);
        ros::ServiceServer get_force_act_service = nh.advertiseService("inspire_gripper/get_force_act", &inspire_gripper::gripper_serial::getFORCE_ACTCallback, &gripper);
        ros::ServiceServer get_current_service = nh.advertiseService("inspire_gripper/get_current", &inspire_gripper::gripper_serial::getCURRENTCallback, &gripper);
        ros::ServiceServer get_error_service = nh.advertiseService("inspire_gripper/get_error", &inspire_gripper::gripper_serial::getERRORCallback, &gripper);
        ros::ServiceServer get_status_service = nh.advertiseService("inspire_gripper/get_status", &inspire_gripper::gripper_serial::getSTATUSCallback, &gripper);
        ros::ServiceServer get_temp_service = nh.advertiseService("inspire_gripper/get_temp", &inspire_gripper::gripper_serial::getTEMPCallback, &gripper);
        ros::ServiceServer get_maxpos_service = nh.advertiseService("inspire_gripper/get_max_pos", &inspire_gripper::gripper_serial::getMAXPOSCallback, &gripper);
        ros::ServiceServer get_maxspeed_service = nh.advertiseService("inspire_gripper/get_max_speed", &inspire_gripper::gripper_serial::getMAXSPEEDCallback, &gripper);
        ros::ServiceServer get_maxforce_service = nh.advertiseService("inspire_gripper/get_max_force", &inspire_gripper::gripper_serial::getMAXFORCECallback, &gripper);
        ros::ServiceServer get_maxcurrent_service = nh.advertiseService("inspire_gripper/get_max_current", &inspire_gripper::gripper_serial::getMAXCURRENTCallback, &gripper);
        ROS_INFO("Server ok!");

        ros::spin();

        return (EXIT_SUCCESS);
}
