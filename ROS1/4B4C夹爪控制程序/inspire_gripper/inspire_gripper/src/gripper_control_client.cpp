#include <ros/ros.h>


//Service headers
#include <inspire_gripper/set_id.h>
#include <inspire_gripper/set_redu_ratio.h>
#include <inspire_gripper/set_clear_error.h>
#include <inspire_gripper/set_save_flash.h>
#include <inspire_gripper/set_reset_para.h>
#include <inspire_gripper/set_pos.h>
#include <inspire_gripper/set_force.h>
#include <inspire_gripper/set_speed.h>
#include <inspire_gripper/get_pos_act.h>
#include <inspire_gripper/get_force_act.h>
#include <inspire_gripper/get_current.h>
#include <inspire_gripper/get_error.h>
#include <inspire_gripper/get_status.h>
#include <inspire_gripper/get_temp.h>
#include <inspire_gripper/get_pos_set.h>
#include <inspire_gripper/get_force_set.h>

#include <cstdlib>
#include "gripper_control.h"
//#include <vector>
#include <fstream>
#include <iostream>
#include <ctime>

using namespace std;

int main(int argc, char **argv)
{
    ros::init(argc, argv, "gripper_control_client");

    ros::NodeHandle nh;
    ros::ServiceClient client = nh.serviceClient<inspire_gripper::set_pos>("inspire_gripper/set_pos");
    ros::ServiceClient client1 = nh.serviceClient<inspire_gripper::get_pos_act>("inspire_gripper/get_pos_act");
    ros::ServiceClient client2 = nh.serviceClient<inspire_gripper::set_speed>("inspire_gripper/set_speed");
    ros::ServiceClient client3 = nh.serviceClient<inspire_gripper::set_force>("inspire_gripper/set_force");
    ros::ServiceClient client4 = nh.serviceClient<inspire_gripper::get_force_act>("inspire_gripper/get_force_act");

    inspire_gripper::set_pos srv;
    inspire_gripper::get_pos_act srv_getpos;
    inspire_gripper::set_speed srv_speed;
    inspire_gripper::set_force srv_setforce;
    inspire_gripper::get_force_act srv_getforce_act;

    int i =0;
    std::vector<float> joint_pos(6);

    ofstream outfile;
    ofstream outfile_time_force;

    outfile.open("/home/wukong/inspire_robot_test/src/data/force.txt");
    outfile_time_force.open("/home/wukong/inspire_robot_test/src/data/time_force.txt");

    ROS_INFO("READY!");
    //initialize pos
    srv.request.pos=200;
    client.call(srv);

    ros::Duration(1).sleep();

    srv_setforce.request.force=500;

    client3.call(srv_setforce);
    ROS_INFO("set force OK");

    srv_speed.request.speed = 200;

    if(client2.call(srv_speed)){
        ROS_INFO("speed set OK");
    }

    //force test
    while(ros::ok()){
        if(client4.call(srv_getforce_act)){

            outfile<<srv_getforce_act.response.curforce<<endl;
            outfile_time_force<<ros::Time::now()<<endl;
            ROS_INFO("WRITE OK");
        }
        else {
            ROS_INFO("SERVICE GET FORCE NOT CALL");
        }
    }

    outfile.close();
    outfile_time_force.close();



    return 0;
}
