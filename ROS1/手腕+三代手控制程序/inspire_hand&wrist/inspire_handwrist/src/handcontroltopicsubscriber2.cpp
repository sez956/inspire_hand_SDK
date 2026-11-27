#include <ros/ros.h>

#include <hand_control.h>

#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <iostream>


#include <std_msgs/String.h>
#include "std_msgs/MultiArrayLayout.h"
#include "std_msgs/MultiArrayDimension.h"

#include "std_msgs/Int32MultiArray.h"

using namespace std;




int hand_id_;
std::string port_name_;
int baudrate_;
int test_flags;
serial::Serial *com_port_;
uint8_t hand_state_;
float setwristangle[2];
int yaw;
int pitch;


int main(int argc, char *argv[])
{
    ros::init(argc, argv, "handcontroltopicsubscriber2");
    ros::NodeHandle nh;


    //Read launch file params
    nh.getParam("inspire_hand/hand_id", hand_id_);
    nh.getParam("inspire_hand/portname", port_name_);
    nh.getParam("inspire_hand/baudrate", baudrate_);
    nh.getParam("inspire_hand/test_flags", test_flags);
    //Initialize and open serial port
    com_port_ = new serial::Serial(port_name_, (uint32_t)baudrate_, serial::Timeout::simpleTimeout(100));

    //topic

    ros::Publisher  pubwrist = nh.advertise<std_msgs::Int32MultiArray>("chatter2", 1000);

    ros::Rate loop_rate(10);
    

    while (ros::ok())
    {
        std_msgs::Int32MultiArray wristarray;
        //Clear array
        wristarray.data.clear();
        scanf("%d %d",&yaw,&pitch);
        setwristangle[0] = yaw;
        setwristangle[1] = pitch;

        for (int i = 0; i <2; i++)
        {
            //assign array a random number between 0 and 255.
            wristarray.data.push_back(setwristangle[i]);

        }
        //Publish array
        pubwrist.publish(wristarray);


        loop_rate.sleep();
    }

    return(EXIT_SUCCESS);
}
