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
int test_flags_;
int Serial_flags_;
serial::Serial *com_port_;
int hand_state_;
float curangle_[6];
float curforce_[6];
float current_[6];
float tempvalue_[6];
float wristangle[2];
float wristcurrent[2];
float wristtemp[2];

void getYAW_PITCH_WRIST(serial::Serial *port)
{
    std::vector<uint8_t> output;
    //message from master to module
    output.push_back(0xEB);
    output.push_back(0x90);
    //module id
    output.push_back(hand_id_);
    //Data Length
    output.push_back(0x04);
    //Command get state
    output.push_back(0x30);
    output.push_back(0xFC);
    output.push_back(0x03);
    output.push_back(0x04);
    //Checksum calculation
    unsigned int check_num = 0;
    int len = output[3] + 5;
    for (int i = 2; i < len - 1; i++)
        check_num = check_num + output[i];
    //Add checksum to the output buffer
    output.push_back(check_num & 0xff);
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);
    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }

    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);
    int16_t temp[10] = {0};
    temp[0] = ((input[8] << 8) & 0xff00) + input[7];
    temp[1] = ((input[10] << 8) & 0xff00) + input[9];
    //ROS_INFO("Gripper: No error detected");
    // ROS_INFO_STREAM("wrist: current angle: "
    //                 << temp[0]
    //                 << " "
    //                 << temp[1]);
    wristangle[0] = float(temp[0])/100.00;
    wristangle[1] = float(temp[1])/100.00;
}

void getANGLE_ACT1(serial::Serial *port)
{
    std::vector<uint8_t> output;
    //message from master to module
    output.push_back(0xEB);
    output.push_back(0x90);
    //module id
    output.push_back(hand_id_);
    //Data Length
    output.push_back(0x04);
    //Command get state
    output.push_back(0x11);
    output.push_back(0x0A);
    output.push_back(0x06);
    output.push_back(0x0C);
    //Checksum calculation
    unsigned int check_num = 0;
    int len = output[3] + 5;
    for (int i = 2; i < len - 1; i++)
        check_num = check_num + output[i];
    //Add checksum to the output buffer
    output.push_back(check_num & 0xff);
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);

    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }

    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);

    float temp[10] = {0.0};
    for (int j = 0; j < 6; j++)
        temp[j] = ((input[8 + j * 2] << 8) & 0xff00) + input[7 + j * 2];
    curangle_[0] = temp[0];
    curangle_[1] = temp[1];
    curangle_[2] = temp[2];
    curangle_[3] = temp[3];
    curangle_[4] = temp[4];
    curangle_[5] = temp[5];
}

void getFORCE_ACT1(serial::Serial *port)
{
    std::vector<uint8_t> output;
    //message from master to module
    output.push_back(0xEB);
    output.push_back(0x90);
    //module id
    output.push_back(hand_id_);
    //Data Length
    output.push_back(0x04);
    //Command get state
    output.push_back(0x11);
    output.push_back(0x2E);
    output.push_back(0x06);
    output.push_back(0x0C);
    //Checksum calculation
    unsigned int check_num = 0;
    int len = output[3] + 5;
    for (int i = 2; i < len - 1; i++)
        check_num = check_num + output[i];
    //Add checksum to the output buffer
    output.push_back(check_num & 0xff);
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);

    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }
    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);

    int temp[10] = {0};
    for (int j = 0; j < 6; j++)
    {
        temp[j] = ((input[8 + j * 2] << 8) & 0xff00) + input[7 + j * 2];
        if (temp[j] > 32768)
            temp[j] = temp[j] - 65536;
    }

    curforce_[0] = float(temp[0]);
    curforce_[1] = float(temp[1]);
    curforce_[2] = float(temp[2]);
    curforce_[3] = float(temp[3]);
    curforce_[4] = float(temp[4]);
    curforce_[5] = float(temp[5]);
}
void getCURRENT(serial::Serial *port)
{
    std::vector<uint8_t> output;
    //message from master to module
    output.push_back(0xEB);
    output.push_back(0x90);
    //module id
    output.push_back(hand_id_);
    //Data Length
    output.push_back(0x04);
    //Command get state
    output.push_back(0x11);
    output.push_back(0x3A);
    output.push_back(0x06);
    output.push_back(0x0C);
    //Checksum calculation
    unsigned int check_num = 0;
    int len = output[3] + 5;
    for (int i = 2; i < len - 1; i++)
        check_num = check_num + output[i];
    //Add checksum to the output buffer
    output.push_back(check_num & 0xff);
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);

    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }
    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);
    int temp[10] = {0};
    for (int j = 0; j < 6; j++)
        temp[j] = ((input[8 + j * 2] << 8) & 0xff00) + input[7 + j * 2];
    //ROS_INFO("Gripper: No error detected");
    current_[0] = float(temp[0]);
    current_[1] = float(temp[1]);
    current_[2] = float(temp[2]);
    current_[3] = float(temp[3]);
    current_[4] = float(temp[4]);
    current_[5] = float(temp[5]);
}
void getTEMP(serial::Serial *port)
{
    std::vector<uint8_t> output;
    //message from master to module
    output.push_back(0xEB);
    output.push_back(0x90);
    //module id
    output.push_back(hand_id_);
    //Data Length
    output.push_back(0x04);
    //Command get state
    output.push_back(0x11);
    output.push_back(0x52);
    output.push_back(0x06);
    output.push_back(0x06);
    //Checksum calculation
    unsigned int check_num = 0;
    int len = output[3] + 5;
    for (int i = 2; i < len - 1; i++)
        check_num = check_num + output[i];
    //Add checksum to the output buffer
    output.push_back(check_num & 0xff);
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);

    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }

    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);

    int temp[10] = {0};
    for (int j = 0; j < 6; j++)
        temp[j] = input[7 + j];
    tempvalue_[0] = float(temp[0]);
    tempvalue_[1] = float(temp[1]);
    tempvalue_[2] = float(temp[2]);
    tempvalue_[3] = float(temp[3]);
    tempvalue_[4] = float(temp[4]);
    tempvalue_[5] = float(temp[5]);
}
void getCURRENT_WRIST(serial::Serial *port)
{
    std::vector<uint8_t> output;
    //message from master to module
    output.push_back(0xEB);
    output.push_back(0x90);
    //module id
    output.push_back(hand_id_);
    //Data Length
    output.push_back(0x04);
    //Command get state
    output.push_back(0x30);
    output.push_back(0x01);
    output.push_back(0x04);
    output.push_back(0x04);
    //Checksum calculation
    unsigned int check_num = 0;
    int len = output[3] + 5;
    for (int i = 2; i < len - 1; i++)
        check_num = check_num + output[i];
    //Add checksum to the output buffer
    output.push_back(check_num & 0xff);
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);
    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }

    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);
    int temp[10] = {0};
    temp[0] = (short)input[7];
    temp[1] = (short)input[9];
    wristcurrent[0] = float(temp[0]);
    wristcurrent[1] = float(temp[1]);
}

void getTEMP_WRIST(serial::Serial *port)
{
    std::vector<uint8_t> output;
    //message from master to module
    output.push_back(0xEB);
    output.push_back(0x90);
    //module id
    output.push_back(hand_id_);
    //Data Length
    output.push_back(0x04);
    //Command get state
    output.push_back(0x30);
    output.push_back(0x08);
    output.push_back(0x04);
    output.push_back(0x02);
    //Checksum calculation
    unsigned int check_num = 0;
    int len = output[3] + 5;
    for (int i = 2; i < len - 1; i++)
        check_num = check_num + output[i];
    //Add checksum to the output buffer
    output.push_back(check_num & 0xff);
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);
    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }

    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);
    int temp[10] = {0};
    temp[0] = input[7];
    temp[1] = input[8];
    wristtemp[0] = float(temp[0]);
    wristtemp[1] = float(temp[1]);
}

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "handcontroltopicpublisher");
    ros::NodeHandle nh;

    //topic
    ros::Publisher chatter_pub = nh.advertise<std_msgs::Int32MultiArray>("chatter", 1000);

    ros::Rate loop_rate(10);

    //Read launch file params
    nh.getParam("inspire_hand/hand_id", hand_id_);
    nh.getParam("inspire_hand/portname", port_name_);
    nh.getParam("inspire_hand/baudrate", baudrate_);
    nh.getParam("inspire_hand/test_flags", test_flags_);
    
    //Initialize and open serial port
    com_port_ = new serial::Serial(port_name_, (uint32_t)baudrate_, serial::Timeout::simpleTimeout(100));

    while (ros::ok())
    {
        //get the param Serial_flags
        nh.getParam("inspire_hand/Serial_flags", Serial_flags_);
        if(Serial_flags_ == 0)
        {
            ROS_INFO_STREAM("close the Serial");
        }
        else if (Serial_flags_ == 1)
        {
            std_msgs::Int32MultiArray array;

            //Clear array
            array.data.clear();
            getANGLE_ACT1(com_port_);
            getFORCE_ACT1(com_port_);
            getCURRENT(com_port_);
            getTEMP(com_port_);
            getYAW_PITCH_WRIST(com_port_);
            getCURRENT_WRIST(com_port_);
            getTEMP_WRIST(com_port_);

            for (int i = 0; i < 6; i++)
            {
                //assign array a random number between 0 and 255.
                array.data.push_back(curangle_[i]);
            }
            for (int i = 0; i < 6; i++)
            {
                //assign array a random number between 0 and 255.
                array.data.push_back(curforce_[i]);
            }
            for (int i = 0; i < 6; i++)
            {
                //assign array a random number between 0 and 255.
                array.data.push_back(current_[i]);
            }
            for (int i = 0; i < 6; i++)
            {
                //assign array a random number between 0 and 255.
                array.data.push_back(tempvalue_[i]);
            }
            array.data.push_back(wristangle[0]);
            array.data.push_back(wristangle[1]);
            array.data.push_back(wristcurrent[0]);
            array.data.push_back(wristcurrent[1]);
            array.data.push_back(wristtemp[0]);
            array.data.push_back(wristtemp[1]);
            //Publish array
            chatter_pub.publish(array);
            loop_rate.sleep();
        }
    }

    return (EXIT_SUCCESS);
}
