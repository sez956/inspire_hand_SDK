/*********************************************************************************************/ /**
* gripper_control.h
*

* September 2015
* Author:Hanson Du

* *********************************************************************************************/

#ifndef GRIPPER_CONTROL_H
#define GRIPPER_CONTROL_H

#include <ros/ros.h>
#include <serial/serial.h>
#include <tf/transform_broadcaster.h>
#include <sensor_msgs/JointState.h>

//Service headers
#include <inspire_gripper/set_id.h>
#include <inspire_gripper/set_redu_ratio.h>
#include <inspire_gripper/set_clear_error.h>
#include <inspire_gripper/set_save_flash.h>
#include <inspire_gripper/set_reset_para.h>
#include <inspire_gripper/set_drop_detection.h>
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
#include <inspire_gripper/get_max_current.h>
#include <inspire_gripper/get_max_force.h>
#include <inspire_gripper/get_max_pos.h>
#include <inspire_gripper/get_max_speed.h>

namespace inspire_gripper
{

    class gripper_serial
    {
    public:
        gripper_serial(ros::NodeHandle *nh);

        ~gripper_serial();
        //设置函数的callback
        bool setIDCallback(inspire_gripper::set_id::Request &req,
                           inspire_gripper::set_id::Response &res);

        bool setREDU_RATIOCallback(inspire_gripper::set_redu_ratio::Request &req,
                                   inspire_gripper::set_redu_ratio::Response &res);

        bool setCLEAR_ERRORCallback(inspire_gripper::set_clear_error::Request &req,
                                    inspire_gripper::set_clear_error::Response &res);

        bool setSAVE_FLASHCallback(inspire_gripper::set_save_flash::Request &req,
                                   inspire_gripper::set_save_flash::Response &res);

        bool setRESET_PARACallback(inspire_gripper::set_reset_para::Request &req,
                                   inspire_gripper::set_reset_para::Response &res);

        bool setDROP_DETECTIONCallback(inspire_gripper::set_drop_detection::Request &req,
                                   inspire_gripper::set_drop_detection::Response &res);

        bool setPOSCallback(inspire_gripper::set_pos::Request &req,
                            inspire_gripper::set_pos::Response &res);

        bool setFORCECallback(inspire_gripper::set_force::Request &req,
                              inspire_gripper::set_force::Response &res);

        bool setSPEEDCallback(inspire_gripper::set_speed::Request &req,
                              inspire_gripper::set_speed::Response &res);

        bool getPOS_ACTCallback(inspire_gripper::get_pos_act::Request &req,
                                inspire_gripper::get_pos_act::Response &res);

        bool getFORCE_ACTCallback(inspire_gripper::get_force_act::Request &req,
                                  inspire_gripper::get_force_act::Response &res);

        bool getCURRENTCallback(inspire_gripper::get_current::Request &req,
                                inspire_gripper::get_current::Response &res);

        bool getERRORCallback(inspire_gripper::get_error::Request &req,
                              inspire_gripper::get_error::Response &res);

        bool getSTATUSCallback(inspire_gripper::get_status::Request &req,
                               inspire_gripper::get_status::Response &res);

        bool getTEMPCallback(inspire_gripper::get_temp::Request &req,
                             inspire_gripper::get_temp::Response &res);

        bool getMAXPOSCallback(inspire_gripper::get_max_pos::Request &req,
                             inspire_gripper::get_max_pos::Response &res);

        bool getMAXSPEEDCallback(inspire_gripper::get_max_speed::Request &req,
                             inspire_gripper::get_max_speed::Response &res);

        bool getMAXFORCECallback(inspire_gripper::get_max_force::Request &req,
                             inspire_gripper::get_max_force::Response &res);

        bool getMAXCURRENTCallback(inspire_gripper::get_max_current::Request &req,
                             inspire_gripper::get_max_current::Response &res);

    private:
        // helper function
        bool set_2byte(serial::Serial *port, int add, int value);

        // helper function
        int get_2byte(serial::Serial *port, int add);

        // helper function
        int get_4byte(serial::Serial *port, int add);

        //读取夹爪驱动器实际位置
        int start(serial::Serial *port);

        //设置夹爪ID号
        bool setID(serial::Serial *port, int id);

        //设置夹爪波特率
        bool setREDU_RATIO(serial::Serial *port, int redu_ratio);

        //夹爪清除错误
        bool setCLEAR_ERROR(serial::Serial *port);

        //保存参数到FLASH
        bool setSAVE_FLASH(serial::Serial *port);

        //恢复出厂设置
        bool setRESET_PARA(serial::Serial *port);

        //设置跌落检测
        bool setDROP_DETECTION(serial::Serial *port);

        //设置夹爪驱动器位置
        bool setPOS(serial::Serial *port, int pos);

        //设置力控阈值
        bool setFORCE(serial::Serial *port, int force);

        //设置夹爪速度
        bool setSPEED(serial::Serial *port, int speed);

        //读取夹爪驱动器实际位置
        void getPOS_ACT(serial::Serial *port);

        //读取夹爪实际受力
        void getFORCE_ACT(serial::Serial *port);

        //读取夹爪驱动器实际电流值
        void getCURRENT(serial::Serial *port);

        //读取夹爪驱动器故障信息
        uint8_t getERROR(serial::Serial *port);

        //读取夹爪状态信息
        void getSTATUS(serial::Serial *port);

        //读取夹爪温度
        void getTEMP(serial::Serial *port);

        //读取最大位置
        void getMAXPOS(serial::Serial *port);

        //读取最大速度
        void getMAXSPEED(serial::Serial *port);

        //读取最大受力
        void getMAXFORCE(serial::Serial *port);

        //读取最大电流
        void getMAXCURRENT(serial::Serial *port);

        /** \brief Function to determine checksum*/
        uint16_t CRC16(uint16_t crc, uint16_t data);

        /** \brief Conversion from 4 bytes to float*/
        float IEEE_754_to_float(uint8_t *raw);

        /** \brief Conversion from float to 4 bytes*/
        void float_to_IEEE_754(float position, unsigned int *output_array);

        //Launch params
        int gripper_id_;
        std::string port_name_;
        int baudrate_;
        int test_flags;
        int Serial_flags;

        //gripper state variables
        float act_position_;
        uint8_t gripper_state_;
        float curpos_;
        float curforce_;
        float current_;
        float errorvalue_;
        float statusvalue_;
        float tempvalue_;
        float maxposition_;
        float maxspeed_;
        float maxforce_;
        float maxcurrent_;

        //Serial variables
        serial::Serial *com_port_;

        //Consts
        static constexpr double WAIT_FOR_RESPONSE_INTERVAL = 0.5;
        static constexpr double INPUT_BUFFER_SIZE = 64;
    };
} // namespace inspire_gripper

#endif
