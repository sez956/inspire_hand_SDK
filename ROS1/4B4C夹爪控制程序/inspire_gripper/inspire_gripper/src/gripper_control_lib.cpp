#ifndef GRIPPER_CONTROL_LIB_CPP
#define GRIPPER_CONTROL_LIB_CPP

#include <gripper_control.h>
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <iostream>
#include <string>

namespace inspire_gripper
{
    gripper_serial::gripper_serial(ros::NodeHandle *nh) : act_position_(-1),gripper_state_(0xff)
    {
        //Read launch file params
        nh->getParam("inspire_gripper/gripper_id", gripper_id_);
        nh->getParam("inspire_gripper/portname", port_name_);
        nh->getParam("inspire_gripper/baudrate", baudrate_);
        nh->getParam("inspire_gripper/test_flags", test_flags);
        nh->getParam("inspire_gripper/Serial_flags", Serial_flags);

        //Initialize and open serial port
        com_port_ = new serial::Serial(port_name_, (uint32_t)baudrate_, serial::Timeout::simpleTimeout(100));
        if (com_port_->isOpen())
        {
            ROS_INFO_STREAM("Gripper: Serial port " << port_name_ << " openned");
            int id_state = 0;
            while (1)
            {
                id_state = start(com_port_);
                if (id_state == 1)
                    break;
                gripper_id_++;
                if (gripper_id_ >= 256)
                {
                    ROS_INFO("Id error!!!");
                    gripper_id_ = 1;
                }
            }

            //Get initial state and discard input buffer
            while (gripper_state_ == 0xff)
            {
                gripper_state_ = 0x00;
                //gripper_state_ = getERROR(com_port_);
                ros::Duration(WAIT_FOR_RESPONSE_INTERVAL).sleep();
            }
        }
        else
            ROS_ERROR_STREAM("Gripper: Serial port " << port_name_ << " not opened");
    }

    gripper_serial::~gripper_serial()
    {
        com_port_->close(); //Close port
        delete com_port_;   //delete object
    }

    bool
    gripper_serial::set_2byte(serial::Serial *port, int add, int value)
    {
        std::vector<uint8_t> output;
        // frame head
        output.push_back(0x55);
        output.push_back(0xAA);
        // length
        output.push_back(0x05);
        // ID
        output.push_back((uint8_t)gripper_id_);
        // command
        output.push_back(0x31); // write register
        // address
        output.push_back(add & 0xFF);
        output.push_back((add >> 8) & 0xFF);
        // data
        output.push_back(value & 0xFF);
        output.push_back((value >> 8) & 0xFF);
        // checknum
        uint8_t check_num = 0;
        for(int byte = 2; byte <= output[2] + 3; byte++)
        {
            check_num += output[byte];
        }
        output.push_back(check_num);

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
        if (test_flags == 1)
            ROS_INFO_STREAM("Write: " << s1);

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
        if (test_flags == 1)
            ROS_INFO_STREAM("Read: " << s2);

        if (input.size() > 0)
            return true;
        else
            return false;
    }

    int
    gripper_serial::get_2byte(serial::Serial *port, int add)
    {
        std::vector<uint8_t> output;
        // frame head
        output.push_back(0x55);
        output.push_back(0xAA);
        // length
        output.push_back(0x04);
        // ID
        output.push_back((uint8_t)gripper_id_);
        // command
        output.push_back(0x32); // read register
        // address
        output.push_back(add & 0xFF);
        output.push_back((add >> 8) & 0xFF);
        // data
        output.push_back(0x01);
        // checknum
        uint8_t check_num = 0;
        for(int byte = 2; byte <= output[2] + 3; byte++)
        {
            check_num += output[byte];
        }
        output.push_back(check_num);
        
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
        if (test_flags == 1)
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
        if (test_flags == 1)
            ROS_INFO_STREAM("Read: " << s2);

        int returnval = input[7] + (input[8] << 8);
        
        return returnval;
    }

    int
    gripper_serial::get_4byte(serial::Serial *port, int add)
    {
        std::vector<uint8_t> output;
        // frame head
        output.push_back(0x55);
        output.push_back(0xAA);
        // length
        output.push_back(0x04);
        // ID
        output.push_back((uint8_t)gripper_id_);
        // command
        output.push_back(0x32); // read register
        // address
        output.push_back(add & 0xFF);
        output.push_back((add >> 8) & 0xFF);
        // data
        output.push_back(0x02);
        // checknum
        uint8_t check_num = 0;
        for(int byte = 2; byte <= output[2] + 3; byte++)
        {
            check_num += output[byte];
        }
        output.push_back(check_num);
        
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
        if (test_flags == 1)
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
        if (test_flags == 1)
            ROS_INFO_STREAM("Read: " << s2);

        int returnvalL = input[7] + (input[8] << 8);
        int returnvalH = input[9] + (input[10] << 8);
        int returnval = returnvalL + (returnvalH << 16);
        
        return returnval;
    }

    int
    gripper_serial::start(serial::Serial *port)
    {
        // // to modify
        // int add = 1534;
        // std::vector<int> values(get_6short(port, add));
        // if(values.empty())
        //     return 0;
        // else
        //     return 1;
        return 1;
    }

    bool
    gripper_serial::setID(serial::Serial *port, int id)
    {
        gripper_id_ = (unsigned int)id;
        int add = 0x06;
        return set_2byte(port, add, id);
    }

    bool
    gripper_serial::setREDU_RATIO(serial::Serial *port, int redu_ratio)
    {
        if (redu_ratio == 3)
            baudrate_ = 921600;
        else if (redu_ratio == 2)
            baudrate_ = 115200;
        else if (redu_ratio == 1)
            baudrate_ = 57600;
        else
            baudrate_ = 19200;

        int add = 0x07;
        return set_2byte(port, add, redu_ratio);
    }

    bool
    gripper_serial::setCLEAR_ERROR(serial::Serial *port)
    {
        int add = 0x08;
        return set_2byte(port, add, 1);
    }

    bool
    gripper_serial::setSAVE_FLASH(serial::Serial *port)
    {
        int add = 0x0C;
        return set_2byte(port, add, 1);
    }

    bool
    gripper_serial::setRESET_PARA(serial::Serial *port)
    {
        int add = 0x0B;
        return set_2byte(port, add, 1);
    }

    bool
    gripper_serial::setDROP_DETECTION(serial::Serial *port)
    {
        int add = 0x17;
        return set_2byte(port, add, 1);
    }

    bool
    gripper_serial::setPOS(serial::Serial *port, int pos)
    {
        int add = 0x24;
        return set_2byte(port, add, pos);
    }

    bool
    gripper_serial::setFORCE(serial::Serial *port, int force)
    {
        int add = 0x22;
        return set_2byte(port, add, force);
    }

    bool
    gripper_serial::setSPEED(serial::Serial *port, int speed)
    {
        int add = 0x23;
        return set_2byte(port, add, speed);
    }

    void
    gripper_serial::getPOS_ACT(serial::Serial *port)
    {
        int add = 0x26;
        float value = get_2byte(port, add)/16384.0*10;

        ROS_INFO_STREAM("gripper: current pos: "
                        << value);

        curpos_= value;
    }

    void
    gripper_serial::getFORCE_ACT(serial::Serial *port)
    {
        int add = 0x29;
        float value = get_2byte(port, add)/16384.0*200;

        ROS_INFO_STREAM("gripper: current force: "
                        << value);

        curforce_ = value;
    }

    void
    gripper_serial::getCURRENT(serial::Serial *port)
    {
        int add = 0x27;
        float value = get_2byte(port, add)/16384.0*3000;

        ROS_INFO_STREAM("gripper: current: "
                        << value);

        current_ = value;
    }

    uint8_t
    gripper_serial::getERROR(serial::Serial *port)
    {
        int add = 0x2A;
        float value = get_2byte(port, add);

        ROS_INFO_STREAM("gripper: error: "
                        << value);

        errorvalue_ = value;
    }

    void
    gripper_serial::getSTATUS(serial::Serial *port)
    {
        int add = 0x2C;
        float value = get_2byte(port, add);

        ROS_INFO_STREAM("gripper: status: "
                        << value);

        statusvalue_ = value;
    }

    void
    gripper_serial::getTEMP(serial::Serial *port)
    {
        int add = 0x2B;
        float value = get_2byte(port, add);

        ROS_INFO_STREAM("gripper: temp: "
                        << value);

        tempvalue_ = value;
    }

    void
    gripper_serial::getMAXPOS(serial::Serial *port)
    {
        int add = 0x0116;
        float value = get_4byte(port, add);

        ROS_INFO_STREAM("gripper: max position: "
                        << value);
        maxposition_ = value;
    }

    void
    gripper_serial::getMAXSPEED(serial::Serial *port)
    {
        int add = 0x0114;
        float value = get_4byte(port, add);

        ROS_INFO_STREAM("gripper: max speed: "
                        << value);
        maxspeed_ = value;
    }

    void
    gripper_serial::getMAXFORCE(serial::Serial *port)
    {
        int add = 0x0118;
        float value = get_4byte(port, add);

        ROS_INFO_STREAM("gripper: max force: "
                        << value);
        maxforce_ = value;
    }

    void
    gripper_serial::getMAXCURRENT(serial::Serial *port)
    {
        int add = 0x0110;
        float value = get_4byte(port, add);

        ROS_INFO_STREAM("gripper: max current: "
                        << value);
        maxcurrent_ = value;
    }

    /////////////////////////////////////////////////////////////
    //CALLBACKS
    /////////////////////////////////////////////////////////////
    bool
    gripper_serial::setIDCallback(inspire_gripper::set_id::Request &req,
                               inspire_gripper::set_id::Response &res)
    {
        ROS_INFO("gripper: reset id");
        if (req.id > 0 && req.id < 255)
        {
            res.idgrab = setID(com_port_, req.id);
        }
        else
        {
            ROS_INFO("Gripper: error id([1 254])!");
            res.idgrab = false;
        }
    }

    bool
    gripper_serial::setREDU_RATIOCallback(inspire_gripper::set_redu_ratio::Request &req,
                                       inspire_gripper::set_redu_ratio::Response &res)
    {
        ROS_INFO("Gripper: reset redu_ratio");
        if (req.redu_ratio > -1 && req.redu_ratio < 3)
        {
            res.redu_ratiograb = setREDU_RATIO(com_port_, req.redu_ratio);
        }
        else
        {
            ROS_INFO("Gripper: error redu_ratio([0 2])!");
            res.redu_ratiograb = false;
        }
    }

    bool
    gripper_serial::setCLEAR_ERRORCallback(inspire_gripper::set_clear_error::Request &req,
                                        inspire_gripper::set_clear_error::Response &res)
    {
        ROS_INFO("gripper: clear error Cmd received ");
        res.setclear_error_accepted = setCLEAR_ERROR(com_port_);
    }

    bool
    gripper_serial::setSAVE_FLASHCallback(inspire_gripper::set_save_flash::Request &req,
                                       inspire_gripper::set_save_flash::Response &res)
    {
        ROS_INFO("gripper: save para to flash Cmd received ");
        res.setsave_flash_accepted = setSAVE_FLASH(com_port_);
    }

    bool
    gripper_serial::setRESET_PARACallback(inspire_gripper::set_reset_para::Request &req,
                                       inspire_gripper::set_reset_para::Response &res)
    {
        ROS_INFO("gripper: reset para Cmd received ");
        res.setreset_para_accepted = setRESET_PARA(com_port_);
    }

    bool 
    gripper_serial::setDROP_DETECTIONCallback(inspire_gripper::set_drop_detection::Request &req,
                                   inspire_gripper::set_drop_detection::Response &res)
    {
        ROS_INFO("gripper: set drop detection Cmd received ");
        res.setdrop_detection_accepted = setDROP_DETECTION(com_port_);
    }

    bool
    gripper_serial::setPOSCallback(inspire_gripper::set_pos::Request &req,
                                inspire_gripper::set_pos::Response &res)
    {
        ROS_INFO("gripper: set pos");
        if(0 <= req.pos && req.pos <= 16384)
        {
            res.pos_accepted = setPOS(com_port_, req.pos);
        }
        else
        {
            ROS_WARN("gripper: pos error!");
            res.pos_accepted = false;
        }
    }

    bool
    gripper_serial::setFORCECallback(inspire_gripper::set_force::Request &req,
                                  inspire_gripper::set_force::Response &res)
    {
        ROS_INFO("gripper: set force");
        if(0 <= req.force && req.force <= 16384)
        {
            res.force_accepted = setFORCE(com_port_, req.force);
        }
        else
        {
            ROS_WARN("gripper: force error!");
            res.force_accepted = false;
        }
    }

    bool
    gripper_serial::setSPEEDCallback(inspire_gripper::set_speed::Request &req,
                                  inspire_gripper::set_speed::Response &res)
    {
        ROS_INFO("gripper: set speed");
        if(0 <= req.speed && req.speed <= 16384)
        {
            res.speed_accepted = setSPEED(com_port_, req.speed);
        }
        else
        {
            ROS_WARN("gripper: speed error!");
            res.speed_accepted = false;
        }
    }

    bool
    gripper_serial::getPOS_ACTCallback(inspire_gripper::get_pos_act::Request &req,
                                    inspire_gripper::get_pos_act::Response &res)
    {
        ROS_INFO("gripper: Get act pos request received");
        getPOS_ACT(com_port_);
        res.curpos = curpos_;
    }

    bool
    gripper_serial::getFORCE_ACTCallback(inspire_gripper::get_force_act::Request &req,
                                      inspire_gripper::get_force_act::Response &res)
    {
        ROS_INFO("gripper: Get act force request received");

        getFORCE_ACT(com_port_);
        res.curforce = curforce_;
    }

    bool
    gripper_serial::getCURRENTCallback(inspire_gripper::get_current::Request &req,
                                    inspire_gripper::get_current::Response &res)
    {
        ROS_INFO("gripper: Get current request received");
        getCURRENT(com_port_);
        res.current = current_;
    }

    bool
    gripper_serial::getERRORCallback(inspire_gripper::get_error::Request &req,
                                  inspire_gripper::get_error::Response &res)
    {
        ROS_INFO("gripper: Get error request received");
        getERROR(com_port_);
        res.errorvalue = errorvalue_;
    }

    bool
    gripper_serial::getSTATUSCallback(inspire_gripper::get_status::Request &req,
                                   inspire_gripper::get_status::Response &res)
    {
        ROS_INFO("gripper: Get status request received");
        getSTATUS(com_port_);
        res.statusvalue = statusvalue_;
    }

    bool
    gripper_serial::getTEMPCallback(inspire_gripper::get_temp::Request &req,
                                 inspire_gripper::get_temp::Response &res)
    {
        ROS_INFO("gripper: Get temp request received");
        getTEMP(com_port_);
        res.tempvalue = tempvalue_;
    }

    bool 
    gripper_serial::getMAXPOSCallback(inspire_gripper::get_max_pos::Request &req,
                             inspire_gripper::get_max_pos::Response &res)
    {
        ROS_INFO("gripper: Get max pos request received");
        getMAXPOS(com_port_);
        res.maxposition = maxposition_;
    }

    bool 
    gripper_serial::getMAXSPEEDCallback(inspire_gripper::get_max_speed::Request &req,
                             inspire_gripper::get_max_speed::Response &res)
    {
        ROS_INFO("gripper: Get max speed request received");
        getMAXSPEED(com_port_);
        res.maxspeed = maxspeed_;
    }

    bool 
    gripper_serial::getMAXFORCECallback(inspire_gripper::get_max_force::Request &req,
                             inspire_gripper::get_max_force::Response &res)
    {
        ROS_INFO("gripper: Get max force request received");
        getMAXFORCE(com_port_);
        res.maxforce = maxforce_;
    }

    bool 
    gripper_serial::getMAXCURRENTCallback(inspire_gripper::get_max_current::Request &req,
                             inspire_gripper::get_max_current::Response &res)
    {
        ROS_INFO("gripper: Get max current request received");
        getMAXCURRENT(com_port_);
        res.maxcurrent = maxcurrent_;
    }

    ////////////////////////////////////////////////////
    //ADDITIONAL FUNCTIONS
    ////////////////////////////////////////////////////

    float
    gripper_serial::IEEE_754_to_float(uint8_t *raw)
    {
        int sign = (raw[0] >> 7) ? -1 : 1;
        int8_t exponent = (raw[0] << 1) + (raw[1] >> 7) - 126;

        uint32_t fraction_bits = ((raw[1] & 0x7F) << 16) + (raw[2] << 8) + raw[3];

        float fraction = 0.5f;
        for (uint8_t ii = 0; ii < 24; ++ii)
            fraction += ldexpf((fraction_bits >> (23 - ii)) & 1, -(ii + 1));

        float significand = sign * fraction;

        return ldexpf(significand, exponent);
    }

    void
    gripper_serial::float_to_IEEE_754(float position, unsigned int *output_array)
    {
        unsigned char *p_byte = (unsigned char *)(&position);

        for (size_t i = 0; i < sizeof(float); i++)
            output_array[i] = (static_cast<unsigned int>(p_byte[i]));
    }

    uint16_t
    gripper_serial::CRC16(uint16_t crc, uint16_t data)
    {
        const uint16_t tbl[256] = {
            0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
            0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
            0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
            0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
            0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
            0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
            0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
            0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
            0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
            0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
            0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
            0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
            0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
            0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
            0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
            0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
            0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
            0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
            0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
            0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
            0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
            0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
            0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
            0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
            0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
            0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
            0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
            0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
            0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
            0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
            0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
            0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040};

        return (((crc & 0xFF00) >> 8) ^ tbl[(crc & 0x00FF) ^ (data & 0x00FF)]);
    }
} // namespace inspire_gripper

#endif
