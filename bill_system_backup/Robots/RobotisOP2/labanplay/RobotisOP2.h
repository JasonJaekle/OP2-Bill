#pragma once
#include "Laban.h"
#include "LinuxDARwIn.h"
#include "utils.h"



class CRobotisOP2
{
public:
    typedef int SPV; //Servo position value (0 - 4095 for 0 - 360 degrees)


public:
    struct ServoPositions
    {
        SPV spvShoulderPitch;
        SPV spvShoulderRoll;
        SPV spvElbow;


        ServoPositions(void)
            :   spvShoulderPitch(0)
            ,   spvShoulderRoll(0)
            ,   spvElbow(0)
        { }
        ServoPositions(int spvShoulderPitchIn, int spvShoulderRollIn, int spvElbowIn)
            :   spvShoulderPitch(spvShoulderPitchIn)
            ,   spvShoulderRoll(spvShoulderRollIn)
            ,   spvElbow(spvElbowIn)
        { }
    };


public:
    static ServoPositions GetServoPositions(Laban::Part part, const Laban::Position &position);


public:
    CRobotisOP2(void);
    ~CRobotisOP2();


    void BeginBatch(void);
    void Close(void);
    void EndBatch(void);
    void EnableServoTorque(bool fEnable);
    bool FCheckIfMoving(void);
    bool FIsOpen(void) { return (m_pcm730 != NULL); }
    Robot::CM730 *GetCM730(void) { return (m_pcm730); }
    SPV GetServoPositionCur(int servoid);
    bool Open(const char *szDevice);
    void SetServoPosition(int servoid, SPV spv, int msDuration = 0);
    void SetArmsToHomePosition(void);
    bool WaitForServosToStop(int msTimeout = 100);


protected:
    struct ServoState
    {
        struct Param
        {
            int speed; //Speed to move towards goal
            int pgain; //PID proportional gain


            Param(void)
                :   speed(0)
                ,   pgain(0)
            { }
        }; //struct Param


        struct Setting
        {
            SPV spv; //Servo angle in 0 - 4096 units
            int speed; //Servo movement speed (in units of 0.114 rpm == 0.684 deg per sec == 7.7824 servo value units per sec)

            Setting(void)
                :   spv(0)
                ,   speed(0)
            { }
        }; //struct Setting


        bool fBatchPositionIsSet; //If true, settingBatch.spv has been set
        bool fBatchSpeedIsSet; //If true, settingBatch.speed has been set
        Param paramSav; //Servo parameters saved when we connected to the CM-730 so we can restore them on close
        Setting settingBatch; //Pending servo settings when batching is enabled
        Setting settingLast; //Last settings sent to servo


        ServoState(void)
            :   fBatchPositionIsSet(false)
            ,   fBatchSpeedIsSet(false)
            ,   paramSav()
            ,   settingBatch()
            ,   settingLast()
        {}
    }; //struct ServoState


protected:
    static const ServoPositions c_mpdirectionservopositionsHigh[(int)Laban::DIRECTION_MAX];
    static const ServoPositions c_mpdirectionservopositionsLow[(int)Laban::DIRECTION_MAX];
    static const ServoPositions c_mpdirectionservopositionsMiddle[(int)Laban::DIRECTION_MAX];
    static const int c_rgservoidAll[6]; //ID of all servos we play with


protected:
    int GetServoIndex(int servoid);


protected:
    unsigned int m_ibatchNested; //Count of nested levels of calls to BeginBatch() without matching calls to EndBatch()
    Robot::CM730 *m_pcm730; //If non-NULL, Robot controller interface object
    Robot::LinuxCM730 *m_plinuxcm730; //CM730 hardware abstraction layer for Linux
    ServoState m_mpservoidservostate[_countof(c_rgservoidAll)]; //Information for each servo
}; //class CRobotisOP2
