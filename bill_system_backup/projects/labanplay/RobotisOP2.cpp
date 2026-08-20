#include "RobotisOP2.h"
#include "utils.h"
#include <stdint.h>



const CRobotisOP2::ServoPositions CRobotisOP2::c_mpdirectionservopositionsHigh[(int)Laban::DIRECTION_MAX] =
{
    ServoPositions(2177, 3071, 1030), //RIGHT
    ServoPositions(3499, 2119, 1116), //RIGHT_FORWARD
    ServoPositions(3517, 1503, 1108), //FORWARD
    ServoPositions(3485, 1237, 1111), //LEFT_FORWARD
    ServoPositions(3485, 1237, 1111), //LEFT
    ServoPositions(610, 1446, 985), //LEFT_BACKWARD
    ServoPositions(665, 1526, 984), //BACKWARD
    ServoPositions(757, 1899, 987), //RIGHT_BACKWARD
    ServoPositions(4052, 1534, 984), //PLACE
};


const CRobotisOP2::ServoPositions CRobotisOP2::c_mpdirectionservopositionsLow[(int)Laban::DIRECTION_MAX] =
{
    ServoPositions(2182, 1984, 1082), //RIGHT
    ServoPositions(2387, 1845, 1228), //RIGHT_FORWARD
    ServoPositions(2561, 1546, 1179), //FORWARD
    ServoPositions(2579, 1383, 1180), //LEFT_FORWARD
    ServoPositions(2579, 1383, 1180), //LEFT
    ServoPositions(1558, 1562, 1002), //LEFT_BACKWARD
    ServoPositions(1558, 1562, 1002), //BACKWARD
    ServoPositions(1635, 1862, 1002), //RIGHT_BACKWARD
    ServoPositions(2140, 1530, 1011), //PLACE
};


const CRobotisOP2::ServoPositions CRobotisOP2::c_mpdirectionservopositionsMiddle[(int)Laban::DIRECTION_MAX] =
{
    ServoPositions(2117, 2484, 1040), //RIGHT
    ServoPositions(2175, 2515, 1607), //RIGHT_FORWARD
    ServoPositions(3091, 1515, 1118), //FORWARD
    ServoPositions(3154, 1308, 1097), //LEFT_FORWARD
    ServoPositions(3181, 1228, 1036), //LEFT
    ServoPositions(1197, 1560, 998), //LEFT_BACKWARD
    ServoPositions(1197, 1560, 998), //BACKWARD
    ServoPositions(1171, 1931, 1052), //RIGHT_BACKWARD
    ServoPositions(1294, 1571, 2772), //PLACE
};



const int CRobotisOP2::c_rgservoidAll[6] = 
{
    Robot::JointData::ID_R_SHOULDER_PITCH,
    Robot::JointData::ID_R_SHOULDER_ROLL,
    Robot::JointData::ID_R_ELBOW,
    Robot::JointData::ID_L_SHOULDER_PITCH,
    Robot::JointData::ID_L_SHOULDER_ROLL,
    Robot::JointData::ID_L_ELBOW,
};




CRobotisOP2::CRobotisOP2(void)
    :   m_pcm730(NULL)
    ,   m_plinuxcm730(NULL)
{ }



CRobotisOP2::~CRobotisOP2()
{
    Close();
}



void CRobotisOP2::BeginBatch(void)
{
    ++m_ibatchNested;
}



void CRobotisOP2::Close(void)
{
    if (m_pcm730 != NULL)
        {
        printf("Homing arms...\n");
        SetArmsToHomePosition();

        //Wait for all servos to finish moving
        printf("Waiting for motors to stop.\n");
        WaitForServosToStop(5000);
        printf("Motors stopped.\n");

        //Turn off the arm motors
        EnableServoTorque(false);

        //Restore parameters to what they were when we first opened the connection
        for (unsigned int iservo = 0; iservo < _countof(c_rgservoidAll); ++iservo)
            {
            int servoid = c_rgservoidAll[iservo];
            ServoState::Param *pparam = &m_mpservoidservostate[iservo].paramSav;


            m_pcm730->WriteWord(servoid, Robot::MX28::P_MOVING_SPEED_L, pparam->speed, NULL);
            m_pcm730->WriteByte(servoid, Robot::MX28::P_P_GAIN, pparam->pgain, NULL);
            }

        //Delete CM730 handler
        delete m_pcm730;
        m_pcm730 = NULL;
        }
    if (m_plinuxcm730 != NULL)
        {
        delete m_plinuxcm730;
        m_plinuxcm730 = NULL;
        }
}



void CRobotisOP2::EnableServoTorque(bool fEnable)
{
    if (m_pcm730 == NULL)
        return;


    int value = fEnable ? 1 : 0;


    for (const int *pservoid = c_rgservoidAll, *pservoidMax = c_rgservoidAll + _countof(c_rgservoidAll); pservoid < pservoidMax; ++pservoid)
        m_pcm730->WriteByte(*pservoid, Robot::MX28::P_TORQUE_ENABLE, value, NULL);
}



void CRobotisOP2::EndBatch(void)
{
    if (m_ibatchNested == 0)
        return;

    if (--m_ibatchNested == 0)
        {
        if (m_pcm730 == NULL)
            {
            //Not connected, just reset flags
            for (ServoState *pservostate = m_mpservoidservostate, *pservostateMax = m_mpservoidservostate + _countof(m_mpservoidservostate);
                 pservostate < pservostateMax;
                 ++pservostate)
                {
                pservostate->fBatchPositionIsSet = false;
                pservostate->fBatchSpeedIsSet = false;
                pservostate->settingLast = pservostate->settingBatch;
                }
            }
        else
            {
            //Executed batched movements and reset flags
            bool fSendSpeed = false;


            //Determine whether we need to send speeds as well as positions
            for (ServoState *pservostate = m_mpservoidservostate, *pservostateMax = m_mpservoidservostate + _countof(m_mpservoidservostate);
                 pservostate < pservostateMax;
                 ++pservostate)
                {
                if (pservostate->fBatchSpeedIsSet)
                    {
                    fSendSpeed = true;
                    break;
                    }
                }

            //Build parameter array for a sync write
            {
            unsigned int cservo = 0;
            int rgi[_countof(c_rgservoidAll) * (1 + 2 + 2)]; //Maximum of all servos, each with 1 byte ID, 2 byte angle, and 2 byte speed
            int *pi = rgi;
            ServoState *pservostate = m_mpservoidservostate;


            for (const int *pservoid = c_rgservoidAll, *pservoidMax = c_rgservoidAll + _countof(c_rgservoidAll);
                 pservoid < pservoidMax;
                 ++pservoid, ++pservostate)
                {
                if (!pservostate->fBatchPositionIsSet)
                    continue;

                ++cservo;
                *pi++ = *pservoid; //Set servo ID
                *pi++ = m_pcm730->GetLowByte(pservostate->settingBatch.spv); //Set goal position
                *pi++ = m_pcm730->GetHighByte(pservostate->settingBatch.spv);
                if (fSendSpeed)
                    {
                    *pi++ = m_pcm730->GetLowByte(pservostate->settingBatch.speed); //Set movement speed
                    *pi++ = m_pcm730->GetHighByte(pservostate->settingBatch.speed);
                    }
                }

            //Send settings to servos using a sychronous write
            m_pcm730->SyncWrite(Robot::MX28::P_GOAL_POSITION_L, fSendSpeed ? 5 : 3, cservo, rgi);
            }
            }
        }
}



bool CRobotisOP2::FCheckIfMoving(void)
{
    bool fIsMovingRet = false;


    if (m_pcm730 != NULL)
        {
        for (const int *pservoid = c_rgservoidAll, *pservoidMax = c_rgservoidAll + _countof(c_rgservoidAll); pservoid < pservoidMax; ++pservoid)
            {
            int b = 0;


            m_pcm730->ReadByte(*pservoid, Robot::MX28::P_MOVING, &b, NULL);
            if (b != 0)
                {
                fIsMovingRet = true;
                break;
                }
            }
        }

    return (fIsMovingRet);
}



int CRobotisOP2::GetServoIndex(int servoid)
{
    for (const int *pservoid = c_rgservoidAll, *pservoidMax = c_rgservoidAll + _countof(c_rgservoidAll); pservoid < pservoidMax; ++pservoid)
        {
        if (*pservoid == servoid)
            return ((int)(pservoid - c_rgservoidAll));
        }

    return (-1);
}



CRobotisOP2::SPV CRobotisOP2::GetServoPositionCur(int servoid)
{
    SPV spvRet = -1;


    if (m_pcm730 != NULL)
        m_pcm730->ReadWord(servoid, Robot::MX28::P_PRESENT_POSITION_L, &spvRet, NULL);

    return (spvRet);
}



CRobotisOP2::ServoPositions CRobotisOP2::GetServoPositions(Laban::Part part, const Laban::Position &position)
{
    const ServoPositions *pservopositionsRet;
    Laban::Direction direction = position.direction;
    bool fMirrorAngles = false;


    if ((part == Laban::ELBOW_LEFT) || (part == Laban::WRIST_LEFT))
        {
        fMirrorAngles = true;
        if (direction != Laban::PLACE)
            direction = (Laban::Direction)(6 - ((direction + 2) % 8));
        }

    switch (position.level)
        {
    default:
    case Laban::MIDDLE:
        pservopositionsRet = &c_mpdirectionservopositionsMiddle[(int)direction];
        break;

    case Laban::HIGH:
        pservopositionsRet = &c_mpdirectionservopositionsHigh[(int)direction];
        break;

    case Laban::LOW:
        pservopositionsRet = &c_mpdirectionservopositionsLow[(int)direction];
        break;
        }

    if (!fMirrorAngles)
        return (*pservopositionsRet);
    else
        {
        return (ServoPositions(
                Robot::MX28::GetMirrorValue(pservopositionsRet->spvShoulderPitch),
                Robot::MX28::GetMirrorValue(pservopositionsRet->spvShoulderRoll),
                Robot::MX28::GetMirrorValue(pservopositionsRet->spvElbow)));
        }
}



bool CRobotisOP2::Open(const char *szDevice)
{
    bool fRet = false;


    Close();

    m_plinuxcm730 = new Robot::LinuxCM730(szDevice);
    m_pcm730 = new Robot::CM730(m_plinuxcm730);

    if (!(fRet = m_pcm730->Connect()))
        Close();
    else
        {
        //Save important parameters we're going to change while open so we can restore them when we close
        for (unsigned int iservo = 0; iservo < _countof(c_rgservoidAll); ++iservo)
            {
            int servoid = c_rgservoidAll[iservo];
            ServoState *pservostate = &m_mpservoidservostate[iservo];
            ServoState::Param *pparam = &pservostate->paramSav;


            //Save the servo parameters that we need to restore on close
            m_pcm730->ReadWord(servoid, Robot::MX28::P_MOVING_SPEED_L, &pparam->speed, NULL);
            m_pcm730->ReadByte(servoid, Robot::MX28::P_P_GAIN, &pparam->pgain, NULL);

            //Enable the motor, set initial speed and gain
            m_pcm730->WriteByte(servoid, Robot::MX28::P_TORQUE_ENABLE, 1, NULL);
            m_pcm730->WriteWord(servoid, Robot::MX28::P_MOVING_SPEED_L, 0, NULL);
            m_pcm730->WriteByte(servoid, Robot::MX28::P_P_GAIN, 32, NULL);

            //Initialize servo entry with current settings
            pservostate->fBatchPositionIsSet = false;
            pservostate->fBatchSpeedIsSet = false;
            m_pcm730->ReadWord(servoid, Robot::MX28::P_PRESENT_POSITION_L, &pservostate->settingLast.spv, NULL);
            pservostate->settingLast.speed = 0;
            }
        }

    return (fRet);
}



void CRobotisOP2::SetArmsToHomePosition(void)
{
    Laban::Position position(Laban::PLACE, Laban::LOW);
    CRobotisOP2::ServoPositions servopositionsL = GetServoPositions(Laban::WRIST_LEFT, position);
    CRobotisOP2::ServoPositions servopositionsR = GetServoPositions(Laban::WRIST_RIGHT, position);


    //Set arms to move at a relaxed pace
    for (const int *pservoid = c_rgservoidAll, *pservoidMax = c_rgservoidAll + _countof(c_rgservoidAll); pservoid < pservoidMax; ++pservoid)
        m_pcm730->WriteWord(*pservoid, Robot::MX28::P_MOVING_SPEED_L, 192, NULL);

    //Set arms to relaxed position
    //  To ensure we clear the legs, first we straighten the elbows and move the upper arms away from the body if the upper arm isn't near the final position, ...
    m_pcm730->WriteWord(Robot::JointData::ID_R_ELBOW, Robot::MX28::P_GOAL_POSITION_L, servopositionsR.spvElbow, NULL);
    m_pcm730->WriteWord(Robot::JointData::ID_L_ELBOW, Robot::MX28::P_GOAL_POSITION_L, servopositionsL.spvElbow, NULL);

    if (abs(GetServoPositionCur(Robot::JointData::ID_R_SHOULDER_PITCH) - servopositionsR.spvShoulderPitch) > 50)
        m_pcm730->WriteWord(Robot::JointData::ID_R_SHOULDER_ROLL, Robot::MX28::P_GOAL_POSITION_L, 1800, NULL);
    if (abs(GetServoPositionCur(Robot::JointData::ID_L_SHOULDER_PITCH) - servopositionsL.spvShoulderPitch) > 50)
        m_pcm730->WriteWord(Robot::JointData::ID_L_SHOULDER_ROLL, Robot::MX28::P_GOAL_POSITION_L, Robot::MX28::GetMirrorValue(1800), NULL);
    WaitForServosToStop(5000);

    //..then rotate the upper arms down, ...
    m_pcm730->WriteWord(Robot::JointData::ID_R_SHOULDER_PITCH, Robot::MX28::P_GOAL_POSITION_L, servopositionsR.spvShoulderPitch, NULL);
    m_pcm730->WriteWord(Robot::JointData::ID_L_SHOULDER_PITCH, Robot::MX28::P_GOAL_POSITION_L, servopositionsL.spvShoulderPitch, NULL);
    WaitForServosToStop(5000);

    //... and finally bring the arms in
    m_pcm730->WriteWord(Robot::JointData::ID_R_SHOULDER_ROLL, Robot::MX28::P_MOVING_SPEED_L, 64, NULL);
    m_pcm730->WriteWord(Robot::JointData::ID_L_SHOULDER_ROLL, Robot::MX28::P_MOVING_SPEED_L, 64, NULL);
    m_pcm730->WriteWord(Robot::JointData::ID_R_SHOULDER_ROLL, Robot::MX28::P_GOAL_POSITION_L, servopositionsR.spvShoulderRoll, NULL);
    m_pcm730->WriteWord(Robot::JointData::ID_L_SHOULDER_ROLL, Robot::MX28::P_GOAL_POSITION_L, servopositionsL.spvShoulderRoll, NULL);
}



void CRobotisOP2::SetServoPosition(int servoid, SPV spv, int msDuration)
{
    if (m_pcm730 == NULL)
        return;


    int iservo = GetServoIndex(servoid);


    //Set moving speed if a move duration was specified
    if (iservo < 0)
        m_pcm730->WriteWord(servoid, Robot::MX28::P_GOAL_POSITION_L, spv, NULL);
    else
        {
        ServoState &servostate = m_mpservoidservostate[iservo];
        int speed = 0;


        if (spv != servostate.settingLast.spv)
            {
            //If we have a duration, calculate the speed need; otherwise speed is maximum (set by value 0)
            if (msDuration > 0)
                {
                //Speed unit is 0.114 rev/minute
                //Angle 4096 servo value units = 1 revolution
                //thus speed unit is 0.114 rev/minute * 1 minute / 60 sec * 4096 SVU/rev * 1000 ms / sec = 0.0077824 SVU/msec
                int delta = abs(spv - servostate.settingLast.spv);
                long long s;

                //s = (long long)delta * 100000L * 100000L / 216178L / msDuration / 100;
                //s = (long long)((float)delta / msDuration / 0.0077824);
                s = (long long)((double)delta / msDuration / (0.079 / 60.0 * 4096.0 / 1000.0));
                if (s < 1)
                    s = 1;
                else if (s > 65535)
                    s = 65535;
                speed = (int)s;

                if (servoid == Robot::JointData::ID_R_SHOULDER_PITCH)
                    printf("delta = %d, ms = %d, speed %lld\n", delta, msDuration, s);
                }

            //Apply/save new servo settings
            if (m_ibatchNested > 0)
                {
                //Batch mode, save the new settings
                servostate.settingBatch.spv = spv;
                servostate.settingBatch.speed = speed;

                servostate.fBatchPositionIsSet = true;
                servostate.fBatchSpeedIsSet = (speed != servostate.settingLast.speed);

                }
            else
                {
                servostate.settingLast.spv = spv;

                if (speed != servostate.settingLast.speed)
                    {
                    m_pcm730->WriteWord(servoid, Robot::MX28::P_MOVING_SPEED_L, speed, NULL);
                    servostate.settingLast.speed = speed;
                    }

                m_pcm730->WriteWord(servoid, Robot::MX28::P_GOAL_POSITION_L, spv, NULL);
                }
            }
        }
}



bool CRobotisOP2::WaitForServosToStop(int msTimeout)
{
    int msPassed = 0;
    static const int c_msCheckPeriod = 250; //How long to wait before checking again (milliseconds)


    while (FCheckIfMoving())
        {
        if (msPassed >= msTimeout)
            return (false);

        usleep(c_msCheckPeriod * 1000);
        msPassed += 250;
        }

    return (true);
}
