#include "stdafx.h"
#include "RGRRobotisOP2.h"
#include <time.h>
#include <unistd.h>


namespace RGRP = RemoteGestureRobotProtocol;



//Mapping from RemoteGestureRobotProtocol::Joint to per-joint info
const CRGRRobotisOP2::JointInfo CRGRRobotisOP2::c_mpjointjointinfo[9] =
{
    JointInfo(0, 0, 0), //JOINT_NONE
    JointInfo(Robot::JointData::ID_HEAD_TILT,        -1.0f, 211.0f), //JOINT_HEAD_PITCH
    JointInfo(Robot::JointData::ID_HEAD_PAN,         -1.0f, 180.0f), //JOINT_HEAD_YAW
    JointInfo(Robot::JointData::ID_L_SHOULDER_PITCH, -1.0f, 180.0f), //JOINT_SHOULDER_PITCH_L
    JointInfo(Robot::JointData::ID_R_SHOULDER_PITCH,  1.0f, 180.0f), //JOINT_SHOULDER_PITCH_R
    JointInfo(Robot::JointData::ID_L_SHOULDER_ROLL,   1.0f, 135.0f), //JOINT_SHOULDER_ROLL_L
    JointInfo(Robot::JointData::ID_R_SHOULDER_ROLL,  -1.0f, 225.0f), //JOINT_SHOULDER_ROLL_R
    JointInfo(Robot::JointData::ID_L_ELBOW,          -1.0f, 270.0f), //JOINT_ELBOW_L
    JointInfo(Robot::JointData::ID_R_ELBOW,           1.0f,   90.0), //JOINT_ELBOW_R
}; //static const JointInfo c_mpjointjointinfo[]






CRGRRobotisOP2::CRGRRobotisOP2(void)
    :   m_dmswcHomePoseTimeout(5000)
    ,   m_dmswcSafePoseTimeout(60000)
    ,   m_mswcLastActivity(0)
    ,   m_robotisop2()
    ,   m_robotstate(RS_Safe)
    ,   m_tms()
{ }



CRGRRobotisOP2::~CRGRRobotisOP2()
{
    Close();
}



void CRGRRobotisOP2::Close(void)
{
    m_robotisop2.Close();
}



void CRGRRobotisOP2::ExecuteMessage(RGRP::Command command, RGRP::CommandHeader *pcommandheader)
{
    m_mswcLastActivity = GetWallClockMS();


    switch (command)
        {
    default:
        printf("Ignoring unrecognized message type %d\n", pcommandheader->command);
        break;

    case RGRP::CMD_BEGINBATCH:
        puts("Command: Begin batch");
        m_robotisop2.BeginBatch();
        break;

    case RGRP::CMD_ENDBATCH:
        puts("Command: End batch");
        m_robotisop2.EndBatch();
        break;

    case RGRP::CMD_ENABLETORQUE:
        {
        RGRP::CommandEnableTorque *pcommandenabletorque = static_cast<RGRP::CommandEnableTorque *>(pcommandheader);
        const JointInfo &jointinfo = c_mpjointjointinfo[(int)pcommandenabletorque->joint];


        printf("Command: %sable torque joint %d (servo %d)\n",
                pcommandenabletorque->state ? "en" : "dis",
                pcommandenabletorque->joint,
                jointinfo.servoid);

        m_robotisop2.SetServoTorqueEnable(jointinfo.servoid, !!pcommandenabletorque->state);
        }
        break;

    case RGRP::CMD_JOINT:
        {
        RGRP::CommandJoint *pcommandjoint = static_cast<RGRP::CommandJoint *>(pcommandheader);


        if (pcommandjoint->joint < _countof(c_mpjointjointinfo))
            {
            const JointInfo &jointinfo = c_mpjointjointinfo[(int)pcommandjoint->joint];


            if (jointinfo.servoid != 0)
                {
                int iSPV = int(
                        ((float)pcommandjoint->angle * (float)CRobotisOP2::c_spvMax / 65536.0f * jointinfo.scaleSPV
                            + jointinfo.dspvOffset)
                        + 0.5f);

                while (iSPV < 0)
                    iSPV += CRobotisOP2::c_spvMax;
                while (iSPV >= CRobotisOP2::c_spvMax)
                    iSPV -= CRobotisOP2::c_spvMax;

                printf("Command: Joint %d (servo %d) to angle %f (raw %d, SPV %d) over %d ms\n",
                        pcommandjoint->joint,
                        jointinfo.servoid,
                        int(pcommandjoint->angle * 1800.0f / 32768.0f + 0.5f) / 10.0f,
                        pcommandjoint->angle,
                        iSPV,
                        pcommandjoint->msDuration);

                m_robotisop2.SetServoPosDur(jointinfo.servoid, (CRobotisOP2::SPV)iSPV, pcommandjoint->msDuration);
                }
            }

        ResetActivityTimer(pcommandjoint->msDuration);
        m_robotstate = RS_Active;
        }
        break;

    case RGRP::CMD_LABAN:
        {
        RGRP::CommandLaban *pcommandlaban = static_cast<RGRP::CommandLaban *>(pcommandheader);


        printf("Command: Laban limb %d to direction %d, level %d over %d ms\n",
                pcommandlaban->limb,
                pcommandlaban->direction,
                pcommandlaban->level,
                pcommandlaban->msDuration);
        if ((pcommandlaban->limb == RGRP::LIMB_WRIST_L) || (pcommandlaban->limb == RGRP::LIMB_WRIST_R))
            {
            static const CRobotisOP2::ServoID c_rgservoLeft[] =
                {
                Robot::JointData::ID_L_SHOULDER_PITCH,
                Robot::JointData::ID_L_SHOULDER_ROLL,
                Robot::JointData::ID_L_ELBOW,
                };
            static const CRobotisOP2::ServoID c_rgservoRight[] =
                {
                Robot::JointData::ID_L_SHOULDER_PITCH,
                Robot::JointData::ID_L_SHOULDER_ROLL,
                Robot::JointData::ID_L_ELBOW,
                };

            CRobotisOP2::ServoPositions servopositions = m_robotisop2.ConvertLabanToServoPositions(
                    (Laban::Part)pcommandlaban->limb,
                    Laban::Position(
                        (Laban::Direction)pcommandlaban->direction,
                        (Laban::Level)pcommandlaban->level));
            const CRobotisOP2::ServoID *pservoid = (pcommandlaban->limb == RGRP::LIMB_WRIST_L) ? c_rgservoLeft : c_rgservoRight;


            m_robotisop2.BeginBatch();
            m_robotisop2.SetServoPosDur(*pservoid++, servopositions.spvShoulderPitch, pcommandlaban->msDuration);
            m_robotisop2.SetServoPosDur(*pservoid++, servopositions.spvShoulderRoll,  pcommandlaban->msDuration);
            m_robotisop2.SetServoPosDur(*pservoid,   servopositions.spvElbow,         pcommandlaban->msDuration);
            m_robotisop2.EndBatch();

            m_robotstate = RS_Active;
            }
        }
        break;

    case RGRP::CMD_POSEHOME:
        puts("Command: Set home pose");
        m_robotisop2.SetPoseToHome();
        m_robotstate = RS_Homed;
        break;

    case RGRP::CMD_POSESAFE:
        puts("Command: Set safe pose");
        m_robotisop2.SetPoseToSafe();
        m_robotstate = RS_Safe;
        break;

    case RGRP::CMD_STOP:
        puts("*****ERROR: CMD_STOP cannot be handled in ExecuteCommand()");
        break;

    case RGRP::CMD_STOPEMERGENCY:
        puts("*****ERROR: CMD_STOPEMERGENCY cannot be handled in ExecuteCommand()");
        break;
        }; //switch (pcommandheader)
}



CRGRRobotisOP2::MSWC CRGRRobotisOP2::GetWallClockMS(void)
{
    struct timespec ts;


    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
}



bool CRGRRobotisOP2::Open(const char *szDeviceCM730)
{
    bool fOKRet;


    fOKRet = m_robotisop2.Open(szDeviceCM730);
    if (fOKRet)
        {
        //Start robot in safe pose
        m_robotisop2.SetPoseToSafe();
        m_robotstate = RS_Safe;

        //Reset timed message state
        m_mswcLastActivity = GetWallClockMS();
        m_tms.mswcStart = GetWallClockMS();
        }

    return (fOKRet);
}



void CRGRRobotisOP2::ProcessMessage(RemoteGestureRobotProtocol::CommandHeader *pcommandheader, CServer *pserver)
{
    bool fCanQueueMessage = true;
    bool fIgnoreMessage = false;
    bool fMessageOK = true;
    MSWC mswcStartMessage = 0;
    RGRP::TimestampedCommandHeader *ptimestampedcommandheader = static_cast<RGRP::TimestampedCommandHeader *>(pcommandheader);


    ResetActivityTimer();


    if (!RGRP::FIsTimestampedMessage((RGRP::Command)pcommandheader->command))
        mswcStartMessage = GetWallClockMS() - m_tms.mswcStart; //Fake a timestamp so it can get queued if needed
    else
        {
        ptimestampedcommandheader->NToH();
        mswcStartMessage = ptimestampedcommandheader->msecStart;
        //printf("Message timestamp: %lld\n", mswcStartMessage);
        }


    switch (pcommandheader->command)
        {
    default:
        printf("Ignoring unrecognized message type %d\n", pcommandheader->command);
        fMessageOK = false;
        break;

    case RGRP::CMD_BEGINBATCH:
        {
        RGRP::CommandBeginBatch *pbb = static_cast<RGRP::CommandBeginBatch *>(pcommandheader);


        //puts("Received: Begin batch\);
        pbb->NToH();
        }
        break;

    case RGRP::CMD_ENABLETORQUE:
        {
        RGRP::CommandEnableTorque *pet = static_cast<RGRP::CommandEnableTorque *>(pcommandheader);


        //puts("Received: Enable torque");
        pet->NToH();
        }
        break;

    case RGRP::CMD_ENDBATCH:
        {
        RGRP::CommandEndBatch *peb = static_cast<RGRP::CommandEndBatch *>(pcommandheader);


        //puts("Received: End batch");
        peb->NToH();
        }
        break;

    case RGRP::CMD_JOINT:
        {
        RGRP::CommandJoint *pcommandjoint = static_cast<RGRP::CommandJoint *>(pcommandheader);


        //puts("Received: Set joint");
        pcommandjoint->NToH();
        if (pcommandjoint->joint >= _countof(c_mpjointjointinfo))
            fIgnoreMessage = true;
        }
        break;

    case RGRP::CMD_LABAN:
        {
        RGRP::CommandLaban *pcommandlaban = static_cast<RGRP::CommandLaban *>(pcommandheader);


        //puts("Received: Set Laban");
        pcommandlaban->NToH();
        }
        break;

    case RGRP::CMD_POSEHOME:
        {
        RGRP::CommandPoseHome *pph = static_cast<RGRP::CommandPoseHome *>(pcommandheader);


        //puts("Received: Set home pose");
        pph->NToH();
        }
        break;

    case RGRP::CMD_POSESAFE:
        {
        RGRP::CommandPoseSafe *pps = static_cast<RGRP::CommandPoseSafe *>(pcommandheader);


        //puts("Received: Set safe pose");
        pps->NToH();
        }
        break;

    case RGRP::CMD_STOP:
        fIgnoreMessage = true; //We'll always act upon it immediately here
        m_robotisop2.StopServos();
        m_robotisop2.ClearBatch();
        m_tms.Clear();
        puts("Command: Stop");
        break;

    case RGRP::CMD_STOPEMERGENCY:
        fIgnoreMessage = true; //We'll always act upon it immediately here
        m_robotisop2.StopServos();
        m_robotisop2.SetServoTorqueEnable(0, false);
        m_robotisop2.ClearBatch();
        m_tms.Clear();
        m_robotstate = RS_Stopped; //Disable activity timeouts
        puts("Command: *****EMERGENCY STOP*****");
        break;
    }; //switch (pcommandheader)

    //Acknowledge the message
    if (!fMessageOK)
        pserver->Write("NAK\n", 4);
    else
        pserver->Write("OK\n", 3);

    //If message is a timestamped message, add to queue or execute immediately
    if (!fIgnoreMessage)
        {
        if (!fCanQueueMessage
                || (m_tms.queuevecb.empty()
                    && (mswcStartMessage <= (GetWallClockMS() - m_tms.mswcStart))))
            {
            //If the robot is currently in safe pose, move to the home pose first
            if (m_robotstate == RS_Safe)
                SetPoseToHome();

            //It's a non-queueable message or the timestamped message queue is empty
            //and the message's timestamp is earlier than the current message time.
            m_tms.mswcStart = GetWallClockMS() - mswcStartMessage;
            ExecuteMessage((RGRP::Command)(int)pcommandheader->command, pcommandheader);
            }
        else
            {
            //It's a timestamped message--the timestamped message queue is not
            //empty or the timestamp is in the future.
            uint8_t *pb = reinterpret_cast<uint8_t *>(pcommandheader);


            pcommandheader->NToH();
            m_tms.queuevecb.push(VecB(pb, pb + sizeof(RGRP::CommandHeader) + pcommandheader->cb));
            //printf("tms queue: %d, wall clock: %llu\n", m_tms.queuevecb.size(), GetWallClockMS() - m_tms.mswcStart);
            }
        }
}



void CRGRRobotisOP2::ResetActivityTimer(MSWC dmswcActivity)
{
    m_mswcLastActivity = GetWallClockMS() + dmswcActivity;
}



void CRGRRobotisOP2::SetPoseToHome(void)
{
    m_tms.Clear();
    m_robotisop2.SetPoseToHome();
    m_robotstate = RS_Homed;
}



void CRGRRobotisOP2::SetPoseToSafe(void)
{
    m_tms.Clear();
    m_robotisop2.SetPoseToSafe();
    m_robotstate = RS_Safe;
}



void CRGRRobotisOP2::SetTimeouts(unsigned long msHomePoseTimeout, unsigned long msSafePoseTimeout)
{
    m_dmswcHomePoseTimeout = msHomePoseTimeout;
    m_dmswcSafePoseTimeout = msSafePoseTimeout;
}



void CRGRRobotisOP2::Update(bool *pfActivityTimedout)
{
    *pfActivityTimedout = false;


    //Time to process the next message on the timed queue?
    while (!m_tms.queuevecb.empty())
        {
        MSWC mswcCur = GetWallClockMS() - m_tms.mswcStart;
        MSWC mswcStartMessage = 0;
        RGRP::CommandHeader *pcommandheader = reinterpret_cast<RGRP::CommandHeader *>(m_tms.queuevecb.front().data());


        if (pcommandheader->command == RGRP::CMD_ENDBATCH)
            mswcStartMessage = mswcCur;
        else
            mswcStartMessage = static_cast<RGRP::TimestampedCommandHeader *>(pcommandheader)->msecStart;

        if (mswcCur < mswcStartMessage)
            {
            ResetActivityTimer();
            break; //Not yet time for the next message, continue doing other stuff
            }
        else
            {
            //printf("Executing message w/timestamp %lld @ wc %lld\n", mswcStartMessage, mswcCur);

            //If the robot is currently in safe pose, move to the home pose first
            if (m_robotstate == RS_Safe)
                SetPoseToHome();

            if (!m_robotisop2.FIsBatching())
                m_tms.mswcStart = GetWallClockMS() - mswcStartMessage;
        
            ExecuteMessage((RGRP::Command)pcommandheader->command, pcommandheader);
            m_tms.queuevecb.pop();
            //printf("tms queue: %d, wall clock: %llu\n", m_tms.queuevecb.size(), GetWallClockMS() - m_tms.mswcStart);
            }
        }


    //If there's no queued timestamped message, do we have any activity timeouts?
    if (m_tms.queuevecb.empty())
        {
        if (m_robotstate < RS_Homed)
            {
            MSWC msNow = GetWallClockMS();
            MSWC dmswcIdle = msNow - m_mswcLastActivity;


            if ((dmswcIdle < c_dmswcMax) && (dmswcIdle >= m_dmswcHomePoseTimeout))
                {
                puts("Activity timeout--setting home pose");
                printf("Robot state %d\n", m_robotstate);
                *pfActivityTimedout = true;
                m_robotisop2.ClearBatch();
                
                if (m_robotisop2.GetPose() != CRobotisOP2::POSE_Home)
                    m_robotisop2.SetPoseToHome();
                m_robotstate = RS_Homed;
                }
            }
        else if (m_robotstate < RS_Safe)
            {
            MSWC msNow = GetWallClockMS();
            MSWC dmswcIdle = msNow - m_mswcLastActivity;


            if ((dmswcIdle < c_dmswcMax) && (dmswcIdle >= m_dmswcSafePoseTimeout))
                {
                puts("Activity timeout--setting safe pose");
                *pfActivityTimedout = true;
                m_robotisop2.ClearBatch();

                if (m_robotisop2.GetPose() != CRobotisOP2::POSE_Safe)
                    m_robotisop2.SetPoseToSafe();
                m_robotstate = RS_Safe;
                }
            }
        }
}
