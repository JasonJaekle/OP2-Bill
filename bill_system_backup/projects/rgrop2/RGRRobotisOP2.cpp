#include "stdafx.h"
#include "RGRRobotisOP2.h"
#include <time.h>
#include <unistd.h>


namespace RGRP = RemoteGestureRobotProtocol;



//Mapping from RemoteGestureRobotProtocol::Joint to per-joint info
const CRGRRobotisOP2::JointInfo CRGRRobotisOP2::c_mpjointjointinfo[20] =
{
    JointInfo(0, 0, 0, 0, 0), //JOINT_NONE
    JointInfo(Robot::JointData::ID_HEAD_TILT,         1.0f, 211.0f, 1800, 2600), //JOINT_HEAD_PITCH
    JointInfo(Robot::JointData::ID_HEAD_PAN,         -1.0f, 180.0f, 1024, 3072), //JOINT_HEAD_YAW
    JointInfo(0, 0, 0, 0, 0), //JOINT_TORSO_YAW
    JointInfo(Robot::JointData::ID_L_SHOULDER_PITCH, -1.0f, 180.0f,    0, 3072), //JOINT_SHOULDER_PITCH_L
    JointInfo(Robot::JointData::ID_R_SHOULDER_PITCH,  1.0f, 180.0f, 1024, 4096), //JOINT_SHOULDER_PITCH_R
    JointInfo(Robot::JointData::ID_L_SHOULDER_ROLL,  -1.0f, 135.0f,  600, 2596), //JOINT_SHOULDER_ROLL_L
    JointInfo(Robot::JointData::ID_R_SHOULDER_ROLL,   1.0f, 225.0f,  600, 3500), //JOINT_SHOULDER_ROLL_R
    JointInfo(Robot::JointData::ID_L_ELBOW,          -1.0f, 270.0f, 1300, 3092), //JOINT_ELBOW_L
    JointInfo(Robot::JointData::ID_R_ELBOW,           1.0f,  90.0f, 1000, 2800), //JOINT_ELBOW_R
    JointInfo(Robot::JointData::ID_L_HIP_PITCH,       1.0f, 180.0f, 1746, 3146), //JOINT_HIP_PITCH_L
    JointInfo(Robot::JointData::ID_R_HIP_PITCH,      -1.0f, 180.0f,  950, 2350), //JOINT_HIP_PITCH_R
    JointInfo(Robot::JointData::ID_L_HIP_ROLL,       -1.0f, 180.0f, 1396, 2086), //JOINT_HIP_ROLL_L
    JointInfo(Robot::JointData::ID_R_HIP_ROLL,        1.0f, 180.0f, 2010, 2700), //JOINT_HIP_ROLL_R
    JointInfo(Robot::JointData::ID_L_KNEE,           -1.0f, 180.0f, 1296, 3092), //JOINT_KNEE_L
    JointInfo(Robot::JointData::ID_R_KNEE,            1.0f, 180.0f, 2024, 3510), //JOINT_KNEE_R
    JointInfo(Robot::JointData::ID_L_ANKLE_PITCH,    -1.0f, 180.0f, 1396, 2446), //JOINT_ANKLE_PITCH_L
    JointInfo(Robot::JointData::ID_R_ANKLE_PITCH,     1.0f, 180.0f, 1650, 2700), //JOINT_ANKLE_PITCH_R
    JointInfo(Robot::JointData::ID_L_ANKLE_ROLL,      1.0f, 180.0f, 1145, 2846), //JOINT_ANKLE_ROLL_L
    JointInfo(Robot::JointData::ID_R_ANKLE_ROLL,     -1.0f, 180.0f, 1250, 2950), //JOINT_ANKLE_ROLL_R
}; //static const JointInfo c_mpjointjointinfo[]






CRGRRobotisOP2::CRGRRobotisOP2(void)
    :   m_cbatchOpen(0)
    ,   m_dmswcHomePoseTimeout(5000)
    ,   m_dmswcSafePoseTimeout(60000)
    ,   m_fIsSimulated(false)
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
    m_fIsSimulated = false;
    m_robotisop2.Close();
}



void CRGRRobotisOP2::ExecuteMessage(RGRP::MessageType messagetype, RGRP::MessageHeader *pmessageheader)
{
    m_mswcLastActivity = GetWallClockMS();


    switch (messagetype)
        {
    default:
        printf("Ignoring unrecognized message type %d\n", pmessageheader->messagetype);
        break;

    case RGRP::MT_NONE:
        //Silently ignore
        break;

    case RGRP::MT_CMD_BEGINBATCH:
        //puts("Command: Begin batch");
        m_robotisop2.BeginBatch();
        break;

    case RGRP::MT_CMD_ENDBATCH:
        //puts("Command: End batch");
        m_robotisop2.EndBatch();
        break;

    case RGRP::MT_CMD_ENABLETORQUE:
        {
        RGRP::CommandEnableTorque *pcommandenabletorque = static_cast<RGRP::CommandEnableTorque *>(pmessageheader);
        const JointInfo &jointinfo = c_mpjointjointinfo[(int)pcommandenabletorque->joint];


#ifdef NOTDEF
        printf("Command: %sable torque joint %d (servo %d)\n",
                pcommandenabletorque->state ? "en" : "dis",
                pcommandenabletorque->joint,
                jointinfo.servoid);
#endif//NOTDEF

        if (!m_fIsSimulated)
            m_robotisop2.SetServoTorqueEnable(jointinfo.servoid, !!pcommandenabletorque->state);
        }
        break;

    case RGRP::MT_CMD_JOINT:
        {
        RGRP::CommandJoint *pcommandjoint = static_cast<RGRP::CommandJoint *>(pmessageheader);


        if (pcommandjoint->joint < _countof(c_mpjointjointinfo))
            {
            const JointInfo &jointinfo = c_mpjointjointinfo[(int)pcommandjoint->joint];


            if (jointinfo.servoid != 0)
                {
                int iSPV = int(
                        ((float)pcommandjoint->angle * (float)CRobotisOP2::c_spvMax / 65536.0f * jointinfo.scaleSPV
                            + jointinfo.dspvOffset)
                        + 0.5f);

                if (iSPV < jointinfo.spvMin)
                    iSPV = jointinfo.spvMin;
                else if (iSPV >= jointinfo.spvMax)
                    iSPV = jointinfo.spvMax - 1;

#ifndef NOTDEF
                printf("Command: Joint %d (servo %d) to angle %f (raw %d, SPV %d) over %d ms\n",
                        pcommandjoint->joint,
                        jointinfo.servoid,
                        int(pcommandjoint->angle * 1800.0f / 32768.0f + 0.5f) / 10.0f,
                        pcommandjoint->angle,
                        iSPV,
                        pcommandjoint->msDuration);
#endif//NOTDEF

                if (!m_fIsSimulated)
                    m_robotisop2.SetServoPosDur(jointinfo.servoid, (CRobotisOP2::SPV)iSPV, pcommandjoint->msDuration);
                }
            }

        ResetActivityTimer(pcommandjoint->msDuration);
        m_robotstate = RS_Active;
        }
        break;

    case RGRP::MT_CMD_LABAN:
        {
        RGRP::CommandLaban *pcommandlaban = static_cast<RGRP::CommandLaban *>(pmessageheader);


#ifdef NOTDEF
        printf("Command: Laban limb %d to direction %d, level %d over %d ms\n",
                pcommandlaban->limb,
                pcommandlaban->direction,
                pcommandlaban->level,
                pcommandlaban->msDuration);
#endif//NOTDEF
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


            if (!m_fIsSimulated)
                {
                m_robotisop2.BeginBatch();
                m_robotisop2.SetServoPosDur(*pservoid++, servopositions.spvShoulderPitch, pcommandlaban->msDuration);
                m_robotisop2.SetServoPosDur(*pservoid++, servopositions.spvShoulderRoll,  pcommandlaban->msDuration);
                m_robotisop2.SetServoPosDur(*pservoid,   servopositions.spvElbow,         pcommandlaban->msDuration);
                m_robotisop2.EndBatch();
                }

            m_robotstate = RS_Active;
            }
        }
        break;

    case RGRP::MT_CMD_POSEHOME:
        //puts("Command: Set home pose");
        if (!m_fIsSimulated)
            m_robotisop2.SetPoseToHome();
        m_robotstate = RS_Homed;
        break;

    case RGRP::MT_CMD_POSESAFE:
        //puts("Command: Set safe pose");
        if (!m_fIsSimulated)
            m_robotisop2.SetPoseToSafe(true); //For CMD_POSESAFE, always force moving to the safe pose
        m_robotstate = RS_Safe;
        break;

    case RGRP::MT_CMD_STOP:
        puts("*****ERROR: CMD_STOP cannot be handled in ExecuteCommand()");
        break;

    case RGRP::MT_CMD_STOPEMERGENCY:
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



bool CRGRRobotisOP2::OpenSimulated(void)
{
    Close();
    m_fIsSimulated = true;

    return (true);
}



void CRGRRobotisOP2::ProcessMessage(RemoteGestureRobotProtocol::MessageHeader *pmessageheader, CServer *pserver)
{
    bool fCanQueueMessage = true;
    bool fIgnoreMessage = false;
    MSWC mswcStartMessage = 0;
    RGRP::Status status = RGRP::STATUS_OK;
    RGRP::TimestampedMessageHeader *ptimestampedmessageheader = static_cast<RGRP::TimestampedMessageHeader *>(pmessageheader);


    ResetActivityTimer();


    if (!RGRP::FIsTimestampedMessage((RGRP::MessageType)pmessageheader->messagetype))
        mswcStartMessage = GetWallClockMS() - m_tms.mswcStart; //Fake a timestamp so it can get queued if needed
    else
        {
        ptimestampedmessageheader->NToH();
        mswcStartMessage = ptimestampedmessageheader->msecStart;
        //printf("Message timestamp: %lld\n", mswcStartMessage);
        }


    switch (pmessageheader->messagetype)
        {
    default:
        printf("Ignoring unrecognized message type %d\n", pmessageheader->messagetype);
        status = RGRP::STATUS_UNRECOGNIZED_MESSAGE;
        break;

    case RGRP::MT_NONE:
        //Silently ignore
        fIgnoreMessage = true;
        break;

    case RGRP::MT_CMD_BEGINBATCH:
        {
        RGRP::CommandBeginBatch *pbb = static_cast<RGRP::CommandBeginBatch *>(pmessageheader);


        //puts("Received: Begin batch\);
        pbb->NToH();
        m_cbatchOpen++;
        }
        break;

    case RGRP::MT_CMD_ENABLETORQUE:
        {
        RGRP::CommandEnableTorque *pet = static_cast<RGRP::CommandEnableTorque *>(pmessageheader);


        //puts("Received: Enable torque");
        pet->NToH();
        }
        break;

    case RGRP::MT_CMD_ENDBATCH:
        {
        RGRP::CommandEndBatch *peb = static_cast<RGRP::CommandEndBatch *>(pmessageheader);


        //puts("Received: End batch");
        peb->NToH();
        if (m_cbatchOpen == 0)
            status = RGRP::STATUS_UNEXPECTED_MESSAGE;
        else
            --m_cbatchOpen;
        }
        break;

    case RGRP::MT_CMD_JOINT:
        {
        RGRP::CommandJoint *pcommandjoint = static_cast<RGRP::CommandJoint *>(pmessageheader);


        //puts("Received: Set joint");
        pcommandjoint->NToH();
        if (pcommandjoint->joint >= _countof(c_mpjointjointinfo))
            fIgnoreMessage = true;
        }
        break;

    case RGRP::MT_CMD_LABAN:
        {
        RGRP::CommandLaban *pcommandlaban = static_cast<RGRP::CommandLaban *>(pmessageheader);


        //puts("Received: Set Laban");
        pcommandlaban->NToH();
        }
        break;

    case RGRP::MT_CMD_POSEHOME:
        {
        RGRP::CommandPoseHome *pph = static_cast<RGRP::CommandPoseHome *>(pmessageheader);


        //puts("Received: Set home pose");
        pph->NToH();
        }
        break;

    case RGRP::MT_CMD_POSESAFE:
        {
        RGRP::CommandPoseSafe *pps = static_cast<RGRP::CommandPoseSafe *>(pmessageheader);


        //puts("Received: Set safe pose");
        pps->NToH();
        }
        break;

    case RGRP::MT_CMD_STOP:
        fIgnoreMessage = true; //We'll always act upon it immediately here
        if (!m_fIsSimulated)
            m_robotisop2.StopServos();
        m_robotisop2.ClearBatch();
        m_cbatchOpen = 0;
        m_tms.Clear();
        puts("Command: Stop");
        break;

    case RGRP::MT_CMD_STOPEMERGENCY:
        fIgnoreMessage = true; //We'll always act upon it immediately here
        if (!m_fIsSimulated)
            {
            m_robotisop2.StopServos();
            m_robotisop2.SetServoTorqueEnable(0, false);
            }
        m_robotisop2.ClearBatch();
        m_cbatchOpen = 0;
        m_tms.Clear();
        m_robotstate = RS_Stopped; //Disable activity timeouts
        puts("Command: *****EMERGENCY STOP*****");
        break;
    }; //switch (pcommandheader)

    //Acknowledge the message
    {
    RGRP::ReplyStatus replystatus;


    replystatus.status = status;
    replystatus.HToN();
    pserver->Write(&replystatus, sizeof(replystatus));
    }

    //If message is a timestamped message, add to queue or execute immediately
    if ((status == RGRP::STATUS_OK) && !fIgnoreMessage)
        {
        if (!fCanQueueMessage
                || (m_tms.queuevecb.empty()
                    && (mswcStartMessage <= (GetWallClockMS() - m_tms.mswcStart))))
            {
            //If the robot is currently in safe pose, move to the home pose first
            if (m_robotisop2.FPoseIsSafe())
                SetPoseToHome();

            //It's a non-queueable message or the timestamped message queue is empty
            //and the message's timestamp is earlier than the current message time.
            m_tms.mswcStart = GetWallClockMS() - mswcStartMessage;
            ExecuteMessage((RGRP::MessageType)(int)pmessageheader->messagetype, pmessageheader);
            }
        else
            {
            //It's a timestamped message--the timestamped message queue is not
            //empty or the timestamp is in the future.
            uint8_t *pb = reinterpret_cast<uint8_t *>(pmessageheader);


            pmessageheader->NToH();
            m_tms.queuevecb.push(VecB(pb, pb + sizeof(RGRP::MessageHeader) + pmessageheader->cb));
            //printf("tms queue: %d, wall clock: %llu\n", m_tms.queuevecb.size(), GetWallClockMS() - m_tms.mswcStart);
            }
        }
}



void CRGRRobotisOP2::ResetActivityTimer(MSWC dmswcActivity)
{
    m_mswcLastActivity = GetWallClockMS() + dmswcActivity;
}



void CRGRRobotisOP2::SetPoseMode(CRobotisOP2::PoseMode posemode)
{
    if (!m_fIsSimulated)
        m_robotisop2.SetPoseMode(posemode);
}



void CRGRRobotisOP2::SetPoseToHome(void)
{
    m_tms.Clear();
    if (!m_fIsSimulated)
        m_robotisop2.SetPoseToHome();
    m_robotstate = RS_Homed;
    ResetActivityTimer();
}



void CRGRRobotisOP2::SetPoseToSafe(void)
{
    m_tms.Clear();
    if (!m_fIsSimulated)
        m_robotisop2.SetPoseToSafe();
    m_robotstate = RS_Safe;
    ResetActivityTimer();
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
        RGRP::MessageHeader *pmessageheader = reinterpret_cast<RGRP::MessageHeader *>(m_tms.queuevecb.front().data());


        if (pmessageheader->messagetype == RGRP::MT_CMD_ENDBATCH)
            mswcStartMessage = mswcCur;
        else
            mswcStartMessage = static_cast<RGRP::TimestampedMessageHeader *>(pmessageheader)->msecStart;

        //If we're not in the middle of batch, check to see if we've hit the message starting time
        if (!m_robotisop2.FIsBatching() && (mswcCur < mswcStartMessage))
            {
            ResetActivityTimer();
            break; //Not yet time for the next message, continue doing other stuff
            }
        else
            {
            //printf("Executing message w/timestamp %lld @ wc %lld\n", mswcStartMessage, mswcCur);

            //If the robot is currently in safe pose, move to the home pose first
            if (!m_fIsSimulated)
                {
                if (m_robotisop2.FPoseIsSafe())
                    SetPoseToHome();
                }

            if (!m_robotisop2.FIsBatching())
                m_tms.mswcStart = GetWallClockMS() - mswcStartMessage;
        
            ExecuteMessage((RGRP::MessageType)pmessageheader->messagetype, pmessageheader);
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
                *pfActivityTimedout = true;
                m_robotisop2.ClearBatch();
                m_cbatchOpen = 0;
                if (!m_fIsSimulated && !m_robotisop2.FPoseIsSafe())
                    m_robotisop2.SetPoseToHome(); //Don't automatically override the safe pose with the home pose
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
                m_cbatchOpen = 0;
                if (!m_fIsSimulated)
                    m_robotisop2.SetPoseToSafe();
                m_robotstate = RS_Safe;
                }
            }
        }
}
