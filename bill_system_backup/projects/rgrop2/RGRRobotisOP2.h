#pragma once
#include "RobotisOP2.h"
#include "RemoteGestureRobotProtocol.h"
#include "Server.h"
#include <queue>
#include <vector>



//----------------------------------------------------------------------------
// Class CRGRRobotisOP2
//
// This class implements the Remote Gesture Robot Protocol for the Robotis
// DARwin-OP2 robot.  The actual TCP/IP server is implemented outside this
// class.
//----------------------------------------------------------------------------
class CRGRRobotisOP2
{
public:
    CRGRRobotisOP2(void);
    ~CRGRRobotisOP2();


    void Close(void);
    bool FIsOpen(void) { return (m_robotisop2.FIsOpen() || m_fIsSimulated); }
    bool Open(const char *szDeviceCM730);
    bool OpenSimulated(void);
    void ProcessMessage(RemoteGestureRobotProtocol::MessageHeader *pmessageheader, CServer *pserver);
    void SetPoseMode(CRobotisOP2::PoseMode posemode);
    void SetPoseToHome(void);
    void SetPoseToSafe(void);
    void SetTimeouts(unsigned long msHomePoseTimeout, unsigned long msSafePoseTimeout);
    void Update(bool *pfActivityTimedout);


protected:
    typedef float Degrees; //Angle value (degrees)
    typedef unsigned long long MSWC; //Wall clock timestamp (milliseconds)


    //Per-joint info
    struct JointInfo
    {
        int dspvOffset; //Offset to scaled angle to map to OP2 servo range
        float scaleSPV; //Scaling from Laban Protocol angle to OP2 servo range
        CRobotisOP2::ServoID servoid; //Corresponding OP2 servo ID
        CRobotisOP2::SPV spvMin; //Minimum servo value
        CRobotisOP2::SPV spvMax; //Maximum servo value


        JointInfo(CRobotisOP2::ServoID servoidIn, float scaleIn, Degrees ddegreesOffsetIn, CRobotisOP2::SPV spvMinIn, CRobotisOP2::SPV spvMaxIn)
            :   dspvOffset((int)(ddegreesOffsetIn * (float)CRobotisOP2::c_spvMax / 360.0f))
            ,   scaleSPV(scaleIn)
            ,   servoid(servoidIn)
            ,   spvMin(spvMinIn)
            ,   spvMax(spvMaxIn)
        { }
    }; //struct JointInfo



    //Overall robot state
    enum RobotState
    {
        RS_Active, //We've recently received commands
        RS_Homed, //Robot is in the home pose
        RS_Safe, //Robot is in the safe pose
        RS_Stopped, //We received a CMD_STOP--all servos have stopped moving and activity timers are disabled
    }; //enum RobotState


    typedef std::vector<uint8_t> VecB; //Vector of bytes
    typedef std::queue<VecB> QueueVecB; //Queue of vector of bytes


    //Timestamped message handling state
    struct TimestampedMessageState
    {
        MSWC mswcStart; //Starting wall clock time in milliseconds for 0 message timestamp
        QueueVecB queuevecb; //Queue of pending timestamped messages

        TimestampedMessageState(void)
            :   mswcStart(0)
            ,   queuevecb()
        { }

        void Clear(void)
        {
            while (!queuevecb.empty())
                queuevecb.pop();
        }
    }; //struct TimestampedMessageState


protected:
    static const MSWC c_dmswcMax = ((((MSWC)~0) >> 1) + 1); //MSWC is unsigned and deltas equal to or larger than this are most likely negative values
    static const JointInfo c_mpjointjointinfo[20]; //Mapping from RemoteGestureRobotProtocol::Joint to per-joint info


protected:
    static MSWC GetWallClockMS(void);


protected:
    void ExecuteMessage(RemoteGestureRobotProtocol::MessageType messagetype, RemoteGestureRobotProtocol::MessageHeader *pmessageheader);
    void ResetActivityTimer(MSWC dmswcActivity = 0);


protected:
    unsigned int m_cbatchOpen; //Number of open batch levels
    MSWC m_dmswcHomePoseTimeout; //How long since last activity before setting robot to home pose
    MSWC m_dmswcSafePoseTimeout; //How long since last activity before setting robot to safe pose
    bool m_fIsSimulated; //If true, commands are processed but not passed to the hardware
    MSWC m_mswcLastActivity; //Wall clock timestamp of last activity
    CRobotisOP2 m_robotisop2; //Robot handler
    RobotState m_robotstate; //Robot overall state
    TimestampedMessageState m_tms; //Timestamped message handling state
}; //class CRGRRobotisOP2