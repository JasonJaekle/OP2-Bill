#pragma once
#include "Laban.h"
#include "LinuxDARwIn.h"
#include "utils.h"



class CRobotisOP2
{
public:
    typedef int SPV; //Servo position value (0 - 4095 for 0 - 360 degrees)
    typedef int SPVPS; //Servo speed units (SPV per second)
    typedef int ServoID; //Darwin-OP2 servo ID's from Robot::JointData::ID*
 
 
    enum Pose
    {
        POSE_Other, //Non-standard pose
        POSE_Standing, //Standing pose, but arms unknown
        POSE_Home, //Home pose
        POSE_Safe, //Safe pose
    }; //enum Pose
 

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
    static const SPV c_spvMax = 4096; //Last SPV value plus 1
    

public:
    static ServoPositions ConvertLabanToServoPositions(Laban::Part part, const Laban::Position &position);


public:
    CRobotisOP2(void);
    ~CRobotisOP2();


    void BeginBatch(void);
    void ClearBatch(void);
    void Close(void);
    void EndBatch(void);
    bool FCheckIfMoving(void);
    bool FCheckIfMoving(ServoID servoid);
    bool FIsBatching(void) const { return (m_ibatchNested > 0); }
    bool FIsOpen(void) { return (m_pcm730 != NULL); }
    Robot::CM730 *GetCM730(void) { return (m_pcm730); }
    SPV GetServoPositionCur(ServoID servoid);
    bool Open(const char *szDevice);
    Pose GetPose(void) { return (m_poseCur); }
    void SetServoPosDur(ServoID servoid, SPV spv, int msDuration = 0);
    void SetServoPosSpeed(ServoID servoid, SPV spv, SPVPS spvps);
    void SetServoTorqueEnable(ServoID servoid, bool fEnable);
    void SetPoseToHome(void);
    void SetPoseToSafe(void);
    void StopServos(void);
    bool WaitForServoToStop(ServoID servoid, int msTimeout = 500);
    bool WaitForServosToStop(int msTimeout = 500);


protected:
    //Action pages in the standard Robotis demo motion data file
    //Note that these values are not valid for any other motion data file.
    enum ActionPage
    {
        ACTIONPAGE_StandUp = 1, //Standing pose
        ACTIONPAGE_Bow = 4, //Greeting bow
        ACTIONPAGE_RightKick = 12, //Right leg kick (for soccer mode)
        ACTIONPAGE_LeftKick = 13, //Left leg kick (for soccer mode)
        ACTIONPAGE_SitDown = 15, //Squatting pose
        ACTIONPAGE_YesGo = 23, //"Yes, go" gesture
        ACTIONPAGE_Wow = 24, //"Wow" gesture
        ACTIONPAGE_Ooops = 27, //"Oops" gesture
        ACTIONPAGE_ByeBye = 38,  //"Bye, bye" gesture
        ACTIONPAGE_Introduction = 41, //Introducing itself gesture
        ACTIONPAGE_Clap = 54, //Clapping gesture
    }; //enum ActionPage


    typedef int DSSU; //Dynamixel servo speed unit (0.114 revolutions per minute)


   struct ServoInfo
    {
        SPV spvMax; //Maximum servo position
        SPV spvMin; //Minimum servo position

        ServoInfo(SPV spvMinIn, SPV spvMaxIn)
            :   spvMax(spvMaxIn)
            ,   spvMin(spvMinIn)
        { }
    }; //struct ServoInfo


    struct ServoState
    {
        struct Param
        {
            DSSU speed; //Speed to move towards goal (Dynamixel servo speed units)
            int pgain; //PID proportional gain


            Param(void)
                :   speed(0)
                ,   pgain(0)
            { }
        }; //struct Param


        struct Setting
        {
            SPV spv; //Servo angle in 0 - 4096 units
            DSSU dssu; //Servo movement speed (Dynamixel servo speed units)

            Setting(void)
                :   spv(0)
                ,   dssu(0)
            { }
        }; //struct Setting


        bool fBatchPositionIsSet; //If true, settingBatch.spv has been set
        bool fBatchSpeedIsSet; //If true, settingBatch.speed has been set
        bool fTorqueEnabled; //If true, the servo is holding position; if false, the servo is free to be moved
        Param paramSav; //Servo parameters saved when we connected to the CM-730 so we can restore them on close
        Setting settingBatch; //Pending servo settings when batching is enabled
        Setting settingLast; //Last settings sent to servo


        ServoState(void);
        void ClearBatch(void);
    }; //struct ServoState


protected:
    static const ServoPositions c_mpdirectionservopositionsHigh[(int)Laban::DIRECTION_MAX];
    static const ServoPositions c_mpdirectionservopositionsLow[(int)Laban::DIRECTION_MAX];
    static const ServoPositions c_mpdirectionservopositionsMiddle[(int)Laban::DIRECTION_MAX];
    static const ServoID c_mpservoindexservoid[8]; //Mapping from servo index to servo ID foor all servos we directly control
    static const ServoInfo c_rgservoinfo[_countof(c_mpservoindexservoid)]; //Servo info, indexed by index of servo in c_rgservoidAll
    static const double c_spvpersecServoSpeedUnit; //SPV units per second for each servo speed unit
    static const double c_spvpermsecServoSpeedUnit; //SPV units per millisecond for each servo speed unit


protected:
    int GetServoIndex(ServoID servoid);
    void SetServoCore(ServoID servoid, ServoState *pservostateInOut, SPV spv, DSSU dssu);
    bool FIsActionRunning(void);
    void SetUpperBodyToHome(void);
    void SyncServoStates(void);
    bool WaitForActionToComplete(int msTimeout = 5000);


protected:
    bool m_fMotionDataLoaded; //If true, the motion data file for the Action motion module has been loaded
    unsigned int m_ibatchNested; //Count of nested levels of calls to BeginBatch() without matching calls to EndBatch()
    Robot::CM730 *m_pcm730; //If non-NULL, Robot controller interface object
    Robot::LinuxCM730 *m_plinuxcm730; //CM730 hardware abstraction layer for Linux
    Robot::LinuxMotionTimer *m_plinuxmotiontimer; //Timer for Robotis motion manager
    Pose m_poseCur; //Current pose
    ServoState m_rgservostate[_countof(c_mpservoindexservoid)]; //Information for each servo
}; //class CRobotisOP2
