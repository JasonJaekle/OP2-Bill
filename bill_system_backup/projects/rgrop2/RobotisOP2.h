#pragma once
#include "Laban.h"
#include "LinuxDARwIn.h"
#include "utils.h"
#include <stdint.h>



class CRobotisOP2
{
public:
    typedef int SPV; //Servo position value (0 - 4095 for 0 - 360 degrees)
    typedef int SPVPS; //Servo speed units (SPV per second)
    typedef int ServoID; //Darwin-OP2 servo ID's from Robot::JointData::ID*
    typedef uint16_t ColorValue; //Compressed color specified (used in Get/SetLEDColor(), To/FromColorValue())

 
    enum LED
    {
        LED_Eyes, //Eye LEDs
        LED_Head, //Forehead LED
    }; //enum LED


    enum PoseMode
    {
        POSEMODE_Normal, //Home pose is standing, safe post is squatting
        POSEMODE_Sitting, //Both home and safe pose is squatting
        POSEMODE_Standing, //Both home and safe pose is standing when active, sitting when closed
        POSEMODE_StandingAlways, //Both home and safe pose is standing
    }; //enum PoseMode
 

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
    static void FromColorValue(ColorValue colorvalue, uint8_t *predRet, uint8_t *pgreenRet, uint8_t *pblueRet);
    static ColorValue ToColorValue(uint8_t red, uint8_t green, uint8_t blue);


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
    bool FPoseIsHome(void) { return (m_poseCur.posecategory == POSECATEGORY_Home); }
    bool FPoseIsSafe(void) { return (m_poseCur.posecategory == POSECATEGORY_Safe); }
    Robot::CM730 *GetCM730(void) { return (m_pcm730); }
    PoseMode GetPoseMode(void) const;
    bool GetLEDColor(LED led, ColorValue *pcolorvalueRet);
    SPV GetServoPositionCur(ServoID servoid);
    bool Open(const char *szDevice);
    bool SetLEDColor(LED led, ColorValue colorvalue);
    void SetPoseMode(PoseMode posemode);
    void SetServoPosDur(ServoID servoid, SPV spv, int msDuration = 0);
    void SetServoPosSpeed(ServoID servoid, SPV spv, SPVPS spvps);
    void SetServoTorqueEnable(ServoID servoid, bool fEnable);
    void SetPoseToHome(void);
    void SetPoseToSafe(bool fForce = false);
    void SetPoseToSittingNeutral(void);
    void SetPoseToStandingNeutral(void);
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


    enum PoseCategory
    {
        POSECATEGORY_Other, //Unknown pose category
        POSECATEGORY_Safe, //Safe pose
        POSECATEGORY_Home, //Home pose
    }; //enum PoseCategory


    enum Stance
    {
        STANCE_Other, //Unknown stance
        STANCE_Standing, //Standing up
        STANCE_Sitting, //Sitting down
    }; //enum Stance



    struct Pose
    {
        PoseCategory posecategory; //Current pose cateory
        Stance stance; //The current stance

        Pose(void)
            :   posecategory(POSECATEGORY_Other)
            ,   stance(STANCE_Other)
        { }
    }; //enum Pose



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
        Setting settingBatch; //Pending servo settings when batching is enabled
        Setting settingLast; //Last settings sent to servo


        ServoState(void);
        void ClearBatch(void);
    }; //struct ServoState


protected:
    static const ColorValue c_colorvalueClosePoseSafe;
    static const ColorValue c_colorvalueCloseTorqueOff;
    static const ColorValue c_colorvalueCloseRestoreState;
    static const ColorValue c_colorvalueClosed;

    static const ColorValue c_colorvalueOpenStart; //Dark grey - Starting initialization
    static const ColorValue c_colorvalueOpenSaveState; //Dark blue - Saving robot state
    static const ColorValue c_colorvalueOpenActionInitialize; //Dark magenta - Initializing action motion module
    static const ColorValue c_colorvalueOpenMotionInitialize; //Bright aqua - Initializing motion manager
    static const ColorValue c_colorvalueOpenMotionEnable; //Dark yellow - Enabling motion manager
    static const ColorValue c_colorvalueReady; //Medium yellow - Initialization complete, robot ready
    static const DSSU c_dssuMax = 1024; //Last DSSU value plus 1
    static const ServoPositions c_mpdirectionservopositionsHigh[(int)Laban::DIRECTION_MAX];
    static const ServoPositions c_mpdirectionservopositionsLow[(int)Laban::DIRECTION_MAX];
    static const ServoPositions c_mpdirectionservopositionsMiddle[(int)Laban::DIRECTION_MAX];
    static const ServoID c_mpservoindexservoid[18]; //Mapping from servo index to servo ID foor all servos we directly control
    static const ServoID c_rgservoidUpperBody[8]; //Upper body servos
    static const ServoInfo c_rgservoinfo[_countof(c_mpservoindexservoid)]; //Servo info, indexed by index of servo in c_mpservoindexservoid
    static const double c_spvpersecServoSpeedUnit; //SPV units per second for each servo speed unit
    static const double c_spvpermsecServoSpeedUnit; //SPV units per millisecond for each servo speed unit


protected:
    //Saved robot state, used to restore the robot to the state on Close()
    struct RobotSaveState
    {
        struct ServoParam
        {
            DSSU speed; //Speed to move towards goal (Dynamixel servo speed units)
            int pgain; //PID proportional gain


            ServoParam(void)
                :   speed(0)
                ,   pgain(0)
            { }
        }; //struct ServoParam

        ServoParam rgservoparam[_countof(c_mpservoindexservoid)]; //Servo parameters saved when we connected to the CM-730 so we can restore them on close
    }; //struct RobotSaveState


protected:
    int GetServoIndex(ServoID servoid);
    void SetServoCore(ServoID servoid, ServoState *pservostateInOut, SPV spv, DSSU dssu);
    bool FIsActionRunning(void);
    void SetUpperBodyToHome(void);
    void SyncServoStates(void);
    bool WaitForActionToComplete(int msTimeout = 5000);


protected:
    bool m_fStandingWhenClose; //If true, Close() will leaving the robot standing
    bool m_fMotionDataLoaded; //If true, the motion data file for the Action motion module has been loaded
    unsigned int m_ibatchNested; //Count of nested levels of calls to BeginBatch() without matching calls to EndBatch()
    Robot::CM730 *m_pcm730; //If non-NULL, Robot controller interface object
    Robot::LinuxCM730 *m_plinuxcm730; //CM730 hardware abstraction layer for Linux
    Robot::LinuxMotionTimer *m_plinuxmotiontimer; //Timer for Robotis motion manager
    Pose m_poseCur; //Current pose
    PoseMode m_posemode; //Specifies the form of the home and safe poses
    ServoState m_rgservostate[_countof(c_mpservoindexservoid)]; //Information for each servo
    RobotSaveState m_robotsavestate; //Saved robot state to restore on close
}; //class CRobotisOP2
