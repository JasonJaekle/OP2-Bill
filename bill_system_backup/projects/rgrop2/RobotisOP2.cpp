#include "RobotisOP2.h"
#include "MotionManager.h"
#include "MotionModule.h"
#include "utils.h"
#include <libgen.h>
#include <limits.h>
#include <stdint.h>



const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueClosePoseSafe = ToColorValue(255, 192, 0); //Bright orange - Moving to safe pose
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueCloseTorqueOff = ToColorValue(192, 0, 192); //Medium bright magenta - Disabling servo torque
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueCloseRestoreState = ToColorValue(0, 192, 192); //Medium bright aqua - Restoring robot state
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueClosed = ToColorValue(0, 192, 0); //Medium bright green - Shutdown complete
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueOpenStart = ToColorValue(64, 64, 64); //Dark grey - Starting initialization
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueOpenSaveState = ToColorValue(0, 0, 64); //Dark blue - Saving robot state
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueOpenActionInitialize = ToColorValue(64, 0, 64); //Dark magenta - Initializing action motion module
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueOpenMotionInitialize = ToColorValue(0, 255, 255); //Bright aqua - Initializing motion manager
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueOpenMotionEnable = ToColorValue(64, 64, 0); //Dark yellow - Enabling motion manager
const CRobotisOP2::ColorValue CRobotisOP2::c_colorvalueReady = ToColorValue(192, 192, 0); //Medium yellow - Initialization complete, robot ready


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



//Mapping from servo index to servo ID foor all servos we directly control
const CRobotisOP2::ServoID CRobotisOP2::c_mpservoindexservoid[18] = 
{
    Robot::JointData::ID_HEAD_TILT,
    Robot::JointData::ID_HEAD_PAN,
    Robot::JointData::ID_R_SHOULDER_PITCH,
    Robot::JointData::ID_R_SHOULDER_ROLL,
    Robot::JointData::ID_R_ELBOW,
    Robot::JointData::ID_L_SHOULDER_PITCH,
    Robot::JointData::ID_L_SHOULDER_ROLL,
    Robot::JointData::ID_L_ELBOW,
    Robot::JointData::ID_R_HIP_PITCH,
    Robot::JointData::ID_R_HIP_ROLL,
    Robot::JointData::ID_R_KNEE,
    Robot::JointData::ID_R_ANKLE_PITCH,
    Robot::JointData::ID_R_ANKLE_ROLL,
    Robot::JointData::ID_L_HIP_PITCH,
    Robot::JointData::ID_L_HIP_ROLL,
    Robot::JointData::ID_L_KNEE,
    Robot::JointData::ID_L_ANKLE_PITCH,
    Robot::JointData::ID_L_ANKLE_ROLL,
};



//Upper body servos
const CRobotisOP2::ServoID CRobotisOP2::c_rgservoidUpperBody[8] =
{
    Robot::JointData::ID_HEAD_TILT,
    Robot::JointData::ID_HEAD_PAN,
    Robot::JointData::ID_R_SHOULDER_PITCH,
    Robot::JointData::ID_L_SHOULDER_PITCH,
    Robot::JointData::ID_R_SHOULDER_ROLL,
    Robot::JointData::ID_L_SHOULDER_ROLL,
    Robot::JointData::ID_R_ELBOW,
    Robot::JointData::ID_L_ELBOW,
}; 



 //Servo info, indexed by index of servo in c_mpservoindexservoid
 const CRobotisOP2::ServoInfo CRobotisOP2::c_rgservoinfo[_countof(c_mpservoindexservoid)] =
 {
    CRobotisOP2::ServoInfo(1800, 2600), //Robot::JointData::ID_HEAD_TILT
    CRobotisOP2::ServoInfo(1024, 3072), //Robot::JointData::ID_HEAD_PAN
    CRobotisOP2::ServoInfo(   0, 4096), //Robot::JointData::ID_R_SHOULDER_PITCH
    CRobotisOP2::ServoInfo(1500, 3500), //Robot::JointData::ID_R_SHOULDER_ROLL
    CRobotisOP2::ServoInfo(1000, 2800), //Robot::JointData::ID_R_ELBOW
    CRobotisOP2::ServoInfo(   0, 4096), //Robot::JointData::ID_L_SHOULDER_PITCH
    CRobotisOP2::ServoInfo( 600, 2596), //Robot::JointData::ID_L_SHOULDER_ROLL
    CRobotisOP2::ServoInfo(1296, 3092), //Robot::JointData::ID_L_ELBOW
    CRobotisOP2::ServoInfo( 950, 2350), //Robot::JointData::ID_R_HIP_PITCH
    CRobotisOP2::ServoInfo(2010, 2700), //Robot::JointData::ID_R_HIP_ROLL
    CRobotisOP2::ServoInfo(2024, 3510), //Robot::JointData::ID_R_KNEE
    CRobotisOP2::ServoInfo(1250, 2950), //Robot::JointData::ID_R_ANKLE_PITCH
    CRobotisOP2::ServoInfo(1650, 2700), //Robot::JointData::ID_R_ANKLE_ROLL
    CRobotisOP2::ServoInfo(1746, 3146), //Robot::JointData::ID_L_HIP_PITCH
    CRobotisOP2::ServoInfo(1396, 2086), //Robot::JointData::ID_L_HIP_ROLL
    CRobotisOP2::ServoInfo( 586, 2072), //Robot::JointData::ID_L_KNEE
    CRobotisOP2::ServoInfo(1146, 2846), //Robot::JointData::ID_L_ANKLE_PITCH
    CRobotisOP2::ServoInfo(1396, 2446), //Robot::JointData::ID_L_ANKLE_ROLL
 };



//SPV units per second for each servo speed unit
//  The Dynamixel servo speed unit is nominally 0.114 rev/minute
//  and 4096 servo value units = 1 revolution
//  thus each servo speed unit is 0.114 rev/minute * 1 minute / 60 sec * 4096 SVU/rev = 7.7824 SVU/sec
//
static const double c_revperminuteDSSU = 0.114; //Dynamixel servo speed unit
const double CRobotisOP2::c_spvpersecServoSpeedUnit  = c_revperminuteDSSU / 60.0 * 4096.0;
const double CRobotisOP2::c_spvpermsecServoSpeedUnit = c_revperminuteDSSU / 60.0 * 4096.0 / 1000.0;



CRobotisOP2::CRobotisOP2(void)
    :   m_fMotionDataLoaded(false)
    ,   m_ibatchNested(0)
    ,   m_pcm730(NULL)
    ,   m_plinuxcm730(NULL)
    ,   m_plinuxmotiontimer(NULL)
    ,   m_poseCur()
    ,   m_posemode(POSEMODE_Normal)
    ,   m_rgservostate()
    ,   m_robotsavestate()
{ }



CRobotisOP2::~CRobotisOP2()
{
    Close();
}



void CRobotisOP2::BeginBatch(void)
{
    ++m_ibatchNested;
}



void CRobotisOP2::ClearBatch(void)
{
    m_ibatchNested = 0;
    for (ServoState *pss = m_rgservostate, *pssMax = m_rgservostate + _countof(m_rgservostate);
         pss < pssMax;
         ++pss)
        {
        pss->ClearBatch();
        }
}



void CRobotisOP2::Close(void)
{
    if (m_pcm730 != NULL)
        {
        ClearBatch();

        //Set safe pose
        SetLEDColor(LED_Head, c_colorvalueClosePoseSafe);
        if ((m_posemode != POSEMODE_Standing) || m_fStandingWhenClose)
            SetPoseToSafe();
        else
            {
            //For POSEMODE_Standing, temporarily use POSEMODE_Sitting so SetPoseToSafe() will sit down
            PoseMode posemodeSav = m_posemode;


            m_posemode = POSEMODE_Sitting;
            SetPoseToSafe();
            m_posemode = posemodeSav;            
            }
        
        //Disable upper body torque--leave lower body to help ensure robot doesn't fall
        SetLEDColor(LED_Head, c_colorvalueCloseTorqueOff);
        for (const ServoID *pservoid = c_rgservoidUpperBody, *pservoidMax = c_rgservoidUpperBody + _countof(c_rgservoidUpperBody);
             pservoid < pservoidMax;
             ++pservoid)
            {
            SetServoTorqueEnable(*pservoid, false);
            }

        //Restore parameters to what they were when we first opened the connection
        SetLEDColor(LED_Head, c_colorvalueCloseRestoreState);
        for (unsigned int iservo = 0; iservo < _countof(c_mpservoindexservoid); ++iservo)
            {
            int servoid = c_mpservoindexservoid[iservo];
            RobotSaveState::ServoParam *pparam = &m_robotsavestate.rgservoparam[iservo];


            m_pcm730->WriteWord(servoid, Robot::MX28::P_MOVING_SPEED_L, pparam->speed, NULL);
            m_pcm730->WriteByte(servoid, Robot::MX28::P_P_GAIN, pparam->pgain, NULL);
            }

        SetLEDColor(LED_Head, c_colorvalueClosed);
        SetLEDColor(LED_Eyes, ToColorValue(0, 0, 192));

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



CRobotisOP2::ServoPositions CRobotisOP2::ConvertLabanToServoPositions(Laban::Part part, const Laban::Position &position)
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



void CRobotisOP2::EndBatch(void)
{
    if ((m_ibatchNested == 0) || (--m_ibatchNested != 0))
        return;

    if (m_pcm730 == NULL)
        {
        //Not connected, just reset flags
        for (ServoState *pservostate = m_rgservostate, *pservostateMax = m_rgservostate + _countof(m_rgservostate);
                pservostate < pservostateMax;
                ++pservostate)
            {
            if (pservostate->fBatchPositionIsSet)
                {
                pservostate->settingLast.spv = pservostate->settingBatch.spv;
                pservostate->fBatchPositionIsSet = false;
                }
            if (pservostate->fBatchSpeedIsSet)
                {
                pservostate->settingLast.dssu = pservostate->settingBatch.dssu;
                pservostate->fBatchSpeedIsSet = false;
                }
            }
        }
    else
        {
        //Executed batched movements and reset flags
        bool fSendSpeed = false;
        bool fSendTorque = false;


        //Determine whether we need to send speeds and torque enables as well as positions
        for (ServoState *pservostate = m_rgservostate, *pservostateMax = m_rgservostate + _countof(m_rgservostate);
                pservostate < pservostateMax;
                ++pservostate)
            {
            if (pservostate->fBatchSpeedIsSet)
                {
                fSendSpeed = true;
                if (fSendTorque)
                    break;
                }
            if (!pservostate->fTorqueEnabled)
                {
                fSendTorque = true;
                if (fSendSpeed)
                    break;
                }
            }

        //Build parameter array for a sync write
        {
        unsigned int cservo = 0;
        unsigned int cservoTorque = 0;
        ServoState *pservostate = m_rgservostate;
        int rgi[_countof(c_mpservoindexservoid) * (1 + 2 + 2)]; //Maximum of all servos, each with 1 byte ID, 2 byte angle, and 2 byte speed
        int *pi = rgi;
        int rgiTorque[_countof(c_mpservoindexservoid) * (1 + 1)]; //Maximum of all servos, each with 1 byte ID, and 1 byte torque enable
        int *piTorque = rgiTorque;


        for (const int *pservoid = c_mpservoindexservoid, *pservoidMax = c_mpservoindexservoid + _countof(c_mpservoindexservoid);
                pservoid < pservoidMax;
                ++pservoid, ++pservostate)
            {
            if (!pservostate->fBatchPositionIsSet)
                continue;

#ifdef NOTDEF
            if (fSendSpeed)
                printf("%d = %d @ %d\n", *pservoid, pservostate->settingBatch.spv, pservostate->settingBatch.dssu);
            else
                printf("%d = %d\n", *pservoid, pservostate->settingBatch.spv);
#endif//NOTDEF

            //Torque enables
            if (!pservostate->fTorqueEnabled)
                {
                pservostate->fTorqueEnabled = true;

                ++cservoTorque;
                *piTorque++ = *pservoid; //Set servo ID
                *piTorque++ = 1; //Enable torque
                }

            //Positions and speeds
            ++cservo;
            *pi++ = *pservoid; //Set servo ID
            *pi++ = m_pcm730->GetLowByte(pservostate->settingBatch.spv); //Set goal position
            *pi++ = m_pcm730->GetHighByte(pservostate->settingBatch.spv);
            if (fSendSpeed)
                {
                *pi++ = m_pcm730->GetLowByte(pservostate->settingBatch.dssu); //Set movement speed
                *pi++ = m_pcm730->GetHighByte(pservostate->settingBatch.dssu);
                }

            //Clear batch flags
            if (pservostate->fBatchPositionIsSet)
                {
                pservostate->settingLast.spv = pservostate->settingBatch.spv;
                pservostate->fBatchPositionIsSet = false;
                }
            if (pservostate->fBatchSpeedIsSet)
                {
                pservostate->settingLast.dssu = pservostate->settingBatch.dssu;
                pservostate->fBatchSpeedIsSet = false;
                }
            }

        //Send settings to servos using a sychronous write
        if (fSendTorque)
            m_pcm730->SyncWrite(Robot::MX28::P_TORQUE_ENABLE, 2, cservoTorque, rgiTorque);
        m_pcm730->SyncWrite(Robot::MX28::P_GOAL_POSITION_L, fSendSpeed ? 5 : 3, cservo, rgi);
        }

        m_poseCur.posecategory = POSECATEGORY_Other;
        }
}



bool CRobotisOP2::FCheckIfMoving(void)
{
    bool fIsMovingRet = false;


    if (m_pcm730 != NULL)
        {
        for (const int *pservoid = c_mpservoindexservoid, *pservoidMax = c_mpservoindexservoid + _countof(c_mpservoindexservoid); pservoid < pservoidMax; ++pservoid)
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



bool CRobotisOP2::FCheckIfMoving(ServoID servoid)
{
    bool fIsMovingRet = false;


    if (m_pcm730 != NULL)
        {
        int b = 0;


        m_pcm730->ReadByte(servoid, Robot::MX28::P_MOVING, &b, NULL);
        fIsMovingRet = (b != 0);
        }

    return (fIsMovingRet);
}



 void CRobotisOP2::FromColorValue(ColorValue colorvalue, uint8_t *predRet, uint8_t *pgreenRet, uint8_t *pblueRet)
 {
    *predRet   = ((colorvalue      ) & 0x001f) * 255 / 31;
    *pgreenRet = ((colorvalue >>  5) & 0x001f) * 255 / 31;
    *pblueRet  = ((colorvalue >> 10) & 0x001f) * 255 / 31;
 }



bool CRobotisOP2::GetLEDColor(LED led, ColorValue *pcolorvalueRet)
{
    bool fRet = false;


    if (m_pcm730 != NULL)
        {
        int value;


        fRet = (m_pcm730->ReadWord(
                    Robot::CM730::ID_CM,
                    (led == LED_Eyes) ? Robot::CM730::P_LED_EYE_L : Robot::CM730::P_LED_HEAD_L,
                    &value,
                    0)
                == Robot::CM730::SUCCESS);
        *pcolorvalueRet = value;
        }

    return (fRet);
}



CRobotisOP2::PoseMode CRobotisOP2::GetPoseMode(void) const
{
    if (m_posemode != POSEMODE_Standing)
        return (m_posemode);
    else if (m_fStandingWhenClose)
        return (POSEMODE_StandingAlways);
    else
        return (POSEMODE_Standing);
}



int CRobotisOP2::GetServoIndex(ServoID servoid)
{
    for (const ServoID *pservoid = c_mpservoindexservoid, *pservoidMax = c_mpservoindexservoid + _countof(c_mpservoindexservoid); pservoid < pservoidMax; ++pservoid)
        {
        if (*pservoid == servoid)
            return ((int)(pservoid - c_mpservoindexservoid));
        }

    return (-1);
}



CRobotisOP2::SPV CRobotisOP2::GetServoPositionCur(ServoID servoid)
{
    SPV spvRet = -1;


    if (m_pcm730 != NULL)
        m_pcm730->ReadWord(servoid, Robot::MX28::P_PRESENT_POSITION_L, &spvRet, NULL);

    return (spvRet);
}



bool CRobotisOP2::Open(const char *szDevice)
{
    bool fRet = false;


    Close();

    m_plinuxcm730 = new Robot::LinuxCM730(szDevice);
    m_pcm730 = new Robot::CM730(m_plinuxcm730);

    if (!(fRet = m_pcm730->Connect()))
        {
        delete m_pcm730;
        m_pcm730 = NULL;
        delete m_plinuxcm730;
        m_plinuxcm730 = NULL;
        goto LError;
        }

    SetLEDColor(LED_Head, ToColorValue(0, 0, 64));
    SetLEDColor(LED_Eyes, c_colorvalueOpenStart);

    //Verify the servo firmware supports 4096 positions / revolution
    {
    int version;


    if ((m_pcm730->ReadByte(Robot::JointData::ID_HEAD_PAN, Robot::MX28::P_VERSION, &version, 0) != Robot::CM730::SUCCESS)
            || (version == 0))
        {
        fprintf(stderr, "error: Unable to read firmware version from head pan servo (Dynamixel ID %d)\n", Robot::JointData::ID_HEAD_PAN);
        fRet = false;
        goto LError;
        }

    if ((version > 0) && (version < 27))
        {
        fprintf(stderr, "error: MX-28 servo firmware's version %d doesn't support a position resolution of 4096; firmware must be version 27 (0x1B) or higher.\n", version);
        fRet = false;
        goto LError;
        }
    }

    //Save important parameters we're going to change while open so we can restore them when we close
    SetLEDColor(LED_Head, c_colorvalueOpenSaveState);
    for (unsigned int iservo = 0; iservo < _countof(c_mpservoindexservoid); ++iservo)
        {
        int servoid = c_mpservoindexservoid[iservo];
        RobotSaveState::ServoParam *pparam = &m_robotsavestate.rgservoparam[iservo];
        ServoState *pservostate = &m_rgservostate[iservo];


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
        m_pcm730->ReadWord(servoid, Robot::MX28::P_PRESENT_SPEED_L, &pservostate->settingLast.dssu, NULL);
        }

    //Add the Action module to the motion manager
    SetLEDColor(LED_Head, c_colorvalueOpenActionInitialize);
    Robot::MotionManager::GetInstance()->AddModule((Robot::MotionModule*)Robot::Action::GetInstance());

    //Load the motion data file
    if (!m_fMotionDataLoaded)
        {
        static const char *c_szMotionDataFile = "motion_4096.bin";

        int cch;
        char szPathMotionDataFile[PATH_MAX] = {0};


        //Get the directory containing our executable
        cch = readlink("/proc/self/exe", szPathMotionDataFile, sizeof(szPathMotionDataFile) - 2 - strlen(c_szMotionDataFile));
        if (cch >= 0)
            {
            szPathMotionDataFile[cch] = '\0';
            strcpy(szPathMotionDataFile, dirname(szPathMotionDataFile));
            strcat(szPathMotionDataFile, "/");
            }

        //Create path to the motion data file
        strcat(szPathMotionDataFile, c_szMotionDataFile);

        //printf("Loading motion data file \"%s\"\n", szPathMotionDataFile);
        if (!(fRet = Robot::Action::GetInstance()->LoadFile(szPathMotionDataFile)))
            {
            fprintf(stderr, "error: Failed to load motion data file \"%s\"\n", szPathMotionDataFile);
            goto LError;
            }

        m_fMotionDataLoaded = true;
        }

    //Initialize Robotis motion manager and action module
    SetLEDColor(LED_Head, c_colorvalueOpenMotionInitialize);
    if (!(fRet = Robot::MotionManager::GetInstance()->Initialize(m_pcm730)))
        goto LError;

    if (m_plinuxmotiontimer == NULL)
        {
        m_plinuxmotiontimer = new Robot::LinuxMotionTimer(Robot::MotionManager::GetInstance());
        m_plinuxmotiontimer->Start();
        }

    //Enable the action module to control the whole body, but disable the motion manager's
    //control until we use the action module (like in SetPoseToHome().)
    SetLEDColor(LED_Head, c_colorvalueOpenMotionEnable);
    Robot::Action::GetInstance()->m_Joint.SetEnableBody(true, true);
    Robot::MotionManager::GetInstance()->SetEnable(false);
    SetLEDColor(LED_Head, c_colorvalueReady);
    SetLEDColor(LED_Eyes, ToColorValue(0, 48, 128));


LError:
    if (!fRet)
        {
        //puts("Open() failed");
        Close();
        }

    return (fRet);
}



bool CRobotisOP2::SetLEDColor(LED led, ColorValue colorvalue)
{
    bool fRet = false;


    if (m_pcm730 != NULL)
        {
        fRet = (m_pcm730->WriteWord(
                    (led == LED_Eyes) ? Robot::CM730::P_LED_EYE_L : Robot::CM730::P_LED_HEAD_L,
                    colorvalue,
                    0)
                == Robot::CM730::SUCCESS);
        }

    return (fRet);
}



void CRobotisOP2::SetPoseMode(PoseMode posemode)
{
    if (GetPoseMode() != posemode)
        {
        PoseMode posemodeOld = m_posemode; //Note that (m_posemode != GetPoseMode()) for POSEMODE_StandingWhenOpen


        //Set the new pose mode
        m_fStandingWhenClose = (posemode == POSEMODE_StandingAlways);
        m_posemode = (posemode == POSEMODE_StandingAlways) ? POSEMODE_Standing : posemode;

        //If the pose mode has changed the current pose, move to the new pose
        if (m_poseCur.posecategory == POSECATEGORY_Home)
            {
            if ((m_posemode == POSEMODE_Sitting) || (posemodeOld == POSEMODE_Sitting))
                SetPoseToHome();
            }
        else if (m_poseCur.posecategory == POSECATEGORY_Safe)
            {
            if ((m_posemode == POSEMODE_Standing) || (posemodeOld == POSEMODE_Standing))
                SetPoseToSafe();
            }
        }
}



void CRobotisOP2::SetPoseToHome(void)
{
    ClearBatch();
    SetServoTorqueEnable(0, true); //Enable torque on all servos

    if (m_posemode == POSEMODE_Sitting)
        SetPoseToSittingNeutral();
    else
        SetPoseToStandingNeutral();

    m_poseCur.posecategory = POSECATEGORY_Home;
}



void CRobotisOP2::SetPoseToSafe(bool fForce)
{
    ClearBatch();
    SetServoTorqueEnable(0, true); //Enable torque on all servos

    if (fForce)
        {
        m_poseCur.stance = STANCE_Other;
        m_poseCur.posecategory = POSECATEGORY_Other;
        }

    if (m_posemode == POSEMODE_Standing)
        SetPoseToStandingNeutral();
    else
        SetPoseToSittingNeutral();

    m_poseCur.posecategory = POSECATEGORY_Safe;
}



void CRobotisOP2::SetPoseToSittingNeutral(void)
{
    if (m_poseCur.stance != STANCE_Sitting)
        {
        Robot::MotionManager::GetInstance()->SetEnable(true);
        Robot::Action::GetInstance()->Start((m_posemode == POSEMODE_Standing) ? ACTIONPAGE_StandUp : ACTIONPAGE_SitDown);
        WaitForActionToComplete(5000);
        Robot::MotionManager::GetInstance()->SetEnable(false);
        SyncServoStates();

        m_poseCur.stance  = STANCE_Sitting;
        }

    if (m_poseCur.posecategory == POSECATEGORY_Other)
        {
        SetUpperBodyToHome();
        WaitForServosToStop(5000);
        }
}



void CRobotisOP2::SetPoseToStandingNeutral(void)
{
    if (m_poseCur.stance != STANCE_Standing)
        {
        Robot::MotionManager::GetInstance()->SetEnable(true);
        Robot::Action::GetInstance()->Start((m_posemode == POSEMODE_Sitting) ? ACTIONPAGE_SitDown : ACTIONPAGE_StandUp);
        WaitForActionToComplete(5000);
        Robot::MotionManager::GetInstance()->SetEnable(false);
        SyncServoStates();

        m_poseCur.stance = STANCE_Standing;
        }

    if (m_poseCur.posecategory == POSECATEGORY_Other)
        {
        SetUpperBodyToHome();
        WaitForServosToStop(5000);
        }
}



void CRobotisOP2::SetServoCore(ServoID servoid, ServoState *pservostateInOut, SPV spv, DSSU dssu)
{
    if (m_pcm730 == NULL)
        return;

    //Apply/save new servo settings
    if (m_ibatchNested > 0)
        {
        //Batch mode, save the new settings
        pservostateInOut->settingBatch.spv = spv;
        pservostateInOut->settingBatch.dssu = dssu;

        pservostateInOut->fBatchPositionIsSet = true;
        pservostateInOut->fBatchSpeedIsSet = (dssu >= 0) && (dssu != pservostateInOut->settingLast.dssu);
        }
    else
        {
        //printf("servo %d: %d @%d\n", servoid, spv, dssu);
        pservostateInOut->settingLast.spv = spv;

        if (!pservostateInOut->fTorqueEnabled)
            {
            m_pcm730->WriteWord(servoid, Robot::MX28::P_TORQUE_ENABLE, 1, NULL);
            pservostateInOut->fTorqueEnabled = true;
            }

        if ((dssu >= 0) && (dssu != pservostateInOut->settingLast.dssu))
            {
            m_pcm730->WriteWord(servoid, Robot::MX28::P_MOVING_SPEED_L, dssu, NULL);
            pservostateInOut->settingLast.dssu = dssu;
            }

        m_pcm730->WriteWord(servoid, Robot::MX28::P_GOAL_POSITION_L, spv, NULL);

        //Update pose tracking
        m_poseCur.posecategory = POSECATEGORY_Other;
        }
}



void CRobotisOP2::SetServoTorqueEnable(ServoID servoid, bool fEnable)
{
    if (m_pcm730 == NULL)
        return;


    int value = fEnable ? 1 : 0;


    if (servoid < 1)
        {
        ServoState *pservostate = m_rgservostate;


        //Set all servos to the same state
        for (const int *pservoid = c_mpservoindexservoid, *pservoidMax = c_mpservoindexservoid + _countof(c_mpservoindexservoid); pservoid < pservoidMax; ++pservoid)
            {
            m_pcm730->WriteByte(*pservoid, Robot::MX28::P_TORQUE_ENABLE, value, NULL);
            pservostate->fTorqueEnabled = fEnable;

            //If reenabling torque, update the servos's last position since it may have moved without torque
            if (fEnable)
                pservostate->settingLast.spv = GetServoPositionCur(*pservoid);

            ++pservostate;
            }
        }
    else
        {
        int iservo = GetServoIndex(servoid);


        if ((iservo >= 0) && (iservo < (int)_countof(c_mpservoindexservoid)))
            {
            ServoState *pservostate = &m_rgservostate[iservo];


            m_pcm730->WriteByte(servoid, Robot::MX28::P_TORQUE_ENABLE, value, NULL);
            pservostate->fTorqueEnabled = fEnable;

            //If reenabling torque, update the servos's last position since it may have moved without torque
            if (fEnable)
                pservostate->settingLast.spv = GetServoPositionCur(servoid);
            }
        }
    
}



void CRobotisOP2::SetServoPosDur(ServoID servoid, SPV spv, int msDuration)
{
    if (m_pcm730 == NULL)
        return;


    int iservo = GetServoIndex(servoid);


    //Set moving speed if a move duration was specified
    if (iservo < 0)
        {
        m_pcm730->WriteWord(servoid, Robot::MX28::P_GOAL_POSITION_L, spv, NULL);

        //Update pose tracking
        m_poseCur.posecategory = POSECATEGORY_Other;
        }
    else
        {
        ServoState &servostate = m_rgservostate[iservo];
        const ServoInfo &servoinfo = c_rgservoinfo[iservo];


        //Apply servo position limits
        if (spv < servoinfo.spvMin)
            spv = servoinfo.spvMin;
        else if (spv >= servoinfo.spvMax)
            spv = servoinfo.spvMax - 1;

        //Ignore if servo is already at that position (with torque enabled)
        if (!servostate.fTorqueEnabled || (spv != servostate.settingLast.spv))
            {
            DSSU dssu = -1; //Default to current servo's speed


            //If we have a duration, calculate the speed need; otherwise speed is maximum (set by value 0)
            if (msDuration == 0)
                dssu = 0;
            else if (msDuration > 0)
                {
                int dSPV;
                long long dssuT;
                int spvCur = GetServoPositionCur(servoid);


                //Calculate speed based on actual current position in case the servo is in motion
                dSPV = abs(spv - spvCur);
                dssuT = (long long)((double)dSPV / msDuration / c_spvpermsecServoSpeedUnit);


                if (dssuT < 1)
                    dssuT = 1;
                else if (dssuT >= c_dssuMax)
                    dssuT = c_dssuMax - 1;
                dssu = (DSSU)dssuT;

#ifdef NOTDEF
                if (servoid == Robot::JointData::ID_R_SHOULDER_PITCH)
                    printf("delta = %d, ms = %d, speed %lld\n", dSPV, msDuration, ssu);
#endif//NOTDEF
                }

            //Apply/save new servo settings
            SetServoCore(servoid, &servostate, spv, dssu);
            }
        }
}



void CRobotisOP2::SetServoPosSpeed(ServoID servoid, SPV spv, SPVPS spvps)
{
    if (m_pcm730 == NULL)
        return;


    int iservo = GetServoIndex(servoid);


    //Set moving speed if a move duration was specified
    if (iservo < 0)
        {
        m_pcm730->WriteWord(servoid, Robot::MX28::P_GOAL_POSITION_L, spv, NULL);

        //Update pose tracking
        m_poseCur.posecategory = POSECATEGORY_Other;
        }
    else
        {
        ServoState &servostate = m_rgservostate[iservo];
        const ServoInfo &servoinfo = c_rgservoinfo[iservo];


        //Apply servo position limits
        if (spv < servoinfo.spvMin)
            spv = servoinfo.spvMin;
        else if (spv >= servoinfo.spvMax)
            spv = servoinfo.spvMax - 1;

        //Ignore if servo is already at that position
        if (!servostate.fTorqueEnabled || (spv != servostate.settingLast.spv))
            {
            DSSU dssu = -1; //Default to current servo's speed


            //If an SPV speed is given, calculate the SSU speed; otherwise speed is maximum (set by value 0)
            if (spvps == 0)
                dssu = 0;
            else if (spvps > 0)
                {
                long long dssuT = (long long)((double)spvps / c_spvpersecServoSpeedUnit);


                if (dssuT < 1)
                    dssuT = 1;
                else if (dssuT >= c_dssuMax)
                    dssuT = c_dssuMax - 1;
                dssu = (DSSU)dssuT;
                }

            //Apply/save new servo settings
            SetServoCore(servoid, &servostate, spv, dssu);
            }
        }
}



void CRobotisOP2::SetUpperBodyToHome(void)
{
    static const SPVPS c_spvps1 = 1200; //Speed at which move servos (Servo Position Value units per second)
    static const SPVPS c_spvps2 = 500; //Speed at which move servos (Servo Position Value units per second)

    static const SPV c_spvRShoulderRollAway = 1800; //Right shoulder roll to move elbows away from body

    Laban::Position position(Laban::PLACE, Laban::LOW);
    CRobotisOP2::ServoPositions servopositionsL = ConvertLabanToServoPositions(Laban::WRIST_LEFT, position);
    CRobotisOP2::ServoPositions servopositionsR = ConvertLabanToServoPositions(Laban::WRIST_RIGHT, position);


    //puts("Moving arms and head to home pose");

    //Set head to straight ahead
    SetServoPosSpeed(Robot::JointData::ID_HEAD_TILT, 2400, c_spvps2);
    SetServoPosSpeed(Robot::JointData::ID_HEAD_PAN,  2048, c_spvps2);

    //Set arms to relaxed position
    //  To ensure we clear the legs, first we straighten the elbows and move the upper arms away from the body if the upper arm isn't near the final position, ...
    SetServoPosSpeed(Robot::JointData::ID_R_ELBOW, servopositionsR.spvElbow, c_spvps1);
    SetServoPosSpeed(Robot::JointData::ID_L_ELBOW, servopositionsL.spvElbow, c_spvps1);

    if ((abs(GetServoPositionCur(Robot::JointData::ID_R_SHOULDER_PITCH) - servopositionsR.spvShoulderPitch) > 50)
            || (abs(GetServoPositionCur(Robot::JointData::ID_L_SHOULDER_PITCH) - servopositionsL.spvShoulderPitch) > 50))
        {
        if ((abs(GetServoPositionCur(Robot::JointData::ID_R_SHOULDER_PITCH) - c_spvRShoulderRollAway) > 50)
                || (abs(GetServoPositionCur(Robot::JointData::ID_L_SHOULDER_PITCH) - c_spvRShoulderRollAway) > 50))
            {
            SetServoPosSpeed(Robot::JointData::ID_R_SHOULDER_ROLL, c_spvRShoulderRollAway, c_spvps1);
            SetServoPosSpeed(Robot::JointData::ID_L_SHOULDER_ROLL, Robot::MX28::GetMirrorValue(c_spvRShoulderRollAway), c_spvps1);
            WaitForServoToStop(Robot::JointData::ID_R_SHOULDER_ROLL, 2000);
            WaitForServoToStop(Robot::JointData::ID_L_SHOULDER_ROLL, 2000);
            }

        //..then rotate the upper arms down, ...
        SetServoPosSpeed(Robot::JointData::ID_R_SHOULDER_PITCH, servopositionsR.spvShoulderPitch, c_spvps1);
        SetServoPosSpeed(Robot::JointData::ID_L_SHOULDER_PITCH, servopositionsL.spvShoulderPitch, c_spvps1);
        WaitForServosToStop(2000);
        }

    //... and finally bring the arms in
    SetServoPosSpeed(Robot::JointData::ID_R_SHOULDER_ROLL, servopositionsR.spvShoulderRoll, c_spvps2);
    SetServoPosSpeed(Robot::JointData::ID_L_SHOULDER_ROLL, servopositionsL.spvShoulderRoll, c_spvps2);
}



void CRobotisOP2::StopServos(void)
{
    for (const int *pservoid = c_mpservoindexservoid, *pservoidMax = c_mpservoindexservoid + _countof(c_mpservoindexservoid); pservoid < pservoidMax; ++pservoid)
        SetServoPosDur(*pservoid, GetServoPositionCur(*pservoid), 100);
}



 CRobotisOP2::ColorValue CRobotisOP2::ToColorValue(uint8_t red, uint8_t green, uint8_t blue)
 {
    return ((((ColorValue)blue * 31 / 255) << 10) | (((ColorValue)green * 31 / 255) << 5) | ((ColorValue)red * 31 / 255));
 }



bool CRobotisOP2::WaitForActionToComplete(int msTimeout)
{
    int msPassed = 0;
    static const int c_msCheckPeriod = 250; //How long to wait before checking again (milliseconds)


    //Wait for any Action module motion to complete
    while (Robot::Action::GetInstance()->IsRunning())
        {
        if (msPassed >= msTimeout)
            return (false);

        usleep(c_msCheckPeriod * 1000);
        msPassed += 250;
        }

    return (true);
}



void CRobotisOP2::SyncServoStates(void)
{
    const ServoID *pservoid = c_mpservoindexservoid;


    for (ServoState *pservostate = m_rgservostate, *pservostateMax = m_rgservostate + _countof(m_rgservostate);
         pservostate < pservostateMax;
         ++pservoid, ++pservostate)
        {
        pservostate->fTorqueEnabled = false;
        pservostate->settingLast.dssu = 0;
        SetServoPosDur(*pservoid, GetServoPositionCur(*pservoid), 100);
        }
}



bool CRobotisOP2::WaitForServoToStop(ServoID servoid, int msTimeout)
{
    int msPassed = 0;
    static const int c_msCheckPeriod = 250; //How long to wait before checking again (milliseconds)


    //Wait for any Action module motion to complete
    while (Robot::Action::GetInstance()->IsRunning())
        {
        if (msPassed >= msTimeout)
            return (false);

        usleep(c_msCheckPeriod * 1000);
        msPassed += 250;
        }
        
    while (FCheckIfMoving(servoid))
        {
        if (msPassed >= msTimeout)
            return (false);

        usleep(c_msCheckPeriod * 1000);
        msPassed += 250;
        }

    return (true);
}



bool CRobotisOP2::WaitForServosToStop(int msTimeout)
{
    int msPassed = 0;
    static const int c_msCheckPeriod = 250; //How long to wait before checking again (milliseconds)


    //Wait for any Action module motion to complete
    while (Robot::Action::GetInstance()->IsRunning())
        {
        if (msPassed >= msTimeout)
            return (false);

        usleep(c_msCheckPeriod * 1000);
        msPassed += 250;
        }
        
    while (FCheckIfMoving())
        {
        if (msPassed >= msTimeout)
            return (false);

        usleep(c_msCheckPeriod * 1000);
        msPassed += 250;
        }

    return (true);
}







CRobotisOP2::ServoState::ServoState(void)
    :   fBatchPositionIsSet(false)
    ,   fBatchSpeedIsSet(false)
    ,   fTorqueEnabled(false)
    ,   settingBatch()
    ,   settingLast()
{}



void CRobotisOP2::ServoState::ClearBatch(void)
{
    fBatchPositionIsSet = false;
    fBatchSpeedIsSet = false;
}
