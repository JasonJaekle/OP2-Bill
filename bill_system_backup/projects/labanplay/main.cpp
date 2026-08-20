#include "InputFile.h"
#include "Laban.h"
#include "LinuxDARwIn.h"
#include "RobotisOP2.h"
#include "utils.h"
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <algorithm>
#include <string>
#include <vector>



using namespace Robot;


typedef int MSecs; //Milliseconds
typedef CRobotisOP2::SPV SPV;


struct ArmServoPositions
{
    SPV spvShoulderPitch;
    SPV spvShoulderRoll;
    SPV spvElbow;

    ArmServoPositions(void)
        :   spvShoulderPitch(0)
        ,   spvShoulderRoll(0)
        ,   spvElbow(0)
    { }
    ArmServoPositions(SPV spvShoulderPitchIn, SPV spvShoulderRollIn, SPV spvElbowIn)
        :   spvShoulderPitch(spvShoulderPitchIn)
        ,   spvShoulderRoll(spvShoulderRollIn)
        ,   spvElbow(spvElbowIn)
    { }
};



struct ServoPositions
{
    ArmServoPositions aspLeft;
    ArmServoPositions aspRight;


    ServoPositions(void)
        :   aspLeft()
        ,   aspRight()
    { }
    ServoPositions(
            SPV spvShoulderPitchLeft,
            SPV spvShoulderRollLeft,
            SPV spvElbowLeft,
            SPV spvShoulderPitchRight,
            SPV spvShoulderRollRight,
            SPV spvElbowRight)
        :   aspLeft(spvShoulderPitchLeft, spvShoulderRollLeft, spvElbowLeft)
        ,   aspRight(spvShoulderPitchRight, spvShoulderRollRight, spvElbowRight)
    { }
};


struct JointFrame
{
    MSecs msecsDuration;
    ServoPositions servopositions;

    JointFrame(void)
        :   msecsDuration(0)
        ,   servopositions()
    { }
    JointFrame(
            MSecs msecsDurationIn,
            SPV spvShoulderPitchLeft,
            SPV spvShoulderRollLeft,
            SPV spvElbowLeft,
            SPV spvShoulderPitchRight,
            SPV spvShoulderRollRight,
            SPV spvElbowRight)
        :   msecsDuration(msecsDurationIn)
        ,   servopositions(spvShoulderPitchLeft, spvShoulderRollLeft, spvElbowLeft, spvShoulderPitchRight, spvShoulderRollRight, spvElbowRight)
    { }
};



static const JointFrame c_rgjointframeScript[] =
{
    JointFrame(1000, 1996, 2546, 2966, 2100, 1550, 1130), //Relaxed position
    JointFrame(1000, 1996, 2546, 2966, 4000, 1550, 1130), //Right arm up
    JointFrame(750, 1996, 2546, 2966, 4000, 1750, 1130), //Right arm wave out
    JointFrame(750, 1996, 2546, 2966, 4000, 1550, 1130), //Right arm wave in
    JointFrame(750, 1996, 2546, 2966, 4000, 1750, 1130), //Right arm wave out
    JointFrame(750, 1996, 2546, 2966, 4000, 1550, 1130), //Right arm wave in
    JointFrame(1000, 1996, 2546, 2966, 2100, 1550, 1130), //Relaxed position
};



struct PartFrame
{
    int msDuration; //How long for movement to reach target position
    Laban::Position position; //Target position

    PartFrame(void)
        :   msDuration(-1)
        ,   position()
    { }
};


struct CmdFrame
{
    int ms; //Time when this frame starts (milliseconds)
    PartFrame rgpartframe[(int)Laban::PART_MAX];
};


typedef std::vector<CmdFrame> CmdScript;



struct Cmd
{
    struct PartPosition
    {
        Laban::Part part;
        Laban::Position position;

        PartPosition(void)
            :   part(Laban::ELBOW_LEFT)
            ,   position()
        { }
        PartPosition(Laban::Part partIn, Laban::Direction direction, Laban::Level level)
            :   part(partIn)
            ,   position(direction, level)
        { }
        PartPosition(Laban::Part partIn, Laban::Position positionIn)
            :   part(partIn)
            ,   position(positionIn)
        { }

        static bool PartIDIsLessThan(const PartPosition &pp1, const PartPosition &pp2)
        {
            return (pp1.part < pp2.part);
        }
    };
    typedef std::vector<PartPosition> VecPartPosition;


    int ms; //Time when to execute this command
    VecPartPosition vecpartposition; //Parts and where to position them

    Cmd(int msIn = 0)
        :   ms(msIn)
        ,   vecpartposition()
    { }
}; //struct Cmd


typedef std::vector<Cmd> VecCmd;


struct PartEntry
{
    int ms;
    Cmd::PartPosition partposition;

    PartEntry(int msIn, Laban::Part part, Laban::Position position)
        :   ms(msIn)
        ,   partposition(part, position)
    { }

    static bool IsLessThan(const PartEntry &pe1, const PartEntry &pe2)
    {
        return (pe1.ms < pe2.ms);
    }
};

typedef std::vector<PartEntry> VecPartEntry;





bool v_fExit = false;
CRobotisOP2 v_robotisop2;





VecCmd GenerateCommandList(const CmdScript &cmdscript)
{
    VecCmd veccmdRet;
    VecPartEntry vecpartentry;


    //Build list of individual part movements
    for (CmdScript::const_iterator it = cmdscript.begin(), itEnd = cmdscript.end(); it != itEnd; ++it)
        {
        const CmdFrame &cmdframe = *it;


        for (int ipart = 0; ipart < (int)Laban::PART_MAX; ++ipart)
            {
            const PartFrame &partframe = cmdframe.rgpartframe[ipart];


            if (partframe.msDuration >= 0)
                vecpartentry.push_back(PartEntry(cmdframe.ms + partframe.msDuration, (Laban::Part)ipart, partframe.position));
            }
        }


    //Build command list by merging entries with the same end times
    if (!vecpartentry.empty())
        {
        VecPartEntry::const_iterator it, itEnd;


        //Sort by part movements by increasing end times
        std::sort(vecpartentry.begin(), vecpartentry.end(), PartEntry::IsLessThan);

        //Marge entries with the same end times into a single command frame
        it = vecpartentry.begin();
        itEnd = vecpartentry.end();
        veccmdRet.push_back(Cmd(it->ms));
        veccmdRet.back().vecpartposition.push_back(it->partposition);
        ++it;
        for (; it != itEnd; ++it)
            {
            if (it->ms == veccmdRet.back().ms)
                veccmdRet.back().vecpartposition.push_back(it->partposition);
            else
                {
                //Different end time--sort previous Cmd entry's part positions
                if (veccmdRet.back().vecpartposition.size() > 1)
                    std::sort(veccmdRet.back().vecpartposition.begin(), veccmdRet.back().vecpartposition.end(), Cmd::PartPosition::PartIDIsLessThan);

                //Create new Cmd entry for new end time
                veccmdRet.push_back(Cmd(it->ms));
                veccmdRet.back().vecpartposition.push_back(it->partposition);
                }
            }

        std::sort(veccmdRet.back().vecpartposition.begin(), veccmdRet.back().vecpartposition.end(), Cmd::PartPosition::PartIDIsLessThan);
        }


    return (veccmdRet);
}



long long GetWallClockMS(void)
{
    struct timespec ts;


    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
}



CmdScript LoadCmdScript(const char *szPathInput)
{
    CmdScript cmdscriptRet;
    CInputFile inputfile;


    if (!inputfile.Open(szPathInput))
        perror("Can't open input file");
    else
        {
        for (;;)
            {
            CmdFrame cmdframe;
            bool fPartAdded = false;
            int iCh;


            iCh = inputfile.GetChNS();
            if ((iCh < 0) || (iCh != 'T'))
                break;

            cmdframe.ms = inputfile.GetInt();
            printf("Time %d\n", cmdframe.ms);
            if (cmdframe.ms < 0)
                break;

            for (;;)
                {
                int partid;
                int msDuration;
                int direction;
                int level;


                iCh = inputfile.GetChNS();
                inputfile.PushBack(iCh);
                if (!isdigit(iCh))
                    {
                    //Got a non-part ID character
                    printf("Stopped by char %d\n", iCh);
                    break;
                    }

                if ((partid = inputfile.GetInt()) < 0)
                    break;
                if ((msDuration = inputfile.GetInt()) < 0)
                    break;
                if ((direction = inputfile.GetInt()) < 0)
                    break;
                if ((level = inputfile.GetInt()) < 0)
                    break;

                printf("Part %d, dur = %d, dir = %d, level = %d\n", partid, msDuration, direction, level);
                if ((partid < Laban::PART_MAX) && (direction < Laban::DIRECTION_MAX) && (level < Laban::LEVEL_MAX))
                    {
                    PartFrame &partframe = cmdframe.rgpartframe[partid];


                    partframe.msDuration = msDuration;
                    partframe.position.direction = (Laban::Direction)direction;
                    partframe.position.level = (Laban::Level)level;
                    fPartAdded = true;
                    }
                }

            if (fPartAdded)
                cmdscriptRet.push_back(cmdframe);
            }
        }


    return (cmdscriptRet);
}



void OnProcess_Exit(void)
{
    v_robotisop2.Close();
}



void OnSignal(int signal)
{
    if (signal == SIGINT)
        v_fExit = true;
}



void PlayFrame(const PartFrame *rgpartframe, CRobotisOP2 &robotisop2, int msDurationOverride = -1)
{
    robotisop2.BeginBatch();

    for (const PartFrame *ppartframe = rgpartframe, *ppartframeMax = ppartframe + _countof(CmdFrame::rgpartframe);
            ppartframe < ppartframeMax;
            ++ppartframe)
        {
        if (ppartframe->msDuration < 0)
            continue;


        static const int c_spvElbowMin = 1200; //Right elbow fully open
        static const int c_spvElbowMax = 2775; //Right elbow fully closed

        int ipart = ppartframe - rgpartframe;
        Laban::Part part = (Laban::Part)ipart;
        Laban::Position position = ppartframe->position;
        CRobotisOP2::ServoPositions servopositions;
        int msDuration = (msDurationOverride >= 0) ? msDurationOverride : ppartframe->msDuration;


        position.direction = (Laban::Direction)(8 - position.direction);

        switch (part)
            {
        default:
            //Do nothing
            break;

        case Laban::ELBOW_LEFT:
            servopositions = robotisop2.GetServoPositions((Laban::Part)ipart, position);
            robotisop2.SetServoPosition(Robot::JointData::ID_L_SHOULDER_PITCH, servopositions.spvShoulderPitch, msDuration);
            robotisop2.SetServoPosition(Robot::JointData::ID_L_SHOULDER_ROLL, servopositions.spvShoulderRoll, msDuration);
            break;

        case Laban::ELBOW_RIGHT:
            servopositions = robotisop2.GetServoPositions((Laban::Part)ipart, position);
            robotisop2.SetServoPosition(Robot::JointData::ID_R_SHOULDER_PITCH, servopositions.spvShoulderPitch, msDuration);
            robotisop2.SetServoPosition(Robot::JointData::ID_R_SHOULDER_ROLL, servopositions.spvShoulderRoll, msDuration);
            break;

        case Laban::WRIST_LEFT:
        case Laban::WRIST_RIGHT:
            {
            int angle;
            int servoid;


            switch (position.level)
                {
            default:
            case Laban::LOW:
                angle = c_spvElbowMax;
                break;

            case Laban::MIDDLE:
                angle = (c_spvElbowMax + c_spvElbowMin) / 2;
                break;

            case Laban::HIGH:
                angle = c_spvElbowMin;
                break;
                }

            if (part == Laban::WRIST_RIGHT)
                servoid = Robot::JointData::ID_R_ELBOW;
            else
                {
                angle = MX28::GetMirrorValue(angle);
                servoid = Robot::JointData::ID_L_ELBOW;
                }

            robotisop2.SetServoPosition(servoid, angle, msDuration);
            }
            break;
            } //switch (part)
        } //for (rgpartframe)

    robotisop2.EndBatch();
}



//Play script using only movement end times
void PlayScript(const CmdScript &cmdscript, CRobotisOP2 &robotisop2)
{
    int msScriptFirst;
    long long msClockStart;


    if (cmdscript.empty())
        {
        printf("\nCommand script is empty.\n");
        return;
        }

    printf("Starting playback\n");

    //Set arms to safely clear the legs before moving to the initial position
    {
    static const int c_spvShoulderRollSafe = 1700;

    int angle = c_spvShoulderRollSafe;


    robotisop2.WaitForServosToStop(2000);

    if (robotisop2.GetServoPositionCur(Robot::JointData::ID_R_SHOULDER_ROLL) < angle)
        robotisop2.SetServoPosition(Robot::JointData::ID_R_SHOULDER_ROLL, angle, 500);

    angle = MX28::GetMirrorValue(angle);
    if (robotisop2.GetServoPositionCur(Robot::JointData::ID_L_SHOULDER_ROLL) > angle)
        robotisop2.SetServoPosition(Robot::JointData::ID_L_SHOULDER_ROLL, angle, 500);

    robotisop2.WaitForServosToStop(2000);
    }

    //Set robot to position of first frame and pause a second
    PlayFrame(cmdscript.front().rgpartframe, robotisop2, 1000);
    robotisop2.WaitForServosToStop(2000);
    sleep(1);

    //Play the reset of the script
    msScriptFirst = cmdscript.front().ms;
    msClockStart = GetWallClockMS();
    for (CmdScript::const_iterator it = cmdscript.begin() + 1, itEnd = cmdscript.end(); (it < itEnd) && !v_fExit; ++it)
        {
        int msCur = GetWallClockMS() - msClockStart + msScriptFirst; //Get script time since the start according to wall clock


        printf("@ %d ms: Playing frame %d ms \n", msCur, it->ms);

        //If necessary delay until the it's time to play the frame
        if (it->ms > msCur)
            usleep((it->ms - msCur) * 1000);

        //Play the frame
        PlayFrame(it->rgpartframe, robotisop2);
        } //for (cmdscript)
}



//Test servo anglees for direction and level
//Play script using only movement end times
void PlayByEndTimes(const CmdScript &cmdscript, CM730 &cm730)
{
    VecCmd veccmd = GenerateCommandList(cmdscript);


    if (veccmd.empty())
        {
        printf("\nNo command list generated.\n");
        return;
        }
    else
        {
        printf("\nCommand list:\n");
        for (VecCmd::const_iterator it = veccmd.begin(), itEnd = veccmd.end(); it != itEnd; ++it)
            {
            printf("%d:\n", it->ms);
            if (it->vecpartposition.empty())
                printf("    No parts\n");
            else
                {
                for (Cmd::VecPartPosition::const_iterator itPP = it->vecpartposition.begin(), itPPEnd = it->vecpartposition.end(); itPP != itPPEnd; ++itPP)
                    printf("    %s: (%s, %s)\n", ToStr(itPP->part), Laban::Position::ToStr(itPP->position.direction), Laban::Position::ToStr(itPP->position.level));
                }
            }
        }


    CRobotisOP2::ServoPositions mppartservopositions[(int)Laban::PART_MAX];
    int msLast = veccmd.front().ms;


    for (VecCmd::const_iterator it = veccmd.begin(), itEnd = veccmd.end(); (it < itEnd) && !v_fExit; ++it)
        {
        bool mppartfIsSet[(int)Laban::PART_MAX] = {0};


        if (it->ms > msLast)
            usleep((it->ms - msLast) * 1000);

        printf("Time %d ms\n", it->ms);

        for (Cmd::VecPartPosition::const_iterator itPP = it->vecpartposition.begin(), itPPEnd = it->vecpartposition.end();
             itPP != itPPEnd;
             ++itPP)
            {
            static const int c_spvElbowMin = 1000;
            static const int c_spvElbowMax = 2775;

            int ipart = (int)itPP->part;
            Laban::Position position = itPP->position;


            position.direction = (Laban::Direction)(8 - position.direction);

            switch (itPP->part)
                {
                default:
                    //Do nothing
                    break;

                case Laban::ELBOW_LEFT:
                case Laban::ELBOW_RIGHT:
                    mppartfIsSet[ipart] = true;
                    mppartservopositions[ipart] = CRobotisOP2::GetServoPositions(itPP->part, position);
                    break;

                case Laban::WRIST_LEFT:
                    mppartfIsSet[ipart] = true;
                    switch (position.level)
                        {
                    default:
                    case Laban::LOW:
                        mppartservopositions[ipart].spvElbow = c_spvElbowMin;
                        break;

                    case Laban::MIDDLE:
                        mppartservopositions[ipart].spvElbow = (c_spvElbowMax + c_spvElbowMin) / 2;
                        break;

                    case Laban::HIGH:
                        mppartservopositions[ipart].spvElbow = c_spvElbowMax;
                        break;
                        }
                    break;

                case Laban::WRIST_RIGHT:
                    mppartfIsSet[ipart] = true;
                    switch (position.level)
                        {
                    default:
                    case Laban::LOW:
                        mppartservopositions[ipart].spvElbow = MX28::GetMirrorValue(c_spvElbowMin);
                        break;

                    case Laban::MIDDLE:
                        mppartservopositions[ipart].spvElbow = MX28::GetMirrorValue((c_spvElbowMax + c_spvElbowMin) / 2);
                        break;

                    case Laban::HIGH:
                        mppartservopositions[ipart].spvElbow = MX28::GetMirrorValue(c_spvElbowMax);
                        break;
                        }
                    break;
                }
            }

        if (mppartfIsSet[(int)Laban::ELBOW_RIGHT])
            {
            CRobotisOP2::ServoPositions &servopositions = mppartservopositions[(int)Laban::ELBOW_RIGHT];


            printf("Right elbow servo settings (SP, SR): %d, %d\n", servopositions.spvShoulderPitch, servopositions.spvShoulderRoll);

            cm730.WriteWord(JointData::ID_R_SHOULDER_PITCH, MX28::P_GOAL_POSITION_L, servopositions.spvShoulderPitch, 0);
            cm730.WriteWord(JointData::ID_R_SHOULDER_ROLL, MX28::P_GOAL_POSITION_L, servopositions.spvShoulderRoll, 0);
            }
        if (mppartfIsSet[(int)Laban::ELBOW_LEFT])
            {
            CRobotisOP2::ServoPositions &servopositions = mppartservopositions[(int)Laban::ELBOW_LEFT];


            printf("Left elbow servo settings (SP, SR, E): %d, %d\n", servopositions.spvShoulderPitch, servopositions.spvShoulderRoll);

            cm730.WriteWord(JointData::ID_L_SHOULDER_PITCH, MX28::P_GOAL_POSITION_L, servopositions.spvShoulderPitch, 0);
            cm730.WriteWord(JointData::ID_L_SHOULDER_ROLL, MX28::P_GOAL_POSITION_L, servopositions.spvShoulderRoll, 0);
            }
        if (mppartfIsSet[(int)Laban::WRIST_RIGHT])
            {
            CRobotisOP2::ServoPositions &servopositions = mppartservopositions[(int)Laban::WRIST_RIGHT];


            printf("Right wrist servo setting (E): %d\n", servopositions.spvElbow);

            cm730.WriteWord(JointData::ID_R_ELBOW, MX28::P_GOAL_POSITION_L, servopositions.spvElbow, 0);
            }
        if (mppartfIsSet[(int)Laban::WRIST_LEFT])
            {
            CRobotisOP2::ServoPositions &servopositions = mppartservopositions[(int)Laban::WRIST_LEFT];


            printf("Right wrist servo setting (E): %d\n", servopositions.spvElbow);

            cm730.WriteWord(JointData::ID_L_ELBOW, MX28::P_GOAL_POSITION_L, servopositions.spvElbow, 0);
            }

        msLast = it->ms;
        }
}



//Test servo anglees for direction and level
void TestDirectionLevelInteractive(CRobotisOP2 &robotisop2)
{
    static const Laban::Direction c_mpchdirection [] =
    {
        Laban::LEFT_BACKWARD, //1
        Laban::BACKWARD, //2
        Laban::RIGHT_BACKWARD, //3
        Laban::LEFT, //4
        Laban::PLACE, //5
        Laban::RIGHT, //6
        Laban::LEFT_FORWARD, //7
        Laban::FORWARD, //9
        Laban::RIGHT_FORWARD, //4
    };

    Laban::Position position(Laban::PLACE, Laban::LOW);
    bool fExit = false;


    printf("Commands: 1 - 9 for direction, h/l/m for level, q to quit\n");
    while (!fExit)
        {
        int iCh = getchar();
        bool fUpdateServos = false;


        if (iCh < 0)
            {
            fExit = true;
            break;
            }

        switch (iCh)
            {
        case 'q':
            fExit = true;
            break;

        case '1':
        case '2':
        case '3':
        case '4':
        case '5':
        case '6':
        case '7':
        case '8':
        case '9':
            position.direction = c_mpchdirection[iCh - '1'];
            fUpdateServos = true;
            break;

        case 'h':
            position.level = Laban::HIGH;
            fUpdateServos = true;
            break;

        case 'l':
            position.level = Laban::LOW;
            fUpdateServos = true;
            break;

        case 'm':
            position.level = Laban::MIDDLE;
            fUpdateServos = true;
            break;

        case 's':
            {
            int cmove = 0;
            int msStart, msEnd;


            printf("Waiting for servos to stop.\n");
            robotisop2.WaitForServosToStop(2000);
            printf("Starting sequence\n");
            msStart = GetWallClockMS();
            for (int i = 0; i < 5; ++i)
                {
                for (int j = 0; j < 2; ++j)
                    {
                    Laban::Position pos((Laban::Direction)((int)Laban::FORWARD - j), Laban::MIDDLE);
                    CRobotisOP2::ServoPositions sp = robotisop2.GetServoPositions(Laban::WRIST_RIGHT, pos);


                    robotisop2.SetServoPosition(JointData::ID_R_SHOULDER_PITCH, sp.spvShoulderPitch, 1000);
                    robotisop2.SetServoPosition(JointData::ID_R_SHOULDER_ROLL, sp.spvShoulderRoll, 1000);
                    robotisop2.SetServoPosition(JointData::ID_R_ELBOW, sp.spvElbow, 1000);
                    robotisop2.WaitForServosToStop(2000);
                    ++cmove;
                    }
                }
            msEnd = GetWallClockMS();
            printf("Sequence complete, %d ms, %f ms per move.\n", msEnd - msStart, (float)(msEnd - msStart) / cmove);
            }
            break;
            } //switch (iCh)

        if (fUpdateServos)
            {
            CRobotisOP2::ServoPositions servopositions = robotisop2.GetServoPositions(Laban::WRIST_RIGHT, position);
            std::string str;


            position.ToStr(&str);
            printf("Setting right wrist position to %s\n", str.c_str());

            printf("Servo settings (SP, SR, E): %d, %d, %d\n", servopositions.spvShoulderPitch, servopositions.spvShoulderRoll, servopositions.spvElbow);

            robotisop2.SetServoPosition(JointData::ID_R_SHOULDER_PITCH, servopositions.spvShoulderPitch, 1000);
            robotisop2.SetServoPosition(JointData::ID_R_SHOULDER_ROLL, servopositions.spvShoulderRoll, 1000);
            robotisop2.SetServoPosition(JointData::ID_R_ELBOW, servopositions.spvElbow, 1000);
            }
        }
}



void TestPlayWave(CRobotisOP2 &robotisop2)
{
    for (const JointFrame *pjointframe = c_rgjointframeScript, *pjointframeMax = c_rgjointframeScript + _countof(c_rgjointframeScript);
         pjointframe < pjointframeMax;
         ++pjointframe)
        {
        printf("%d  Left P:%4d R:%4d E:%4d  Right P:%4d R:%4d E:%4d\n",
                pjointframe - c_rgjointframeScript,
                pjointframe->servopositions.aspLeft.spvShoulderPitch,
                pjointframe->servopositions.aspLeft.spvShoulderRoll,
                pjointframe->servopositions.aspLeft.spvElbow,
                pjointframe->servopositions.aspRight.spvShoulderPitch,
                pjointframe->servopositions.aspRight.spvShoulderRoll,
                pjointframe->servopositions.aspRight.spvElbow);

        robotisop2.SetServoPosition(JointData::ID_R_SHOULDER_PITCH, pjointframe->servopositions.aspRight.spvShoulderPitch);
        robotisop2.SetServoPosition(JointData::ID_R_SHOULDER_ROLL, pjointframe->servopositions.aspRight.spvShoulderRoll);
        robotisop2.SetServoPosition(JointData::ID_R_ELBOW, pjointframe->servopositions.aspRight.spvElbow);

        robotisop2.SetServoPosition(JointData::ID_L_SHOULDER_PITCH, pjointframe->servopositions.aspLeft.spvShoulderPitch);
        robotisop2.SetServoPosition(JointData::ID_L_SHOULDER_ROLL, pjointframe->servopositions.aspLeft.spvShoulderRoll);
        robotisop2.SetServoPosition(JointData::ID_L_ELBOW, pjointframe->servopositions.aspLeft.spvElbow);

        robotisop2.WaitForServosToStop();
        }
}



int main(int argc, char **argv)
{
    CmdScript cmdscript;


    printf( "\nLaban playback test for DARwIn OP2 starting.\n\n");

    if (argc < 2)
        {
        printf("error: Laban command script input file missing.\n");
        return (1);
        }

    //Load command script
    cmdscript = LoadCmdScript(argv[1]);
    if (cmdscript.empty())
        {
        printf("No frames loaded.\n");
        return (0);
        }
    else
        {
        printf("Laban command script:\n");
        for (CmdScript::const_iterator it = cmdscript.begin(), itEnd = cmdscript.end(); it != itEnd; ++it)
            {
            const CmdFrame &cmdframe = *it;


            printf("Time %d:\n", cmdframe.ms);
            for (int i = 0; i < Laban::PART_MAX; ++i)
                {
                const PartFrame &partframe = cmdframe.rgpartframe[i];


                if (partframe.msDuration >= 0)
                    printf("  %-12s: %dms (%s, %s)\n",
                            ToStr((Laban::Part)i),
                            partframe.msDuration,
                            Laban::Position::ToStr(partframe.position.direction),
                            Laban::Position::ToStr(partframe.position.level));
                }
            }
        }

    atexit(OnProcess_Exit);

    //Handle Control-C
    {
    struct sigaction sigactionNew;


    sigactionNew.sa_handler = OnSignal;
    sigemptyset(&sigactionNew.sa_mask);
    sigactionNew.sa_flags = 0;
    sigaction(SIGINT, &sigactionNew, NULL);
    }

    //////////////////// Framework Initialize ////////////////////////////
    {
    if (!v_robotisop2.Open("/dev/ttyUSB0"))
        {
        printf("Fail to connect CM-730!\n");
        return 0;
        }

    printf("Connected to CM-730.\n");
    }
    /////////////////////////////////////////////////////////////////////

#ifdef NOTDEF
    TestDirectionLevelInteractive(v_robotisop2);
    return (0);
#endif//NOTDEF

#ifdef NOTDEF
    TestPlayWave(v_robotisop2);
    return (0);
#endif//NOTDEF


#ifdef NOTDEF
    //Play script using only movement end times
    PlayByEndTimes(cmdscript, *v_robotisop2.GetCM730());
    return (0);
#endif//NOTDEF

    //Play script
    PlayScript(cmdscript, v_robotisop2);

    sleep(1);
    printf("\nExiting...\n");

    return 0;
}
