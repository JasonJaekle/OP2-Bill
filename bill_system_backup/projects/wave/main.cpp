#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "LinuxDARwIn.h"


using namespace Robot;

#define _countof(a) (sizeof(a) / sizeof(*a))


typedef int MSecs; //Milliseconds
typedef int Angle;


struct ArmAngles
{
    Angle angleShoulderPitch;
    Angle angleShoulderRoll;
    Angle angleElbow;

    ArmAngles(void)
        :   angleShoulderPitch(0)
        ,   angleShoulderRoll(0)
        ,   angleElbow(0)
    { }
    ArmAngles(Angle angleShoulderPitchIn, Angle angleShoulderRollIn, Angle angleElbowIn)
        :   angleShoulderPitch(angleShoulderPitchIn)
        ,   angleShoulderRoll(angleShoulderRollIn)
        ,   angleElbow(angleElbowIn)
    { }
};



struct JointAngles
{
    ArmAngles armanglesLeft;
    ArmAngles armanglesRight;


    JointAngles(void)
        :   armanglesLeft()
        ,   armanglesRight()
    { }
    JointAngles(
            Angle angleShoulderPitchLeft,
            Angle angleShoulderRollLeft,
            Angle angleElbowLeft,
            Angle angleShoulderPitchRight,
            Angle angleShoulderRollRight,
            Angle angleElbowRight)
        :   armanglesLeft(angleShoulderPitchLeft, angleShoulderRollLeft, angleElbowLeft)
        ,   armanglesRight(angleShoulderPitchRight, angleShoulderRollRight, angleElbowRight)
    { }
};


struct JointFrame
{
    MSecs msecsDuration;
    JointAngles jointangles;

    JointFrame(void)
        :   msecsDuration(0)
        ,   jointangles()
    { }
    JointFrame(
            MSecs msecsDurationIn,
            Angle angleShoulderPitchLeft,
            Angle angleShoulderRollLeft,
            Angle angleElbowLeft,
            Angle angleShoulderPitchRight,
            Angle angleShoulderRollRight,
            Angle angleElbowRight)
        :   msecsDuration(msecsDurationIn)
        ,   jointangles(angleShoulderPitchLeft, angleShoulderRollLeft, angleElbowLeft, angleShoulderPitchRight, angleShoulderRollRight, angleElbowRight)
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


int main()
{
    printf( "\nWave test for DARwIn OP2 starting.\n\n");

    //////////////////// Framework Initialize ////////////////////////////
    LinuxCM730 linux_cm730("/dev/ttyUSB0");
    CM730 cm730(&linux_cm730);
    if(cm730.Connect() == false)
    {
        printf("Fail to connect CM-730!\n");
        return 0;
    }
    /////////////////////////////////////////////////////////////////////

#ifdef NOTDEF
    cm730.WriteWord(JointData::ID_R_SHOULDER_PITCH, MX28::P_TORQUE_ENABLE, 0, 0);
    cm730.WriteWord(JointData::ID_R_SHOULDER_ROLL,  MX28::P_TORQUE_ENABLE, 0, 0);
    cm730.WriteWord(JointData::ID_R_ELBOW,          MX28::P_TORQUE_ENABLE, 0, 0);
#endif//NOTDEF
#ifdef NOTDEF
    cm730.WriteWord(JointData::ID_R_SHOULDER_PITCH, MX28::P_TORQUE_ENABLE, 1, 0);
    cm730.WriteWord(JointData::ID_R_SHOULDER_ROLL,  MX28::P_TORQUE_ENABLE, 1, 0);
    cm730.WriteWord(JointData::ID_R_ELBOW,          MX28::P_TORQUE_ENABLE, 1, 0);
#endif//NOTDEF

#ifdef NOTDEF
    cm730.WriteByte(JointData::ID_L_SHOULDER_PITCH, MX28::P_P_GAIN, 8, 0);
    cm730.WriteByte(JointData::ID_L_SHOULDER_ROLL,  MX28::P_P_GAIN, 8, 0);
    cm730.WriteByte(JointData::ID_L_ELBOW,          MX28::P_P_GAIN, 8, 0);
#endif//NOTDEF

    cm730.WriteByte(JointData::ID_L_SHOULDER_PITCH, MX28::P_P_GAIN, 4, 0);
    cm730.WriteByte(JointData::ID_L_SHOULDER_ROLL,  MX28::P_P_GAIN, 4, 0);
    cm730.WriteByte(JointData::ID_L_ELBOW,          MX28::P_P_GAIN, 4, 0);

    cm730.WriteByte(JointData::ID_R_SHOULDER_PITCH, MX28::P_P_GAIN, 4, 0);
    cm730.WriteByte(JointData::ID_R_SHOULDER_ROLL,  MX28::P_P_GAIN, 4, 0);
    cm730.WriteByte(JointData::ID_R_ELBOW,          MX28::P_P_GAIN, 4, 0);

    for (const JointFrame *pjointframe = c_rgjointframeScript, *pjointframeMax = c_rgjointframeScript + _countof(c_rgjointframeScript);
         pjointframe < pjointframeMax;
         ++pjointframe)
    {
        printf("%d  Left P:%4d R:%4d E:%4d  Right P:%4d R:%4d E:%4d\n",
                pjointframe - c_rgjointframeScript,
                pjointframe->jointangles.armanglesLeft.angleShoulderPitch,
                pjointframe->jointangles.armanglesLeft.angleShoulderRoll,
                pjointframe->jointangles.armanglesLeft.angleElbow,
                pjointframe->jointangles.armanglesRight.angleShoulderPitch,
                pjointframe->jointangles.armanglesRight.angleShoulderRoll,
                pjointframe->jointangles.armanglesRight.angleElbow);

        cm730.WriteWord(JointData::ID_R_SHOULDER_PITCH, MX28::P_GOAL_POSITION_L, pjointframe->jointangles.armanglesRight.angleShoulderPitch, 0);
        cm730.WriteWord(JointData::ID_R_SHOULDER_ROLL, MX28::P_GOAL_POSITION_L, pjointframe->jointangles.armanglesRight.angleShoulderRoll, 0);
        cm730.WriteWord(JointData::ID_R_ELBOW, MX28::P_GOAL_POSITION_L, pjointframe->jointangles.armanglesRight.angleElbow, 0);

        cm730.WriteWord(JointData::ID_L_SHOULDER_PITCH, MX28::P_GOAL_POSITION_L, pjointframe->jointangles.armanglesLeft.angleShoulderPitch, 0);
        cm730.WriteWord(JointData::ID_L_SHOULDER_ROLL, MX28::P_GOAL_POSITION_L, pjointframe->jointangles.armanglesLeft.angleShoulderRoll, 0);
        cm730.WriteWord(JointData::ID_L_ELBOW, MX28::P_GOAL_POSITION_L, pjointframe->jointangles.armanglesLeft.angleElbow, 0);

        usleep(pjointframe->msecsDuration * 1000);
    }

    cm730.WriteWord(JointData::ID_R_SHOULDER_PITCH, MX28::P_TORQUE_ENABLE, 0, 0);
    cm730.WriteWord(JointData::ID_R_SHOULDER_ROLL,  MX28::P_TORQUE_ENABLE, 0, 0);
    cm730.WriteWord(JointData::ID_R_ELBOW,          MX28::P_TORQUE_ENABLE, 0, 0);

    cm730.WriteWord(JointData::ID_L_SHOULDER_PITCH, MX28::P_TORQUE_ENABLE, 0, 0);
    cm730.WriteWord(JointData::ID_L_SHOULDER_ROLL,  MX28::P_TORQUE_ENABLE, 0, 0);
    cm730.WriteWord(JointData::ID_L_ELBOW,          MX28::P_TORQUE_ENABLE, 0, 0);

    return 0;
}
