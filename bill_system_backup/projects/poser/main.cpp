#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include "LinuxDARwIn.h"


using namespace Robot;


static bool v_fExitLoop = false;



void SetStdinNonBlock(bool fNonBlocking);



void OnProcess_Exit(void)
{
    SetStdinNonBlock(false);
}



void OnSignal(int signal)
{
    if (signal == SIGINT)
        v_fExitLoop = true;
}



void SetStdinNonBlock(bool fNonBlocking)
{
    static struct termios g_termiosSav;
    static bool g_ftermiosSaved = false;

    struct termios termiosNew;


    if (tcgetattr(STDIN_FILENO, &termiosNew) != 0)
        perror("tcgetattr() error");
    if (!g_ftermiosSaved)
        {
        g_termiosSav = termiosNew;
        g_ftermiosSaved = true;
        }
    if (fNonBlocking)
        {
        termiosNew.c_lflag &= (~ICANON & ~ECHO);
        termiosNew.c_cc[VMIN] = 0; //Block until receive this number of input characters
        termiosNew.c_cc[VTIME] = 0; //Block until this minimum time has passed (tenths of a second)
        }
    else
        termiosNew = g_termiosSav;

    if (tcsetattr(STDIN_FILENO, TCSANOW, &termiosNew) != 0)
        perror("tcsetattr() error");
}



void EnableJointLock(CM730 &cm730, bool fLock)
{
    static const uint16_t c_rgbRed = CM730::MakeColor(255, 0, 0);
    static const uint16_t c_rgbGreen = CM730::MakeColor(0, 255, 0);

    bool iTorque = fLock ? 1 : 0;


    cm730.WriteByte(JointData::ID_R_SHOULDER_PITCH, MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_SHOULDER_ROLL,  MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_ELBOW,          MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_HEAD_TILT,        MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_HEAD_PAN,         MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_HIP_YAW,        MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_HIP_ROLL,       MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_HIP_PITCH,      MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_KNEE,           MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_ANKLE_PITCH,    MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteByte(JointData::ID_R_ANKLE_ROLL,     MX28::P_TORQUE_ENABLE, iTorque, NULL);
    cm730.WriteWord(CM730::P_LED_HEAD_L, fLock ? c_rgbRed : c_rgbGreen, NULL);
}




int main()
{
    printf( "\nPose tool for DARwIn OP2\n\n");
    printf("Press 'q' or Control-C to exit.\n");
    printf("Press Enter to display current motor angles and space bar to toggle right-arm joint lock.\n\n");
    printf("Head LED is red when joints are locked, green when unlocked.\n\n");

    //Handle Control-C
    {
    struct sigaction sigactionNew;


    sigactionNew.sa_handler = OnSignal;
    sigemptyset(&sigactionNew.sa_mask);
    sigactionNew.sa_flags = 0;
    sigaction(SIGINT, &sigactionNew, NULL);
    }
    //Call this function when the process exits
    atexit(OnProcess_Exit);

    //Set the console input to non-blocking
    SetStdinNonBlock(true);


    //////////////////// Framework Initialize ////////////////////////////
    LinuxCM730 linux_cm730("/dev/ttyUSB0");
    CM730 cm730(&linux_cm730);
    if(cm730.Connect() == false)
    {
        printf("Fail to connect CM-730!\n");
        goto LExit;
    }
    /////////////////////////////////////////////////////////////////////

    {
    int angleShoulderRollR = 0;
    int angleShoulderPitchR = 0;
    int angleElbowR = 0;
    bool fTorqueOn = false;
    int value;


    //Set left arm gain for more gentle movements
    cm730.WriteByte(JointData::ID_L_SHOULDER_PITCH, MX28::P_P_GAIN, 8, 0);
    cm730.WriteByte(JointData::ID_L_SHOULDER_ROLL,  MX28::P_P_GAIN, 8, 0);
    cm730.WriteByte(JointData::ID_L_ELBOW,          MX28::P_P_GAIN, 8, 0);
    cm730.WriteByte(JointData::ID_L_SHOULDER_PITCH, MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_SHOULDER_ROLL,  MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_ELBOW,          MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_HIP_YAW,        MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_HIP_ROLL,       MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_HIP_PITCH,      MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_KNEE,           MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_ANKLE_PITCH,    MX28::P_TORQUE_ENABLE, 1, NULL);
    cm730.WriteByte(JointData::ID_L_ANKLE_ROLL,     MX28::P_TORQUE_ENABLE, 1, NULL);

    //Turn off torque on right arm
    EnableJointLock(cm730, false);
    printf("Right arm joints unlocked.\n\n");

    while(!v_fExitLoop)
        {
        printf("\r");

        printf("GY:");
        if(cm730.ReadWord(CM730::ID_CM, CM730::P_GYRO_Y_L, &value, 0) == CM730::SUCCESS)
            printf("%3d", value);
        else
            printf("---");

        printf(" GX:");
        if(cm730.ReadWord(CM730::ID_CM, CM730::P_GYRO_X_L, &value, 0) == CM730::SUCCESS)
            printf("%3d", value);
        else
            printf("---");

        printf(" AY:");
        if(cm730.ReadWord(CM730::ID_CM, CM730::P_ACCEL_Y_L, &value, 0) == CM730::SUCCESS)
            printf("%3d", value);
        else
            printf("----");

        printf(" AX:");
        if(cm730.ReadWord(CM730::ID_CM, CM730::P_ACCEL_X_L, &value, 0) == CM730::SUCCESS)
            printf("%3d", value);
        else
            printf("----");

        printf(" Btn:");
        if(cm730.ReadWord(CM730::ID_CM, CM730::P_BUTTON, &value, 0) == CM730::SUCCESS)
            printf("%1d", value);
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_SHOULDER_PITCH);
        if(cm730.ReadWord(JointData::ID_R_SHOULDER_PITCH, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            angleShoulderPitchR = value;

            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_SHOULDER_PITCH, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_SHOULDER_ROLL);
        if(cm730.ReadWord(JointData::ID_R_SHOULDER_ROLL, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            angleShoulderRollR = value;
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_SHOULDER_ROLL, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_ELBOW);
        if(cm730.ReadWord(JointData::ID_R_ELBOW, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            angleElbowR = value;
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_ELBOW, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_HEAD_TILT);
        if(cm730.ReadWord(JointData::ID_HEAD_TILT, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            printf("%4d", value);
        else
            printf("----");

        printf(" ID%d:", JointData::ID_HEAD_PAN);
        if(cm730.ReadWord(JointData::ID_HEAD_PAN, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            printf("%4d", value);
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_HIP_YAW);
        if(cm730.ReadWord(JointData::ID_R_HIP_YAW, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_HIP_YAW, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_HIP_ROLL);
        if(cm730.ReadWord(JointData::ID_R_HIP_ROLL, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_HIP_ROLL, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_HIP_PITCH);
        if(cm730.ReadWord(JointData::ID_R_HIP_PITCH, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_HIP_PITCH, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_KNEE);
        if(cm730.ReadWord(JointData::ID_R_KNEE, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_KNEE, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_ANKLE_PITCH);
        if(cm730.ReadWord(JointData::ID_R_ANKLE_PITCH, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_ANKLE_PITCH, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

        printf(" ID%d:", JointData::ID_R_ANKLE_ROLL);
        if(cm730.ReadWord(JointData::ID_R_ANKLE_ROLL, MX28::P_PRESENT_POSITION_L, &value, 0) == CM730::SUCCESS)
            {
            printf("%4d(%4d)", value, MX28::GetMirrorValue(value));
            cm730.WriteWord(JointData::ID_L_ANKLE_ROLL, MX28::P_GOAL_POSITION_L, MX28::GetMirrorValue(value), 0);
            }
        else
            printf("----");

#ifdef NOTDEF
        if(cm730.ReadWord(CM730::ID_CM, CM730::P_LED_HEAD_L, &value, 0) == CM730::SUCCESS)
            {
            if(value == 0x7FFF)
                value = 0;
            else
                value++;

            cm730.WriteWord(CM730::P_LED_HEAD_L, value, 0);
            }
#endif//NOTDEF

        if(cm730.ReadWord(CM730::ID_CM, CM730::P_LED_EYE_L, &value, 0) == CM730::SUCCESS)
            {
            if(value == 0)
                value = 0x7FFF;
            else
                value--;

            cm730.WriteWord(CM730::P_LED_EYE_L, value, 0);
            }

        fflush(stdout);

        {
        int iCh;


        if ((iCh = getchar()) >= 0)
            {
            switch (iCh)
                {
            case '\n':
                //Print the current joint angles
                printf("\nJoint Angles: SP, SR, E: %d, %d, %d\n", angleShoulderPitchR, angleShoulderRollR, angleElbowR);
                break;

            case ' ': //Toggle torque on right arm motors
                fTorqueOn = !fTorqueOn;
                EnableJointLock(cm730, fTorqueOn);
                printf(fTorqueOn ? "\nRight arm joints LOCKED.\n" : "\nRight arm joints unlocked.\n");

                //Print the current joint angles when locking
                if (fTorqueOn)
                    printf("Joint Angles: SP, SR, E: %d, %d, %d\n", angleShoulderPitchR, angleShoulderRollR, angleElbowR);
                break;

            case 'q': //Exit app
                v_fExitLoop = true;
                } //switch (iCh)
            }
        }

        usleep(50000);
        }
    }

    //Turn off motor torque to both arms
    EnableJointLock(cm730, false);
    cm730.WriteByte(JointData::ID_L_SHOULDER_PITCH, MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_SHOULDER_ROLL,  MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_ELBOW,          MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_HIP_YAW,        MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_HIP_ROLL,       MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_HIP_PITCH,      MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_KNEE,           MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_ANKLE_PITCH,    MX28::P_TORQUE_ENABLE, 0, NULL);
    cm730.WriteByte(JointData::ID_L_ANKLE_ROLL,     MX28::P_TORQUE_ENABLE, 0, NULL);

    printf("\nExiting...\n");

LExit:
    return 0;
}
