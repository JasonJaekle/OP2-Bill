//----------------------------------------------------------------------------
// Module main.cpp - Main module for Robotis OP2 Remote Gesture Robot Server
//
// This application implements a Remote Gesture Robot Protocol server for
// the Robotis DARwin-OP2 robot.
//
//
// Created 01/11/2021 by John H. Lee, Microsoft Applied Robotics Research
//----------------------------------------------------------------------------
#include "errnot.h"
#include "Laban.h"
#include "RemoteGestureRobotProtocol.h"
#include "RGRRobotisOP2.h"
#include "Server.h"
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <string>
#include <vector>



namespace RGRP = RemoteGestureRobotProtocol;


#define APPNAME "rgrop2" //Application name


//----------------------------------------------------------------------------
// Type Declarations
//----------------------------------------------------------------------------

//Application exit codes
enum AppRet
{
    APPRET_OK = 0, //No error
    APPRET_BAD_ARGS, //Bad command line arguments
    APPRET_CANT_OPEN_CM730, //Unable to open the robot controller
    APPRET_START_SERVER_FAILED, //Unable to start a TCP/IP server
    APPRET_UPDATE_SERVER_FAILED, //Unexpected failure performing TCP/IP server tasks
}; //enum AppRet



//Parameters from the command line 
struct CommandLineParams
{
    bool fPrintHelp; //If true, print the application help message and exit
    bool fSimulatedMode; //If true, robot commands are simulated
    CRobotisOP2::PoseMode posemode; //The robot pose mode
    unsigned long secHomePoseTimeout; //How long since last activity before setting robot to home pose (seconds)
    unsigned long secSafePoseTimeout; //How long since last activity before setting robot to safe pose (seconds)
    std::string strPort; //TCP/IP rendevous port for the server
    std::string strDevOP2; //Device to OP2 controller

    CommandLineParams(void)
        :   fPrintHelp(false)
        ,   fSimulatedMode(false)
        ,   posemode(CRobotisOP2::POSEMODE_Normal)
        ,   secHomePoseTimeout(1 * 60)
        ,   secSafePoseTimeout(5 * 60)
        ,   strPort(RGRP::c_szPortDefault)
        ,   strDevOP2("/dev/ttyUSB0")
    { }
}; //struct CommandLineParams



//----------------------------------------------------------------------------
// Global Data
//----------------------------------------------------------------------------

bool v_fExit = false; //If true, the main loop should exit as soon as possible
CRGRRobotisOP2 v_rgrrobotisop2; //RGR protocol handler and proxy for hardware



//----------------------------------------------------------------------------
// Functions
//----------------------------------------------------------------------------

//----------------------------------------------------------------------------
// Function OnProcess_Exit
//
// Process exit handle to clean up however the app close including abnormal
// exits invoked by the runtime.
//----------------------------------------------------------------------------
void OnProcess_Exit(void)
{
    v_rgrrobotisop2.Close(); //Do our best not to tie up the robot controller when this process exits, normally or otherwise
}



//----------------------------------------------------------------------------
// Function OnSignal
//
// Signal handler.  This is mainly used to handle user triggered signals like
// Control+C.
//
//
// Arguments:
//  int signal  The signal that was received
//----------------------------------------------------------------------------
void OnSignal(int signal)
{
    if (signal == SIGINT)
        v_fExit = true; //Control+C, exit the main processing loop and the app
}



//----------------------------------------------------------------------------
// Function ParseArgULong
//
// Command line argument to unsigned long integer helper.  This function
// verifies that the argument is available and returns the integer value if
// it's a valid string representing an integer.
//
//
// Arguments:
//  const char **pszArg     Pointer to the argument string
//  const char **pszArgMax  Pointer to one past the last argument string
//  const char *szArgName   Argument flag
//  unsigned long *pulRet   Buffer to get the argument's numeric value
//
// Returns:
//  (return)               True if string was parsed OK, false otherwise
//  unsigned long *pulRet  The value of the string if parsed OK
//----------------------------------------------------------------------------
bool ParseArgULong(const char **pszArg, const char **pszArgMax, const char *szArgName, unsigned long *pulRet)
{
    bool fParseOK = true;


    if (pszArg >= pszArgMax)
        {
        fprintf(stderr, APPNAME ": error: Argument to '%s' missing\n", szArgName);
        fParseOK = false;
        }

    if (fParseOK)
        {
        char *pchEnd;


        *pulRet = strtoul(*pszArg, &pchEnd, 10);
        if (*pchEnd != '\0')
            {
            fprintf(stderr, APPNAME ": error: Argument to '%s' is not a valid number\n", szArgName);
            fParseOK = false;
            }
        }

    return (fParseOK);
}



//----------------------------------------------------------------------------
// Function PrintHelp
//
// Prints the help text for this application.
//----------------------------------------------------------------------------
void PrintHelp(void)
{
    puts("Remote Gesture Robot Server for Robotis DARwin-OP2\n"
         "\n"
         "usage: " APPNAME " [-p port] [-th seconds] [-ts seconds]\n"
         "\n"
         "where:\n"
         "    -h            Print this help message\n"
         "    -d device     OP2 controller device, usually /dev/ttyUSB0"
         "    -p port       Port number for the TCP/IP server\n"
         "    -pm mode      Pose mode:\n"
         "                      normal - Home pose is standing, Safe is sitting\n"
         "                      sitting - Both Home and Safe poses are sitting\n"
         "                      standing - Both Home and Safe poses are standing\n"
         "                          but sit down on exit\n"
         "                      standingAlways - Both Home and Safe poses are standing\n"
         "    -s            Simulated mode--commands are processed but not passed to\n"
         "                      robot\n"
         "    -th seconds   Activity timeout before moving to the home pose\n"
         "    -ts seconds   Activity timeout before moving to the safe pose\n");
}



//----------------------------------------------------------------------------
// Function ProcessCommandLineArguments
//
// Parses the command line arguments and returns the results.
//
//
// Arguments:
//  int argc           Number of arguments in argv
//  const char **argv  Array of point to argument strings
//  CommandLineParams *pclpInOut
//                     Command line parameters set to default values
//
// Returns:
//  (return)           APPRET_OK on success, other APPRET_* otherwise
//  CommandLineParams *pclpInOut
//                     On success, updated with values from arguments
//----------------------------------------------------------------------------
int ProcessCommandLineArguments(int argc, const char **argv, CommandLineParams *pclpInOut)
{
    int iRet = APPRET_OK;

    
    for (const char **pszArg = const_cast<const char **>(argv) + 1,
            **pszArgMax = const_cast<const char **>(argv) + argc;
         pszArg < pszArgMax;
         ++pszArg)
        {
        unsigned long ul;


        if (strcmp(*pszArg, "-h") == 0)
            {
            pclpInOut->fPrintHelp = true;
            goto LError;
            }
        else if (strcmp(*pszArg, "-d") == 0)
            {
            if (++pszArg >= pszArgMax)
                {
                fprintf(stderr, APPNAME ": error: Argument to '-d' missing\n");
                iRet = APPRET_BAD_ARGS;
                goto LError;
                }

            pclpInOut->strDevOP2 = *pszArg;
            }
        else if (strcmp(*pszArg, "-p") == 0)
            {
            ++pszArg;
            if (!ParseArgULong(pszArg, pszArgMax, "-p", &ul))
                {
                iRet = APPRET_BAD_ARGS;
                goto LError;
                }
            if (ul > 0xffff)
                {
                fprintf(stderr, APPNAME ": '%s' is not a valid TCP/IP port number\n", *pszArg);
                iRet = APPRET_BAD_ARGS;
                goto LError;
                }

            pclpInOut->strPort = *pszArg;
            }
        else if (strcmp(*pszArg, "-pm") == 0)
            {
            if (++pszArg >= pszArgMax)
                {
                fprintf(stderr, APPNAME ": error: Argument to '-pm' missing\n");
                iRet = APPRET_BAD_ARGS;
                goto LError;
                }

            if (strcmp(*pszArg, "normal") == 0)
                pclpInOut->posemode = CRobotisOP2::POSEMODE_Normal;
            else if (strcmp(*pszArg, "sitting") == 0)
                pclpInOut->posemode = CRobotisOP2::POSEMODE_Sitting;
            else if (strcmp(*pszArg, "standing") == 0)
                pclpInOut->posemode = CRobotisOP2::POSEMODE_Standing;
            else if (strcmp(*pszArg, "standingAlways") == 0)
                pclpInOut->posemode = CRobotisOP2::POSEMODE_StandingAlways;
            else
                {
                fprintf(stderr, APPNAME ": '%s' is not a valid pose mode\n", *pszArg);
                iRet = APPRET_BAD_ARGS;
                goto LError;
                }
            }
        else if (strcmp(*pszArg, "-s") == 0)
            {
            pclpInOut->fSimulatedMode = true;
            }
        else if (strcmp(*pszArg, "-th") == 0)
            {
            ++pszArg;
            if (!ParseArgULong(pszArg, pszArgMax, "-th", &ul))
                {
                iRet = APPRET_BAD_ARGS;
                goto LError;
                }

            pclpInOut->secHomePoseTimeout = ul;
            }
        else if (strcmp(*pszArg, "-ts") == 0)
            {
            ++pszArg;
            if (!ParseArgULong(pszArg, pszArgMax, "-ts", &ul))
                {
                iRet = APPRET_BAD_ARGS;
                goto LError;
                }

            pclpInOut->secSafePoseTimeout = ul;
            }
        else if ((*pszArg)[0] == '-')
            {
            fprintf(stderr, APPNAME ": Unrecognized flag '%s'\n", *pszArg);
            iRet = APPRET_BAD_ARGS;
            goto LError;
            }
        else
            printf(APPNAME ": Ignoring unrecognized argument '%s'\n", *pszArg);
        }

LError:
    return (iRet);
}



//----------------------------------------------------------------------------
// Main Function
//----------------------------------------------------------------------------

int main(int argc, char **argv)
{
    int iRet = APPRET_OK;
    bool fSimulatedMode = false;
    CServer server;
    std::string strPort; //TCP/IP rendevous port for our server
    std::string strDevOP2; //USB device to the OP2 controller


    //Process the command line arguments
    {
    CommandLineParams clp;


    if ((iRet = ProcessCommandLineArguments(argc, const_cast<const char **>(argv), &clp)) != APPRET_OK)
        goto LError;

    if (clp.fPrintHelp)
        {
        PrintHelp();
        goto LError;
        }

    //Verify the command line parameters are OK
    if (clp.secSafePoseTimeout <= clp.secHomePoseTimeout)
        {
        fprintf(stderr,
                APPNAME ": Safe pose timeout (%lu seconds) must be greater than home pose timeout (%lu seconds)\n",
                clp.secSafePoseTimeout,
                clp.secHomePoseTimeout);
        iRet = APPRET_BAD_ARGS;
        goto LError;
        }

    //Set things up according to command line parameters
    fSimulatedMode = clp.fSimulatedMode;
    v_rgrrobotisop2.SetTimeouts(clp.secHomePoseTimeout * 1000, clp.secSafePoseTimeout * 1000);
    v_rgrrobotisop2.SetPoseMode(clp.posemode);
    strPort.swap(clp.strPort);
    strDevOP2.swap(clp.strDevOP2);

    puts("\nRemote Gesture Robot Server for Robotis DARwin-OP2\n\nCtrl+C to exit\n");
    printf("Activity timeouts: home = %lu seconds, safe = %lu seconds\n",
            clp.secHomePoseTimeout,
            clp.secSafePoseTimeout);
    }

    //Make sure we can clean up when the app exits
    atexit(OnProcess_Exit);

    //Handle Control-C
    {
    struct sigaction sigactionNew;


    sigactionNew.sa_handler = OnSignal;
    sigemptyset(&sigactionNew.sa_mask);
    sigactionNew.sa_flags = 0;
    sigaction(SIGINT, &sigactionNew, NULL);
    }

    //Connect to the robot controller
    if (fSimulatedMode)
        {
        if (!v_rgrrobotisop2.OpenSimulated())
            {
            printf(APPNAME ": error: Unable to open robot in simulated mode\n");
            iRet = APPRET_CANT_OPEN_CM730;
            goto LError;
            }

        printf("Connected to simulated robot.\n");
        }
    else
        {
        if (!v_rgrrobotisop2.Open(strDevOP2.c_str()))
            {
            printf(APPNAME ": error: Failed to connect to Robotis DARwin-OP2 CM-730 controller on %s\n", strDevOP2.c_str());
            iRet = APPRET_CANT_OPEN_CM730;
            goto LError;
            }

        printf("Connected to Robotis DARwin-OP2 controller on %s.\n", strDevOP2.c_str());
        }


    //Start server and enter the main processing loop
    {
    errno_t en;
    std::string strClientName;
    std::vector<uint8_t> vecbRead;


    //Start server
    if ((en = server.Start(strPort.c_str())) != 0)
        {
        printf("Failed to start server: %s (%d)\n", strerror(en), en);
        iRet = APPRET_START_SERVER_FAILED;
        goto LError;
        }
    printf("Server ready at port %s\n", strPort.c_str());

    //Run main processing loop
    while (!v_fExit)
        {
        CServer::UpdateResult updateresult;
        bool fActivityTimedOut = false;


        //Update the robot state
        v_rgrrobotisop2.Update(&fActivityTimedOut);
        if (fActivityTimedOut)
            vecbRead.clear();

        //Do any server stuff needed
        if ((en = server.Update(&updateresult)) != 0)
            {
            printf("server.Update() failed: %s (%d)\n", strerror(en), en);
            iRet = APPRET_UPDATE_SERVER_FAILED;
            v_fExit = true;
            }
        else
            {
            switch (updateresult.result)
                {
            default:
            case CServer::UpdateResult::R_None:
                usleep(100);
                break;

            case CServer::UpdateResult::R_ClientConnected:
                printf("Client %s has connected.\n", updateresult.strClient.c_str());
                strClientName = updateresult.strClient;
                vecbRead.clear();
                v_rgrrobotisop2.SetPoseToHome();
                break;

            case CServer::UpdateResult::R_ClientDisconnected:
                printf("Client %s has disconnected.\n", strClientName.c_str());
                vecbRead.clear();
                v_rgrrobotisop2.SetPoseToSafe();
                break;

            case CServer::UpdateResult::R_ClientRead:
                //printf("Received %zu bytes from client\n", updateresult.vecb.size());
                vecbRead.insert(vecbRead.end(), updateresult.vecb.begin(), updateresult.vecb.end());
                while (vecbRead.size() >= sizeof(RGRP::MessageHeader))
                    {
                    RGRP::MessageHeader *pmessageheader = reinterpret_cast<RGRP::MessageHeader *>(vecbRead.data());
                    RGRP::MessageHeader messageheaderT;


                    //Have we received the entire header yet?
                     if (vecbRead.size() < sizeof(RGRP::MessageHeader))
                        break; //Nope

                    //Have we received the entire message yet?
                    messageheaderT = *pmessageheader;
                    messageheaderT.NToH();
                    if (vecbRead.size() < (sizeof(RGRP::MessageHeader) + messageheaderT.cb))
                        break; //Nope

                    //Verify the message is long enough for the specified command
                    if (vecbRead.size() < (sizeof(RGRP::MessageHeader) + RGRP::CbDataMinOfMessage((RGRP::MessageType)messageheaderT.messagetype)))
                        {
                        RGRP::ReplyStatus replystatus(RGRP::STATUS_SHORT_MESSAGE);


                        printf("Ignoring short message of type %d: message data is %zu bytes but must be at least %zu bytes\n",
                                messageheaderT.messagetype,
                                vecbRead.size() - sizeof(RGRP::MessageHeader),
                                RGRP::CbDataMinOfMessage((RGRP::MessageType)messageheaderT.messagetype));
                        server.Write(&replystatus, sizeof(replystatus));                        
                        }

                    //Process the message                    
                    pmessageheader->NToH();
                    v_rgrrobotisop2.ProcessMessage(pmessageheader, &server);

                    //Remove the message from the input buffer
                    {
                    std::vector<uint8_t>::iterator itBegin = vecbRead.begin();


                    vecbRead.erase(itBegin, itBegin + sizeof(RGRP::MessageHeader) + messageheaderT.cb);
                    }
                    } //while
                break;
                } //switch
            }
        }
    }

    puts("\nExiting...");

LError:
    server.Stop();
    if (v_rgrrobotisop2.FIsOpen())
        {
        //Not strictly necessary as CRobotisOP2 does this automatically on destruction
        //but this way we can print messages as we do it.
        puts("Moving robot to safe pose...");
        v_rgrrobotisop2.Close();
        puts("Movement complete.");
        }

    return (iRet);
}
