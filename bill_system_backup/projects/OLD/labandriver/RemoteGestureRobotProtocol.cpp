#include "stdafx.h"
#include "RemoteGestureRobotProtocol.h"

#ifdef _WIN32
#include <WinSock2.h>
#else
#include <arpa/inet.h>
#endif//_WIN32



namespace RemoteGestureRobotProtocol
{


//Default TCP/IP port
const char *c_szPortDefault = "5324";
const wchar_t *c_wzPortDefault = L"5324";


struct MessageInfo
{
    size_t cbMin; //Minimum number of bytes
    bool fIsTimestamped; //True if the message derives from TimestampedCommandHeader

    MessageInfo(size_t cbTotal, bool fIsTimestampedIn)
        :   cbMin(cbTotal - sizeof(CommandHeader))
        ,   fIsTimestamped(fIsTimestampedIn)
    { }

    template <typename T>
        static MessageInfo Init(bool fIsTimestamped)
        {
            return (MessageInfo(sizeof(T), fIsTimestamped)); 
        }
}; //typedef struct MessageInfo



static const MessageInfo c_mpcommandmessageinfo[(int)CMD_MAX] =
{
    MessageInfo::Init<CommandHeader>(false),        //CMD_NONE
    MessageInfo::Init<CommandStop>(false),          //CMD_STOP
    MessageInfo::Init<CommandStopEmergency>(false), //CMD_STOPEMERGENCY
    MessageInfo::Init<CommandEnableTorque>(true),   //CMD_ENABLETORQUE
    MessageInfo::Init<CommandLaban>(true),          //CMD_LABAN
    MessageInfo::Init<CommandJoint>(true),          //CMD_JOINT
    MessageInfo::Init<CommandBeginBatch>(true),     //CMD_BEGINBATCH
    MessageInfo::Init<CommandEndBatch>(false),      //CMD_ENDBATCH
    MessageInfo::Init<CommandPoseHome>(true),       //CMD_POSEHOME
    MessageInfo::Init<CommandPoseSafe>(true),       //CMD_POSESAFE
};






size_t CbMinOfMessage(Command command)
{
    return (c_mpcommandmessageinfo[(int)command].cbMin);
}



bool FIsTimestampedMessage(Command command)
{
    return (c_mpcommandmessageinfo[(int)command].fIsTimestamped);
}



MSec NToH(MSec msec)
{
    return (ntohl(msec));
}



void CommandHeader::NToH(void)
{
    cb = htons(cb);
}



void CommandJoint::NToH(void)
{
    angle = htons(angle);
    msDuration = htons(msDuration);
}



void CommandLaban::NToH(void)
{
    msDuration = htons(msDuration);
}



void TimestampedCommandHeader::NToH(void)
{
    msecStart = htonl(msecStart);
}


} //namespace RemoteGestureRobotProtocol

