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
        :   cbMin(cbTotal - sizeof(MessageHeader))
        ,   fIsTimestamped(fIsTimestampedIn)
    { }

    template <typename T>
        static MessageInfo Init(bool fIsTimestamped)
        {
            return (MessageInfo(sizeof(T), fIsTimestamped)); 
        }
}; //typedef struct MessageInfo



static const MessageInfo c_mpcommandmessageinfo[(int)MT_MAX] =
{
    MessageInfo::Init<MessageHeader>(false),        //MT_CMD_NONE
    MessageInfo::Init<CommandStop>(false),          //MT_CMD_STOP
    MessageInfo::Init<CommandStopEmergency>(false), //MT_CMD_STOPEMERGENCY
    MessageInfo::Init<CommandEnableTorque>(true),   //MT_CMD_ENABLETORQUE
    MessageInfo::Init<CommandLaban>(true),          //MT_CMD_LABAN
    MessageInfo::Init<CommandJoint>(true),          //MT_CMD_JOINT
    MessageInfo::Init<CommandBeginBatch>(true),     //MT_CMD_BEGINBATCH
    MessageInfo::Init<CommandEndBatch>(false),      //MT_CMD_ENDBATCH
    MessageInfo::Init<CommandPoseHome>(true),       //MT_CMD_POSEHOME
    MessageInfo::Init<CommandPoseSafe>(true),       //MT_CMD_POSESAFE
    MessageInfo::Init<ReplyStatus>(true),           //MT_REPLY_STATUS
};






size_t CbMinOfMessage(MessageType messagetype)
{
    return (c_mpcommandmessageinfo[(int)messagetype].cbMin);
}



bool FIsTimestampedMessage(MessageType messagetype)
{
    return (c_mpcommandmessageinfo[(int)messagetype].fIsTimestamped);
}



MSec NToH(MSec msec)
{
    return (ntohl(msec));
}



void MessageHeader::NToH(void)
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



void TimestampedMessageHeader::NToH(void)
{
    msecStart = htonl(msecStart);
}


} //namespace RemoteGestureRobotProtocol

