#pragma once
#include <stddef.h>
#include <stdint.h>



#pragma pack(push)
#pragma pack(1)

namespace RemoteGestureRobotProtocol
{


//Default TCP/IP port
extern const char *c_szPortDefault;
extern const wchar_t *c_wzPortDefault;
static const int c_portDefault = 5324;



//Message types
enum MessageType
{
    MT_NONE = 0,
    MT_REPLY_STATUS, //Returns the status of a command
    MT_CMD_STOPEMERGENCY, //Stop all current movement, disable joint motor torque, cancel all pending movement and open CMD_BEGINBATCH batches; pose is neither homed nor safed and automatic pose homing/safing is disabled
    MT_CMD_STOP, //Stop all current movement and cancel all pending movement and open CMD_BEGINBATCH batches; pose is neither homed nor safed and servo torque is still enabled
    MT_CMD_ENABLETORQUE, //Turns on or off joint motor torque; the torque of joint motor is automatically turned on when the joint is moved (e.g., via CMD_LABAN, CMD_JOINT, CMD_POSEHOME, or CMD_POSESAFE)
    MT_CMD_LABAN, //Set limbs to the specified Laban position
    MT_CMD_JOINT, //Set joints to the specified angle
    MT_CMD_BEGINBATCH, //Begin a batch of Laban and joint updated, must be ended by a matching CMD_ENDBATCH; can be nested
    MT_CMD_ENDBATCH, //End and apply the batch started by CMD_BEGINBATCH
    MT_CMD_POSEHOME, //Sets the robot to the home pose (also cancels all open CMD_BEGINBATCH requests)
    MT_CMD_POSESAFE, //Sets the robot to the safe pose (also cancels all open CMD_BEGINBATCH requests)

    //THE FOLLOWING MUST BE LAST
    MT_MAX
}; //enum MessageType



//Status values
enum Status
{
    STATUS_OK = 0, //No error
    STATUS_UNRECOGNIZED_MESSAGE, //Message type is not recognized
    STATUS_BAD_DATA, //Message data is not valid
    STATUS_SHORT_MESSAGE, //Message is too short for the message type
    STATUS_UNEXPECTED_MESSAGE, //Message is not valid at this time
}; //enum Status


//Remote robot joint for CMD_JOINT
//All joint angles are in the range -180 to +180.
enum Joint
{
    JOINT_NONE = 0,
    JOINT_HEAD_PITCH, //Head tilt ahead-back:  -90 = down, 0 = horizontal, 90 = up
    JOINT_HEAD_YAW, //Head pan:  -90 = left, 0 = forward, 90 = right
    JOINT_TORSO_YAW, //Torso pan:  -90 = left, 0 = forward, 90 = right
    JOINT_SHOULDER_PITCH_L, //Left shoulder pitch ahead-back:  -90 = back, 0 = down, 90 = forward, 180 = up
    JOINT_SHOULDER_PITCH_R, //Right shoulder pitch ahead-back:  -90 = back, 0 = down, 90 = forward, 180 = up
    JOINT_SHOULDER_ROLL_L, //Left shoulder roll left-right:  -90 = down, 0 = horizontal away from body, 90 = up
    JOINT_SHOULDER_ROLL_R, //Right shoulder roll left-right:  -90 = down, 0 = horizontal away from body, 90 = up
    JOINT_ELBOW_L, //Left elbow: -90 = hyperextended right angle, 0 = inline, 90 = closed right angle
    JOINT_ELBOW_R, //Right elbow: -90 = hyperextended right angle, 0 = inline, 90 = closed right angle
    JOINT_HIP_PITCH_L, //Left hip pitch ahead-back:  -90 = back, 0 = down, 90 = forward
    JOINT_HIP_PITCH_R, //Right hip pitch ahead-back:  -90 = back, 0 = down, 90 = forward
    JOINT_HIP_ROLL_L, //Left hip roll left-right:  -90 = down, 0 = level away from body, 90 = up
    JOINT_HIP_ROLL_R, //Right hip roll left-right:  -90 = down, 0 = level away from body, 90 = up
    JOINT_KNEE_L, //Left knee:  -90 = hyperextended right angle, 0 = inline, 90 = closed right angle
    JOINT_KNEE_R, //Right knee:  -90 = hyperextended right angle, 0 = inline, 90 = closed right angle
    JOINT_ANKLE_PITCH_L, //Left ankle tilt ahead-back:  -90 = extended, 0 = right angle to leg, 90 = closed
    JOINT_ANKLE_PITCH_R, //Right ankle tilt ahead-back:  -90 = extended, 0 = right angle to leg, 90 = closed
    JOINT_ANKLE_ROLL_L, //Left ankle tilt left-right:  -90 = right angle towards body center, 0 = right angle to leg, 90 = right angle away from body
    JOINT_ANKLE_ROLL_R, //Right ankle tilt left-right:  -90 = right angle towards body center, 0 = right angle to leg, 90 = right angle away from body

    //THE FOLLOWING MUST BE LAST
    JOINT_MAX
}; //enum Joint



//Remote robot limb for CMD_LABAN
enum Limb
{
    LIMB_NONE = 0, //No limb
    LIMB_ELBOW_L, //Left elbow
    LIMB_ELBOW_R, //Right elbow
    LIMB_WRIST_L, //Left wrist
    LIMB_WRIST_R, //Right wrist
    LIMB_KNEE_L, //Left knee
    LIMB_KNEE_R, //Right knee
    LIMB_ANKLE_L, //Left ankle
    LIMB_ANKLE_R, //Right ankle

    //THE FOLLOWING MUST BE LAST
    LIMB_MAX
}; //enum Limb



//Laban direction for CMD_LABAN
enum Direction
{
    DIRECTION_INPLACE = 0, //Over the base of the limb
    DIRECTION_FORWARD, //Ahead
    DIRECTION_FORWARD_RIGHT, //Ahead and right
    DIRECTION_RIGHT, //Right
    DIRECTION_BACKWARD_RIGHT, //Behind and right
    DIRECTION_BACKWARD, //Behind
    DIRECTION_BACKWARD_LEFT, //Behind and left
    DIRECTION_LEFT, //Left
    DIRECTION_FORWARD_LEFT, //Ahead and left

    //THE FOLLOWING MUST BE LAST
    DIRECTION_MAX
}; //enum Direction



//Laban level for CMD_LABAN
enum Level
{
    LEVEL_LOW = 0, //Below the normal level
    LEVEL_NORMAL, //At normal level
    LEVEL_HIGH, //Above the normal level

    //THE FOLLOWING MUST BE LAST
    LEVEL_MAX
}; //enum Level



//Count of milliseconds
typedef uint32_t MSec;



//Struct MessageHeader
//
//All messages must begin with this message which specifies the type of
//message and the size of data that follows.  This allows the receiver to
//properly convert a message from network to host byte order and ignore
//messages it does not understand.
struct MessageHeader
{
    uint8_t messagetype; //Type of this message(enum Command)
    uint8_t unusedCH; //Must be zero
    uint16_t cb; //Size of data that follows this header

    MessageHeader(void)
        :   messagetype(MT_NONE)
        ,   unusedCH(0)
        ,   cb(0)
    { }
    MessageHeader(MessageType messagetypeIn, uint16_t cbIn)
        :   messagetype((uint8_t)messagetypeIn)
        ,   unusedCH(0)
        ,   cb(cbIn)
    { }
    void HToN(void) { NToH(); }
    void NToH(void);
}; //struct MessageHeader



//Struct TimestampedMessageHeader
//
//Messages that should be acted upon at a certain time begin with this
//structure.  This allows the receiver to process timestamped messages without
//having to interpret the rest of the message.
//
//Note that the message body size (MessageHeader.cb field) includes the fields
//added by this structure but the cbIn TimestampedMessageHeader constructor
//parameter is only for the data that follows the TimestampedMessageHeader
//fields.  The TimestampedMessageHeader constructor automatically adds the
//additional size added by TimestampedMessageHeader.
//
//Timestamped messages interact with the "message clock" maintained by the
//robot which increments in monotonic real time.  The msecStart field of an
//incoming timestamped message is compared to the message clock.  If the
//msecStart field is greater than the message clock, the message is not acted
//upon until the message clock reaches that value.  If the msecStart field is
//less than or equal to the message clock, the message is acted upon
//immediately and the message clock is reset to the msecStart value.  Messages
//that should be acted upon immediately such for an interative "live update"
//mode will usually want to have msecStart set to 0.
//
//Timestamped messages (and CMD_ENDBATCH) are acted upon in the order
//received.  Thus if a newly received timestamped message's msecStart value is
//less than the msecStart value of a timestamped message ahead of it, the new
//timestamped message does not "jump the line"--the robot will process all
//timestamped messages received prior before acting on the new message.  This
//reduces the issue of network latency by allowing the sender to send movement
//messages ahead of time rather than waiting until the time a movement should
//occur and risking delaying the message to the robot and causing uneven or
//unsmooth movements.
//
//Timestamped messages received within an oustanding CMD_BEGINBATCH message
//all use the msecStart value of the outermost outstanding CMD_BEGINBATCH.
//The msecStart value of nested CMD_BEGINBATCH or other timestamped messages
//are ignored.
//
//Note that some messages like CMD_STOP and CMD_STOPEMERGENCY are acted upon
//immediately regardless of the message clock or timestamped message queue and
//cancels all pending timestamped (and batched) messages.
struct TimestampedMessageHeader : public MessageHeader
{
    uint32_t msecStart; //Timestamp at which this message should be acted upon

    TimestampedMessageHeader(void)
        :   MessageHeader(MT_NONE, sizeof(msecStart))
    { }
    TimestampedMessageHeader(MessageType messagetypeIn, uint16_t cbIn, MSec msecStartIn)
        :   MessageHeader(messagetypeIn, cbIn + sizeof(msecStart))
        ,   msecStart(msecStartIn)
    { }
    void HToN(void) { MessageHeader::HToN(); NToH(); }
    void NToH(void);
}; //struct TimestampedMessageHeader



//Struct CommandBeginBatch
//
//This message instructs the receiver to apply the following CMD_JOINT and
//CMD_LABAN messages atomically (all at once) until a matching CMD_ENDBATCH
//message is received.  CMD_BEGINBATCH messages can be "nested"--a
//CMD_ENDBATCH message closes a CMD_BEGINBATCH message and the batched
//messages are not acted upon until a CMD_ENDBATCH message closes the last
//outstanding CMD_BEGINBATCH message.
//
//Note that some messages such as CMD_STOP,CMD_POSEHOME, and CMD_POSESAFE
//immediately cancel all outstanding CMD_BEGINBATCH requests and discard the
//batched messages.
struct CommandBeginBatch : public TimestampedMessageHeader
{
    CommandBeginBatch(MSec msecStartIn)
        :   TimestampedMessageHeader(MT_CMD_BEGINBATCH, sizeof(CommandBeginBatch) - sizeof(TimestampedMessageHeader), msecStartIn)
    { }
    void HToN(void) { TimestampedMessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandBeginBatch



//Struct CommandEnableTorque
//
//Requests the specified joint's servo to apply or release torque.  When
//torque is released, the servo does not resist movement.  If a joint's torque is
//released and the joint is commanded to move (e.g., directly via CMD_JOINT or
//indirectly via CMD_POSEHOME) the joint's torque is automatically reapplied.
struct CommandEnableTorque : public TimestampedMessageHeader
{
    uint8_t joint; //Joint to modify; if JOINT_NONE, include all joints (enum Joint)
    uint8_t state; //0 to release torque, 1 to apply, any other value is reserved

    CommandEnableTorque(MSec msecStartIn)
        :   TimestampedMessageHeader(MT_CMD_ENABLETORQUE, sizeof(CommandEnableTorque) - sizeof(TimestampedMessageHeader), msecStartIn)
        ,   joint(0)
        ,   state(0)
    { }
    void HToN(void) { MessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandLaban



//Struct CommandEndBatch
//
//This message closes an outstanding CMD_BEGINBATCH message.  If there is no
//outstanding CMD_BEGINBATCH messages, an error is returned.  If there are no
//more outstanding CMD_BEGINBATCH messages, any batched messages are acted
//upon.
//
//This is not a timestamped messages but CMD_ENDBATCH is treated like one
//with the same timestamp as the corresponding CMD_BEGINBATCH message so that
//queued batch messages work properly.
struct CommandEndBatch : public MessageHeader
{
    CommandEndBatch(void)
        :   MessageHeader(MT_CMD_ENDBATCH, sizeof(CommandEndBatch) - sizeof(MessageHeader))
    { }
    void HToN(void) { MessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandEndBatch



//Struct CommandJoint
//
//Requests the robot to move a joint to the an angle over a duration.  The
//robot may modify or ignore the request as necessary to avoid collisions or
//if the robot does not support the specified joint or angle.
//
//See the declaration of MSec for how msecStart is handled.
struct CommandJoint : public TimestampedMessageHeader
{
    uint8_t joint; //Joint to be moved (enum Joint)
    uint8_t unused; //Must be zero
    int16_t angle; //Joint angle (-32768 - 32767, -32768 = -180 degrees, 0 = 0 degrees, 32768 = 180 degrees)
    uint16_t msDuration; //Duration of move (milliseconds)

    CommandJoint(MSec msecStartIn)
        :   TimestampedMessageHeader(MT_CMD_JOINT, sizeof(CommandJoint) - sizeof(TimestampedMessageHeader), msecStartIn)
        ,   joint(0)
        ,   unused(0)
        ,   angle(0)
        ,   msDuration(0)
    { }
    void HToN(void) { TimestampedMessageHeader::HToN(); NToH(); }
    void NToH(void);
}; //struct CommandJoint



//Struct CommandLaban
//
//Requests the robot to move a limb to the Laban position over a duration.
//The robot may modify or ignore the request as necessary to avoid collisions
//or if the robot does not support the specified position.
//
//See the declaration of MSec for how msecStart is handled.
struct CommandLaban : public TimestampedMessageHeader
{
    uint8_t limb; //Limb to be moved (enum Limb)
    uint8_t direction; //Laban direction (enum Direction)
    uint8_t level; //Laban level (enum Level)
    uint8_t unused; //Must be zero
    uint16_t msDuration; //Duration of move (milliseconds)

    CommandLaban(MSec msecStartIn)
        :   TimestampedMessageHeader(MT_CMD_LABAN, sizeof(CommandLaban) - sizeof(TimestampedMessageHeader), msecStartIn)
        ,   limb(0)
        ,   direction(0)
        ,   level(0)
        ,   unused(0)
        ,   msDuration(0)
    { }
    void HToN(void) { TimestampedMessageHeader::HToN(); NToH(); }
    void NToH(void);
}; //struct CommandLaban



//Struct CommandPoseHome
//
//Requests the robot move its joints to the "home" pose however that is
//defined by the robot.  This pose is generally a neutral position that the
//robot can maintain for an extended time but is ready to perform a gesture.
//For instance, the robot may be standing up with its arms down.  The robot
//generally does not change the joint motor torque states but the robot is
//free to do so as needed to move to the home pose.
//
//This message cancels any outstanding CMD_BEGINBATCH requests.
//
//See the declaration of MSec for how msecStart is handled.
struct CommandPoseHome : public TimestampedMessageHeader
{
    CommandPoseHome(MSec msecStartIn)
        :   TimestampedMessageHeader(MT_CMD_POSEHOME, sizeof(CommandPoseHome) - sizeof(TimestampedMessageHeader), msecStartIn)
    { }
    void HToN(void) { TimestampedMessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandPoseHome



//Struct CommandPoseSafe
//
//Requests the robot move its joints to the "safe" pose however that is
//defined by the robot.  This pose is generally a neutral position that the
//robot can maintained indefinitely with motor torque off.  The robot
//generally does not change the joint motor torque states but the robot is
//free to do so as needed to move to the safe pose.
//
//This message cancels any outstanding CMD_BEGINBATCH requests.
//
//See the declaration of MSec for how msecStart is handled.
struct CommandPoseSafe : public TimestampedMessageHeader
{
    CommandPoseSafe(MSec msecStartIn)
        :   TimestampedMessageHeader(MT_CMD_POSESAFE, sizeof(CommandPoseSafe) - sizeof(TimestampedMessageHeader), msecStartIn)
    { }
    void HToN(void) { TimestampedMessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandPoseSafe



//Struct CommandStop
//
//The robot halts moving immediately except as needed to prevent damage (such
//as to avoid falling over.)
//
//This message cancels any outstanding CMD_BEGINBATCH requests and does not
//change the message clock.
struct CommandStop : public MessageHeader
{
    CommandStop(void)
        :   MessageHeader(MT_CMD_STOP, sizeof(CommandStop) - sizeof(MessageHeader))
    { }
    void HToN(void) { MessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandStop



//Struct CommandStopEmergency
//
//The robot halts moving immediately and disables torque on all servos.
//Automatic pose homing/safing (if any) is disabled.
//
//WARNING: Robots limbs and parts may fall uncontrolled.  Upright robots may
//fall over.
//
//This message cancels any outstanding CMD_BEGINBATCH requests and does not
//change the message clock.
struct CommandStopEmergency : public MessageHeader
{
    CommandStopEmergency(void)
        :   MessageHeader(MT_CMD_STOPEMERGENCY, sizeof(CommandStopEmergency) - sizeof(MessageHeader))
    { }
    void HToN(void) { MessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandStopEmergency






//Struct ReplyStatus
//
//Returns the status of a command.
struct ReplyStatus : public MessageHeader
{
    uint8_t status; //Status of command (enum Status)


    ReplyStatus(Status status = STATUS_OK)
        :   MessageHeader(MT_REPLY_STATUS, sizeof(ReplyStatus) - sizeof(MessageHeader))
        ,   status((uint8_t)status)
    { }
    void HToN(void) { MessageHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct ReplyStatus






//Function FIsTimestampedMessage
//
//Returns whether the message type is a subclass of TimestampedMessageHeader.
//
//Argument:
//  MessageType messagetype  The message type to examine
//
//Return:
//  (Return)  true if message is a subclass of TimestampedMessageHeader,
//                false otherwise
bool FIsTimestampedMessage(MessageType messagetype);



//Function CbDataMinOfMessage
//
//Returns the minimum number of data bytes in a message.  This value is
//comparable to the MessageHeader.cb field so the returned value does not
//include the size of the MessageHeader but does include the size of fields
//added by TimestampedMessageHeader.
//
//Argument:
//  MessageType messagetype  The message type in question
//
//Return:
//  (Return)  Minimum number of bytes in a message of that type
size_t CbDataMinOfMessage(MessageType messagetype);

} //namespace RemoteGestureRobotProtocol

#pragma pack(pop)
