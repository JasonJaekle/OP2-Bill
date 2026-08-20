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
enum Command
{
    CMD_NONE = 0,
    CMD_STOPEMERGENCY, //Stop all current movement, disable joint motor torque, cancel all pending movement and open CMD_BEGINBATCH batches; pose is neither homed nor safed and automatic pose homing/safing is disabled
    CMD_STOP, //Stop all current movement and cancel all pending movement and open CMD_BEGINBATCH batches; pose is neither homed nor safed and servo torque is still enabled
    CMD_ENABLETORQUE, //Turns on or off joint motor torque; the torque of joint motor is automatically turned on when the joint is moved (e.g., via CMD_LABAN, CMD_JOINT, CMD_POSEHOME, or CMD_POSESAFE)
    CMD_LABAN, //Set limbs to the specified Laban position
    CMD_JOINT, //Set joints to the specified angle
    CMD_BEGINBATCH, //Begin a batch of Laban and joint updated, must be ended by a matching CMD_ENDBATCH; can be nested
    CMD_ENDBATCH, //End and apply the batch started by CMD_BEGINBATCH
    CMD_POSEHOME, //Sets the robot to the home pose (also cancels all open CMD_BEGINBATCH requests)
    CMD_POSESAFE, //Sets the robot to the safe pose (also cancels all open CMD_BEGINBATCH requests)

    //THE FOLLOWING MUST BE LAST
    CMD_MAX
}; //enum Command



//Remote robot joint for CMD_JOINT
enum Joint
{
    JOINT_NONE = 0,
    JOINT_HEAD_PITCH, //Angle range -90 - 90 degrees, -90 = up, 0 = horizontal, 90 = down
    JOINT_HEAD_YAW, //Angle range -180 - 180 degreees, -90 = left, 0 = forward, 90 = right
    JOINT_SHOULDER_PITCH_L, //Angle range 0 - 360 degrees, 0 = straight down, 90 = forward
    JOINT_SHOULDER_PITCH_R, //Angle ange 0 - 360 degrees, 0 = straight down, 90 = forward
    JOINT_SHOULDER_ROLL_L, //Nominal angle range -90 - 90 degrees, -90 = up, 0 = horizontal, 90 = down
    JOINT_SHOULDER_ROLL_R, //Nominal angle range -90 - 90 degrees, -90 = up, 0 = horizontal, 90 = down
    JOINT_ELBOW_L, //Nominal angle range -90 - 90 degrees, -90 = hyperextended 90 degrees, 0 = inline, 90 = closed 90 degrees
    JOINT_ELBOW_R, //Nominal angle range -90 - 90 degrees, -90 = hyperextended 90 degrees, 0 = inline, 90 = closed 90 degrees

    //THE FOLLOWING MUST BE LAST
    JOINT_MAX
}; //enum Joint



//Remote robot limb for CMD_LABAN
enum Limb
{
    LIMB_NONE = 0,
    LIMB_ELBOW_L,
    LIMB_ELBOW_R,
    LIMB_WRIST_L,
    LIMB_WRIST_R,

    //THE FOLLOWING MUST BE LAST
    LIMB_MAX
}; //enum Limb



//Laban direction for CMD_LABAN
enum Direction
{
    DIRECTION_INPLACE = 0,
    DIRECTION_FORWARD,
    DIRECTION_FORWARD_RIGHT,
    DIRECTION_RIGHT,
    DIRECTION_BACKWARD_RIGHT,
    DIRECTION_BACKWARD,
    DIRECTION_BACKWARD_LEFT,
    DIRECTION_LEFT,
    DIRECTION_FORWARD_LEFT,

    //THE FOLLOWING MUST BE LAST
    DIRECTION_MAX
}; //enum Direction



//Laban level for CMD_LABAN
enum Level
{
    LEVEL_LOW = 0,
    LEVEL_NORMAL,
    LEVEL_HIGH,

    //THE FOLLOWING MUST BE LAST
    LEVEL_MAX
}; //enum Level



//Count of milliseconds
typedef uint32_t MSec; //Milliseconds



//Struct CommandHeader
//
//All messages must begin with this message which specifies the type of
//message and the size of data that follows.  This allows the receiver to
//properly convert a message from network to host byte order and ignore
//messages it does not understand.
struct CommandHeader
{
    uint8_t command; //Command type of this record (enum Command)
    uint8_t unusedCH; //Must be zero
    uint16_t cb; //Size of data that follows this header

    CommandHeader(void)
        :   command(CMD_NONE)
        ,   unusedCH(0)
        ,   cb(0)
    { }
    CommandHeader(Command commandIn, uint16_t cbIn)
        :   command((uint8_t)commandIn)
        ,   unusedCH(0)
        ,   cb(cbIn)
    { }
    void HToN(void) { NToH(); }
    void NToH(void);
}; //struct CommandHeader



//Struct TimestampedCommandHeader
//
//Messages that should be acted upon at a certain time begin with this
//structure.  This allows the receiver to process timestamped messages without
//having to interpret the rest of the message.
//
//Note that the message body size (CommandHeader.cb field) includes the fields
//added by this structure but the cbIn TimestampedCommandHeader constructor
//parameter is only for the data that follows the TimestampedCommandHeader
//fields.  The TimestampedCommandHeader constructor automatically adds the
//additional size added by TimestampedCommandHeader.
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
struct TimestampedCommandHeader : public CommandHeader
{
    uint32_t msecStart; //Timestamp at which this message should be acted upon

    TimestampedCommandHeader(void)
        :   CommandHeader(CMD_NONE, sizeof(msecStart))
    { }
    TimestampedCommandHeader(Command commandIn, uint16_t cbIn, MSec msecStartIn)
        :   CommandHeader(commandIn, cbIn + sizeof(msecStart))
        ,   msecStart(msecStartIn)
    { }
    void HToN(void) { CommandHeader::HToN(); NToH(); }
    void NToH(void);
}; //struct TimestampedCommandHeader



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
struct CommandBeginBatch : public TimestampedCommandHeader
{
    CommandBeginBatch(MSec msecStartIn)
        :   TimestampedCommandHeader(CMD_BEGINBATCH, sizeof(CommandBeginBatch) - sizeof(TimestampedCommandHeader), msecStartIn)
    { }
    void HToN(void) { TimestampedCommandHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandBeginBatch



//Struct CommandEnableTorque
//
//Requests the specified joint's servo to apply or release torque.  Usually
//when torque is released, the servo does not resist movement.  If joint's torque is
//released and the joint is commanded to move (e.g., directly via CMD_JOINT or
//indirectly via CMD_POSEHOME) the joint's torque is automatically reapplied.
struct CommandEnableTorque : public TimestampedCommandHeader
{
    uint8_t joint; //Joint to modify; if JOINT_NONE, include all joints (enum Joint)
    uint8_t state; //0 to release torque, 1 to apply, any other value is reserved

    CommandEnableTorque(MSec msecStartIn)
        :   TimestampedCommandHeader(CMD_ENABLETORQUE, sizeof(CommandEnableTorque) - sizeof(TimestampedCommandHeader), msecStartIn)
        ,   joint(0)
        ,   state(0)
    { }
    void HToN(void) { CommandHeader::HToN(); NToH(); }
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
struct CommandEndBatch : public CommandHeader
{
    CommandEndBatch(void)
        :   CommandHeader(CMD_ENDBATCH, sizeof(CommandEndBatch) - sizeof(CommandHeader))
    { }
    void HToN(void) { CommandHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandEndBatch



//Struct CommandJoint
//
//Requests the robot to move a joint to the an angle over a duration.  The
//robot may modify or ignore the request as necessary to avoid collisions or
//if the robot does not support the specified joint or angle.
//
//See the declaration of MSec for how msecStart is handled.
struct CommandJoint : public TimestampedCommandHeader
{
    uint8_t joint; //Joint to be moved (enum Joint)
    uint8_t unused; //Must be zero
    int16_t angle; //Joint angle (-32768 - 32767, -32768 = -180 degrees, 0 = 0 degrees, 32768 = 180 degrees)
    uint16_t msDuration; //Duration of move (milliseconds)

    CommandJoint(MSec msecStartIn)
        :   TimestampedCommandHeader(CMD_JOINT, sizeof(CommandJoint) - sizeof(TimestampedCommandHeader), msecStartIn)
        ,   joint(0)
        ,   unused(0)
        ,   angle(0)
        ,   msDuration(0)
    { }
    void HToN(void) { TimestampedCommandHeader::HToN(); NToH(); }
    void NToH(void);
}; //struct CommandJoint



//Struct CommandLaban
//
//Requests the robot to move a limb to the Laban position over a duration.
//The robot may modify or ignore the request as necessary to avoid collisions
//or if the robot does not support the specified position.
//
//See the declaration of MSec for how msecStart is handled.
struct CommandLaban : public TimestampedCommandHeader
{
    uint8_t limb; //Limb to be moved (enum Limb)
    uint8_t direction; //Laban direction (enum Direction)
    uint8_t level; //Laban level (enum Level)
    uint8_t unused; //Must be zero
    uint16_t msDuration; //Duration of move (milliseconds)

    CommandLaban(MSec msecStartIn)
        :   TimestampedCommandHeader(CMD_LABAN, sizeof(CommandLaban) - sizeof(TimestampedCommandHeader), msecStartIn)
        ,   limb(0)
        ,   direction(0)
        ,   level(0)
        ,   unused(0)
        ,   msDuration(0)
    { }
    void HToN(void) { TimestampedCommandHeader::HToN(); NToH(); }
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
struct CommandPoseHome : public TimestampedCommandHeader
{
    CommandPoseHome(MSec msecStartIn)
        :   TimestampedCommandHeader(CMD_POSEHOME, sizeof(CommandPoseHome) - sizeof(TimestampedCommandHeader), msecStartIn)
    { }
    void HToN(void) { TimestampedCommandHeader::HToN(); NToH(); }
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
struct CommandPoseSafe : public TimestampedCommandHeader
{
    CommandPoseSafe(MSec msecStartIn)
        :   TimestampedCommandHeader(CMD_POSESAFE, sizeof(CommandPoseSafe) - sizeof(TimestampedCommandHeader), msecStartIn)
    { }
    void HToN(void) { TimestampedCommandHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandPoseSafe



//Struct CommandStop
//
//The robot halts moving immediately except as needed to prevent damage (such
//as to avoid falling over.)
//
//This message cancels any outstanding CMD_BEGINBATCH requests and does not
//change the message clock.
struct CommandStop : public CommandHeader
{
    CommandStop(void)
        :   CommandHeader(CMD_STOP, sizeof(CommandEndBatch) - sizeof(CommandHeader))
    { }
    void HToN(void) { CommandHeader::HToN(); NToH(); }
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
struct CommandStopEmergency : public CommandHeader
{
    CommandStopEmergency(void)
        :   CommandHeader(CMD_STOPEMERGENCY, sizeof(CommandEndBatch) - sizeof(CommandHeader))
    { }
    void HToN(void) { CommandHeader::HToN(); NToH(); }
    void NToH(void) { }
}; //struct CommandStopEmergency






//Function FIsTimestampedMessage
//
//Returns whether the message type is a subclass of TimestampedCommandHeader.
//
//Argument:
//  Command command  The message type to examine
//
//Return:
//  (Return)  true if message is a subclass of TimestampedCommandHeader,
//                false otherwise
bool FIsTimestampedMessage(Command command);



//Function CbMinOfMessage
//
//Returns the minimum number of data bytes in a message.  This value is
//comparable to the CommandHeader.cb field so the returned value does not
//include the size of the CommandHeader but does include the size of fields
//added by TimestampedCommandHeader.
//
//Argument:
//  Command command  The message type in question
//
//Return:
//  (Return)  Minimum number of bytes in a message of that type
size_t CbMinOfMessage(Command command);

} //namespace RemoteGestureRobotProtocol

#pragma pack(pop)
