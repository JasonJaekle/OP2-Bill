import socket
import sys
import enum



class RemoteGestureRobot:
    """This class communicates with a TCP/IP server using the Remote Gesture Robot Protocol."""


    class Command(enum.IntEnum):
        NONE = 0 # Null command
        STOP = 1 # Stop all current movement and cancel all pending movement and open CMD_BEGINBATCH batches; pose is neither homed nor safed and servo torque is still enabled
        STOPEMERGENCY = 2 # Stop all current movement, disable torque on all servos, and cancel all pending movement and open CMD_BEGINBATCH batches; pose is neither homed nor safed and automatic pose homing/safing is disabled
        ENABLETORQUE = 3 # Turns on or off joint motor torque; the torque of joint motor is automatically turned on when the joint is moved (e.g., via CMD_LABAN, CMD_JOINT, CMD_POSEHOME, or CMD_POSESAFE)
        LABAN = 4 # Set limbs to the specified Laban position
        JOINT = 5 # Set joints to the specified angle
        BEGINBATCH = 6 # Begin a batch of Laban and joint updated, must be ended by a matching CMD_ENDBATCH; can be nested
        ENDBATCH = 7 # End and apply the batch started by CMD_BEGINBATCH
        POSEHOME = 8 # Sets the robot to the home pose (also cancels all open CMD_BEGINBATCH requests)
        POSESAFE = 9 # Sets the robot to the safe pose (also cancels all open CMD_BEGINBATCH requests)


    class Direction(enum.IntEnum):
        INPLACE = 0
        FORWARD = 1
        FORWARD_RIGHT = 2
        RIGHT = 3
        BACKWARD_RIGHT = 4
        BACKWARD = 5
        BACKWARD_LEFT = 6
        LEFT = 7
        FORWARD_LEFT = 8



    class Joint(enum.IntEnum):
        NONE = 0
        HEAD_PITCH = 1
        HEAD_YAW = 2
        SHOULDER_PITCH_L = 3
        SHOULDER_PITCH_R = 4
        SHOULDER_ROLL_L = 5
        SHOULDER_ROLL_R = 6
        ELBOW_L = 7
        ELBOW_R = 8



    class Level(enum.IntEnum):
        LOW = 0
        NORMAL = 1
        HIGH = 2



    class Limb(enum.IntEnum):
        NONE = 0
        ELBOW_L = 1
        ELBOW_R = 2
        WRIST_L = 3
        WRIST_R = 4






    def __init__(self):
        self.socketToServer = None


    def __del__(self):
        self.disconnect()


    def connect(self, server, port):
        self.socketToServer = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        socketaddressServer = (server, port)
        self.socketToServer.connect(socketaddressServer)



    def disconnect(self):
        if self.socketToServer != None:
            self.socketToServer.close()
            self.socketToServer = None



    def int16_to_bin(value):
        value = int(value)
        if value <= -32768:
            rgb = (0x80, 0x00)
        elif value >= 0x7fff:
            rgb = (0x7f, 0xff)
        else:
            if value < 0:
                value = 0x80000 + value
            rgb = ((value >> 8) & 0xff, value & 0xff) #Least significant byte first

        return (rgb)



    def uint16_to_bin(value):
        value = int(value)
        if value <= 0:
            rgb = (0, 0)
        elif (value > 0xffff):
            rgb = (0xff, 0xff)
        else:
            rgb = ((value >> 8) & 0xff, value & 0xff) #Least significant byte first

        return (rgb)



    def uint32_to_bin(value):
        value = int(value)
        if value <= 0:
            rgb = (0, 0, 0, 0)
        elif (value > 0xffffffff):
            rgb = (0xff, 0xff, 0xff, 0xff)
        else:
            rgb = ((value >> 24) & 0xff, (value >> 16) & 0xff, (value >> 8) & 0xff, value & 0xff) #Least significant byte first

        return (rgb)



    def to_command_header(command, cbData):
        message = [int(command), 0]
        message.extend(RemoteGestureRobot.uint16_to_bin(cbData))
        return message



    def to_timestamped_command_header(command, cbData, secStart):
        message = [int(command), 0]
        message.extend(RemoteGestureRobot.uint16_to_bin(cbData + 4))
        message.extend(RemoteGestureRobot.uint32_to_bin(int(secStart * 1000)))
        return message



    def send_command_home_servos(self):
        # print("send_command_home_servos")
        self.send_message(bytearray(RemoteGestureRobot.to_timestamped_command_header(RemoteGestureRobot.Command.POSEHOME, 0, 0)))



    def send_command_joint(self, joint, angle, msDuration):
        # print("send_command_joint")
        angle = int(angle * 32768.0 / 180.0)

        message = RemoteGestureRobot.to_timestamped_command_header(RemoteGestureRobot.Command.JOINT, 6, 0)
        message.extend((int(joint), 0))
        message.extend(RemoteGestureRobot.int16_to_bin(angle))
        message.extend(RemoteGestureRobot.uint16_to_bin(msDuration))
        self.send_message(bytearray(message))



    def send_command_laban(self, limb, direction, level, msDuration):
        # print("send_command_laban")
        message = RemoteGestureRobot.to_timestamped_command_header(RemoteGestureRobot.Command.LABAN, 6, 0)
        message.extend((int(limb), int(direction), int(level), 0))
        message.extend(RemoteGestureRobot.uint16_to_bin(msDuration))
        self.send_message(bytearray(message))



    def send_command_begin_batch(self):
        # print("send_command_begin_batch")
        self.send_message(bytearray(RemoteGestureRobot.to_timestamped_command_header(RemoteGestureRobot.Command.BEGIN_BATCH, 0, 0)))



    def send_command_end_batch(self):
        self.send_message(bytearray(RemoteGestureRobot.to_command_header(RemoteGestureRobot.Command.END_BATCH, 0)))



    def send_message(self, rgb):
        # print("Sending %d bytes, command %d" % (len(rgb), rgb[0]))
        self.socketToServer.sendall(rgb)

        # print("Waiting for reply");
        data = self.socketToServer.recv(16)

        # if data[-1] == 0xa:
        #    data = data[:-1]
        # print("Received %d bytes: \"%s\"" % (len(data), data.decode()))

