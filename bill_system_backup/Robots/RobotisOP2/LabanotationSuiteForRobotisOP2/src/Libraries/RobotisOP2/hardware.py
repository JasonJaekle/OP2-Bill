# --------------------------------------------------------------------------------------------
# Copyright (c) Microsoft Corporation. All rights reserved.
# Licensed under the MIT License.
# --------------------------------------------------------------------------------------------

import math

from collections import OrderedDict

from .remotegesturerobot import RemoteGestureRobot as RGR
from .RS30X import RS30XController
from .RS30X import RS30XParameter
from .RS30X import Logger

# -----------------------------------------------------------------------------
#
class OP2Hardware:
    """This class implements the hardware interface for a Robotis DARwin-OP2 robot
    communicating via the Remote Gesture Robot network protocol."""

    _self = None

    # -----------------------------------------------------------------------------
    #
    class JointEntry:
        """Contains the Remote Gesture Robot (RGR) information associated with a servo."""

        def __init__(self, joint = RGR.Joint.NONE, limb = RGR.Limb.NONE, inputMin = -180.0, inputMax = 180.0, angleOffset = 0.0, scaleAngle = 1.0):
            """Initialize self.

            Arguments:
            joint       - RGR Joint corresponding to the servo (RGR.Joint)
            limb        - RGR Limb corresponding to the servo (RGR.Limb)
            inputMin    - Input angle is wrapped if needed to be greather this minimum input angle (float degrees)
            inputMax    - Input angle is wrapped if needed to be less than this maximum input angle (float degrees)
            angleOffset - Amount to add to scaled servo angle to calculate RGR joint
                          angle (float degrees)
            scaleAngle  - Factor to scale servo angle in calculating RGR joint
                          angle (float)
            """

            self.limb = limb
            self.joint = joint
            self.inputMin = inputMin
            self.inputMax = inputMax
            self.scaleAngle = scaleAngle
            self.angleOffset = angleOffset


        def mapAngle(self, angle) -> float:
            """Returns the RGR joint angle for the specified servo angle.

            Arguments:
            angle    - Servo angle (float degrees)

            Returns:
            (return) - Remote Gesture Robot joint angle (float degrees)
            """

            # Wrap input angle if needed
            angle = float(angle)
            while angle < self.inputMin:
                angle = angle + 360.0
            while angle > self.inputMax:
                angle = angle - 360.0

            # Map input angle to RGR angle
            angle = angle * self.scaleAngle + self.angleOffset

            # Limit RGR angle if needed
            if angle < -180.0:
                angle = -180.0
            elif angle > 180.0:
                angle = 180.0

            return angle


    # -----------------------------------------------------------------------------
    #
    def __init__(self, op2):
        """Initialize self.

        Arguments:
        op2         - Parent robot handler object
        """

        if (op2 is None):
            print("ERROR in OP2Hardware.init(): op2 object expected.")

        self._self = self
        self.op2 = op2

        #self.port = "5324@localhost"
        self.port = "5324@192.168.0.135"
        self.remotegesturerobot = None

        self.jointMap = {
            'torso'     : OP2Hardware.JointEntry(),
            'neck'      : OP2Hardware.JointEntry(joint = RGR.Joint.HEAD_YAW,                                  inputMin = -180.0, inputMax = 180.0, scaleAngle =  1.0, angleOffset =   0.0),
            'head'      : OP2Hardware.JointEntry(joint = RGR.Joint.HEAD_PITCH,                                inputMin = -180.0, inputMax = 180.0, scaleAngle = -1.0, angleOffset =   0.0),
            'lshoulder' : OP2Hardware.JointEntry(joint = RGR.Joint.SHOULDER_PITCH_L,                          inputMin =  -90.0, inputMax = 270.0, scaleAngle =  1.0, angleOffset =   0.0),
            'larm'      : OP2Hardware.JointEntry(joint = RGR.Joint.SHOULDER_ROLL_L,  limb = RGR.Limb.ELBOW_L, inputMin = -180.0, inputMax = 180.0, scaleAngle = -1.0, angleOffset = -90.0),
            'lhand'     : OP2Hardware.JointEntry(joint = RGR.Joint.ELBOW_L,          limb = RGR.Limb.WRIST_L, inputMin = -180.0, inputMax = 180.0, scaleAngle = -1.0, angleOffset =   0.0),
            'rshoulder' : OP2Hardware.JointEntry(joint = RGR.Joint.SHOULDER_PITCH_R,                          inputMin = -270.0, inputMax =  90.0, scaleAngle = -1.0, angleOffset =   0.0),
            'rarm'      : OP2Hardware.JointEntry(joint = RGR.Joint.SHOULDER_ROLL_R,  limb = RGR.Limb.ELBOW_R, inputMin = -180.0, inputMax = 180.0, scaleAngle = -1.0, angleOffset = -90.0),
            'rhand'     : OP2Hardware.JointEntry(joint = RGR.Joint.ELBOW_R,          limb = RGR.Limb.WRIST_R, inputMin = -180.0, inputMax = 180.0, scaleAngle = -1.0, angleOffset =   0.0),
            }


        # Adjust servo duration times to eliminate gaps between move commands
        # and get a smoother more continuous gesture
        self.servoTimingAdjustment = 70.0


    # -----------------------------------------------------------------------------
    #
    def connect(self, port):
        """Connect to the hardware at the specified port.

        Arguments:
        port - Port specification of the form 'tcpip_port@tcpip_host' (string)
        """

        rgstr = port.split('@')
        tcpipport = rgstr[0]
        tcpipserver = rgstr[1]
        print("op2: connecting to server %s at port %s...'" % (tcpipserver, tcpipport))
        self.op2.sendMessage({
                'msgType': "hardware", 
                'hardware': { "info": 'connecting to server "' + tcpipserver + '" at port ' + tcpipport }
                })
        self.setPort(port)

        self.disconnect(False)

        try:
            self.remotegesturerobot = RGR()
            self.remotegesturerobot.connect(tcpipserver, int(tcpipport))

            self.resetToDefaultPositions()

            self.op2.sendMessage({
                    'msgType': "hardware", 
                    'hardware': { "status": 'connected' }
                    })

        except Exception as e:
            print("op2.connect() exception: ", e)
            self.op2.sendMessage({
                    'msgType': "hardware", 
                    'hardware': {
                        "status": 'disconnected',
                        "error": str(e)
                        }
                    })


    # -----------------------------------------------------------------------------
    #
    def connected(self) -> bool:
        """Returns whether we are connected to the hardware.

        Returns:
        (return) - True if connected, False otherwise (bool)
        """

        if (self.remotegesturerobot is None):
            return False

        return True


    # -----------------------------------------------------------------------------
    #
    def disconnect(self, sendStatus = True):
        """Disconnect from the hardware.

        Arguments:
        sendStatus - If True, sends a status message to the frontend UI (bool)"""

        if (sendStatus):
            print("op2: disconnecting from port '" + str(self.port) + "'...")

        if (self.remotegesturerobot is not None):
            self.remotegesturerobot.disconnect()

            self.remotegesturerobot = None

        if (sendStatus):
            self.op2.sendMessage({
                    'msgType': "hardware", 
                    'hardware': { "status": 'disconnected' }
                    })


    # -----------------------------------------------------------------------------
    #
    def executeCommand(self, data):
        """Executes a command.

        Arguments:
        data  - A dictionary containing the command and any arguments.  The key
               'command' specifies the command.  The value of the 'command' key
               and the name of the argument keys (if any) are:
               'connect'    - Connect to hardware.
                              Arguments are:
                              'port'  - The TCP/IP port and host name of the
                                        Remote Gesture Robot server in the form
                                        'port@host'

               'disconnect' - Disconnect from the hardware
               'setServoTimingAdjustment'
                            - Sets the adjustment to the duration of individual
                              servo movement commands.
                              Arguments are:
                              'servoTimingAdjustment'
                                      - The amount to add (milliseconds)
        """

        command = data['command']

        if (command == 'connect'):
            self.connect(data['port'])
        elif (command == 'disconnect'):
            self.disconnect()
        elif (command == 'setServoTimingAdjustment'):
            servoTimingAdjustment = data['servoTimingAdjustment']
            self.setServoTimingAdjustment(servoTimingAdjustment)


    # -----------------------------------------------------------------------------
    #
    def getPort(self) -> str:
        """Return the string specifying the port to the hardware.

        Returns:
        (return) - Port specification (string)
        """

        return self.port


    # -----------------------------------------------------------------------------
    #
    def getServoTimingAdjustment(self):
        """Returns the milliseconds added to individual servo movement durations
        to compensate for any latency in commanding the servos.

        Returns:
        (return) - Amount added to servo movements (int milliseconds)
        """

        return self.servoTimingAdjustment


    # -----------------------------------------------------------------------------
    #
    def resetToDefaultPositions(self):
        """Commands the hardware to reset all servos to their default positions."""

        if (self.remotegesturerobot is None):
            return

        self.remotegesturerobot.send_command_home_servos()


    # -----------------------------------------------------------------------------
    #
    def setManualServo(self, key, target, duration):
        """Commands a servo to move to a position over a duration.

        Arguments:
        key         - the servo name from one of the following (string):
                      'torso'     - rotation of the waist
                      'neck'      - yaw of the head
                      'head'      - pitch of the head
                      'lshoulder' - pitch of the left shoulder
                      'larm'      - roll of the left arm
                      'lhand'     - bend of the left wrist
                      'rshoulder' - pitch of the right shoulder
                      'rarm'      - roll of the right arm
                      'rhand'     - bend of the right wrist
        target      - the servo position (float radians)
        duration    - the duration of the movement (float seconds)"""

        if (self.remotegesturerobot is None):
            return

        #
        # map servo to joint
        if (not key in self.jointMap):
            print("op2: hardware.setManualServo(): unknown joint '" + key + "'.")
            return

        servoEntry = self.jointMap[key]
        if not servoEntry.joint == RGR.Joint.NONE:
            target = math.degrees(target)

            #
            # map target angle to remote gesture robot angle
            degrees = servoEntry.mapAngle(target)
            # print("key = %s, target = %f deg, rgr = %f" % (key, target, degrees))

            #
            # adjust timing...
            msDuration = (duration * 1000.0) + self.servoTimingAdjustment

            self.remotegesturerobot.send_command_joint(servoEntry.joint, degrees, int(msDuration + 0.5))


    # -----------------------------------------------------------------------------
    #
    def setPort(self, port):
        """Sets the string specifying the port to the Remote Gesture Robot server.

        Arguments:
        port - Port specification of the form 'tcpip_port@tcpip_hostname' (string)
        """

        self.port = port


    # -----------------------------------------------------------------------------
    #
    def setServoTimingAdjustment(self, servoTimingAdjustment, sendStatus = True):
        """Sets the milliseconds added to individual servo movement durations to
        compensate for any latency in commanding the servos.

        Arguments:
        servoTimingAdjustment
                    - Amount to add to servo movement durations (int milliseconds)
        sendStatus  - If true, updates the frontend UI (bool)
        """

        self.servoTimingAdjustment = servoTimingAdjustment

        if sendStatus:
            self.op2.sendMessage({
                    'msgType': "hardware", 
                    'hardware': { "servoTimingAdjustment": self.servoTimingAdjustment }
                    })


    # -----------------------------------------------------------------------------
    #
    def setWheelInfo(self, lwheel, rwheel):
        pass

