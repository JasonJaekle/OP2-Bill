import argparse
import collections
import json
import os
import sys



class Direction:
    RIGHT = 0
    RIGHT_FORWARD = 1
    FORWARD = 2
    LEFT_FORWARD = 3
    LEFT = 4
    LEFT_BACKWARD = 5
    BACKWARD = 6
    RIGHT_BACKWARD = 7
    PLACE = 8

    c_mpstrdirection = {
        'right': RIGHT,
        'right forward' : RIGHT_FORWARD,
        'forward' : FORWARD,
        'right backward' : RIGHT_BACKWARD,
        'left forward' : LEFT_FORWARD,
        'left': LEFT,
        'left backward' : LEFT_BACKWARD,
        'backward' : BACKWARD,
        'place' : PLACE
    }
    c_mpdirectionstr = {
        RIGHT : 'right',
        RIGHT_FORWARD : 'right forward',
        FORWARD : 'forward',
        RIGHT_BACKWARD : 'right backward',
        LEFT_FORWARD : 'left forward',
        LEFT : 'left',
        LEFT_BACKWARD : 'left backward',
        BACKWARD : 'backward',
        PLACE : 'place'
    }

    def FromStr(str):
        return __class__.c_mpstrdirection[str.lower()]

    def ToStr(direction):
        return __class__.c_mpdirectionstr[direction]



class Level:
    LOW = 0
    MIDDLE = 1
    HIGH = 2

    c_mpstrlevel = {
        'low': LOW,
        'middle' : MIDDLE,
        'normal' : MIDDLE,
        'high' : HIGH
    }
    c_mplevelstr = {
        LOW : 'low',
        MIDDLE : 'middle',
        HIGH : 'high'
    }

    def FromStr(str):
        return __class__.c_mpstrlevel[str.lower()]

    def ToStr(level):
        return __class__.c_mplevelstr[level]



class Part:
    ELBOW_LEFT = 0
    ELBOW_RIGHT = 1
    WRIST_LEFT = 2
    WRIST_RIGHT = 3

    c_mpstrpart = {
        'left elbow' : ELBOW_LEFT,
        'right elbow' : ELBOW_RIGHT,
        'left wrist' : WRIST_LEFT,
        'right wrist' : WRIST_RIGHT
        }

    def FromStr(str):
        return __class__.c_mpstrpart[str.lower()]



class LabanPosition:
    def __init__(self, direction = Direction.PLACE, level = Level.MIDDLE):
        self.direction = direction
        self.level = level


    def __str__(self):
        return ("{direction = '" + Direction.ToStr(self.direction) + "', level = '" + Level.ToStr(self.level) + "'}")


class TimePosition:
    def __init__(self, direction = Direction.PLACE, level = Level.MIDDLE, msTime = -1):
        self.ms = msTime # Timestamp or duration (milliseconds)
        self.position = LabanPosition(direction, level)


    def __str__(self):
        return ("{ms = " + str(self.ms) + ", position = " + str(self.position) + "}")

    def __repr__(self):
        return ("{ms = " + str(self.ms) + ", position = " + str(self.position) + "}")


class SDFrame:
    def __init__(self, msTime = 0, mpparttimeposition = {}):
        self.msTime = msTime # Timestamp of when these actions start (milliseconds)
        self.mpparttimeposition = mpparttimeposition # Mapping from Part to TimePosition; TimePosition specifies the final position and how long it takes to get there


def GetFullPath(filepath):
    if os.path.isabs(filepath):
        return filepath
    else:
        return os.path.join(os.getcwd(), filepath)



class PartState:
    def __init__(self, direction = Direction.PLACE, level = Level.LOW):
        self.rgframe = [] # Calculated movement frames
        self.msTime = -1 # If >= 0, time when movement starts
        self.direction = direction # Target direction
        self.level = level # Target level

    def StoreMovement(self, msTimeEnd):
        self.rgframe.append([self.msTime, TimePosition(msTime = msTimeEnd - self.msTime, direction = self.direction, level = self.level)])
        self.msTime = -1


def ConvertPartToSDFormat(msTime, frame, strPart, partstate):
    if strPart not in frame:
        # Part is not moving now--if it was moving, store movement
        if (partstate.msTime >= 0):
            partstate.StoreMovement(msTime)
    else:
        position = frame[strPart]
        direction = Direction.FromStr(position[0])
        level = Level.FromStr(position[1])
        if (partstate.msTime < 0):
            # Part not moving, start movement
            partstate.msTime = msTime
            partstate.direction = direction
            partstate.level = level
        elif (partstate.direction != direction) or (partstate.level != level):
            # Part was moving in a different direction; store movement that was active
            partstate.StoreMovement(msTime)

            # Start new movement
            partstate.msTime = msTime
            partstate.direction = direction
            partstate.level = level


def ConvertToSDFormat(jsonInput):
    mppartstate = {
        'left elbow' : PartState(),
        'right elbow' : PartState(),
        'left wrist' : PartState(),
        'right wrist' : PartState()
        }

    # Set initial positions
    for key in mppartstate.keys():
        mppartstate[key].rgframe.append([0, TimePosition(msTime = 0, direction=Direction.PLACE, level=Level.LOW)])

    # Convert script to start-duration format for each body part
    starttimePrev = 0
    for frame in jsonInput.values():
        starttime = int(frame['start time'][0])
        duration = int(frame['duration'][0])

        if duration < 0:
            # End of script, terminate any active movements
            for key in mppartstate.keys():
                partstate = mppartstate[key]
                if partstate.msTime >= 0:
                    partstate.StoreMovement(starttime)
            break

        for strPart in mppartstate.keys():
            ConvertPartToSDFormat(starttime, frame, strPart, mppartstate[strPart])

    print("Right elbow:")
    for frame in mppartstate['right elbow'].rgframe:
        print("    ", frame)

    # Merge individual part start-duration scripts into a single SD script
    msTime = sys.maxsize # Timestamp of new frame being constructed (milliseconds)
    rgsdframe = [] # Array of start-duration frames
    mpparttimeposition = {} # Mapping from part to it's duration and position in the new frame
    mppartiframe = {} # Mapping from part to it's current frame index
    for key in mppartstate.keys():
        mppartiframe[key] = 0

    # If we don't have the timestamp of the new frame (because it's the first frame
    # or every part movement started in the last frame) find the next timestamp
    if msTime == sys.maxsize:
        for strPart in mppartstate.keys():
            partstate = mppartstate[strPart]
            iframe = mppartiframe[strPart]
            if iframe < len(partstate.rgframe):
                framePart = partstate.rgframe[iframe]
                msTimePart = framePart[0]
                if msTimePart < msTime:
                    msTime = msTimePart

    while True:
        if msTime == sys.maxsize:
            break # Every frame of every part has been processed--we're done

        msTimeNext = sys.maxsize # Timestamp of the next frame to construct

        # Add entries for parts that have frames starting at this timestmp to the new frame
        for strPart in mppartstate.keys():
            partstate = mppartstate[strPart]
            iframe = mppartiframe[strPart]
            if iframe < len(partstate.rgframe):
                # Part has entries left
                framePart = partstate.rgframe[iframe]
                msTimePart = framePart[0]
                if msTimePart <= msTime:
                    # This entry should be part of the new frame
                    mpparttimeposition[strPart] = framePart[1]
                    iframe = iframe + 1
                    mppartiframe[strPart] = iframe;
                    if iframe < len(partstate.rgframe):
                        msTimePart = partstate.rgframe[iframe][0]
                    else:
                        msTimePart = sys.maxsize

                if msTimePart < msTimeNext:
                    msTimeNext = msTimePart # Next nearest timestamp

        # Append frame to array
        rgsdframe.append(SDFrame(msTime, mpparttimeposition))
        mpparttimeposition = {}

        # Advance to next timestamp
        msTime = msTimeNext


    return rgsdframe


if __name__ == '__main__':
    pathInput = ""
    pathOutput = "script.inop2"

    # Get input and output filenames
    parser = argparse.ArgumentParser(description='Labanotation JSON script to OP2 command list')

    parser.add_argument('--inputfile', help='Labanotation JSON script input file')
    parser.add_argument('--outputfile', help='output file; if not specified, output file is .\\script.lnop2')

    cmdArgs = parser.parse_args()

    if (cmdArgs.inputfile is None):
        print('No inputfile was specified.')
        exit()
    elif (cmdArgs.inputfile != ''):
        pathInput = GetFullPath(cmdArgs.inputfile)

    if (cmdArgs.outputfile is not None) and (cmdArgs.outputfile != ''):
        pathOutput = cmdArgs.outputfile
    pathOutput = GetFullPath(pathOutput)


    print('Input File: ', pathInput)
    print('Output File:', pathOutput)


    # Load input file
    with open(pathInput, 'r') as fp:
        for o in json.load(fp).values():
            jsonInput = o
            break

    # Convert to start-duration format
    rgframe = ConvertToSDFormat(jsonInput)
    print("Command list:");
    for frame in rgframe:
        print('{', frame.msTime)
        for strPart in frame.mpparttimeposition.keys():
            print("    ", strPart, ": ", frame.mpparttimeposition[strPart])
        print('    }')

    # Write command list to output file
    with open(pathOutput, 'w') as fp:
        for frame in rgframe:
            fp.write('T' + str(frame.msTime))
            fp.write('\n')
            for strPart in frame.mpparttimeposition.keys():
                timeposition = frame.mpparttimeposition[strPart]
                fp.write(str(Part.FromStr(strPart)) + ' ' + str(timeposition.ms) + ' ' + str(timeposition.position.direction) + ' ' + str(timeposition.position.level));
                fp.write('\n')

    exit(0)
