# Labanotation Suite for the Robotis DARwin-OP2
This module adds support for the Robotis DARwin-OP2 (OP2) robot to the Labanotation Suite.  It communicates with the OP2 robot using the Remote Gesture Robot (RGR) network protocol.  While it should work with any robot that supports the RGR protocol, this module is tuned specifically for the OP2.

## Installation
Two pieces of software must be installed: one on the OP2 robot running the RGR protocol for the OP2 and the other on another computer (the "control computer") that supplies the Labanotation controller and a web page with the user interface.
### Installation on the OP2
1. Determine the IP address of the OP2 and log in to the "robotis" account either on the console or remotely via SSH.
2. Create a directory on the OP2.  Any subdirectory in the robotis home directory is suitable.
3. Copy the following two files to the subdirectory:

    ```
    rgrop2
    Motion_4096.bin
    ```
    Ensure that "rgrop2" has execute permission.

### Installation on the Control Computer
1. Install the Labanotation Suite on the control computer.
2. Copy the "src\Samples\RobotisOP2" directory into "src\Samples\RobotisOP2" under the Labanotation Suite installation directory.
3. Copy the "src\Libraries\RobotisOP2" directory into "src\Libraries\RobotisOP2" under the Labanotation Suite installation directory.
## Startup
Follow these steps to start up the RGR server on the OP2 and the Labanotation Suite on the control computer.
### Startup On the OP2
1. On the OP2, log in via SSH or open a terminal window.
2. Note the host name and IP address of the OP2.  Run the command:
    ```bash
    ifconfig
    ````
    to display the IP address if needed.
2. After a power up or restart, stop the preinstalled demo program by running the command:
    ```bash
    sudo killdemo all
    ```
    This only needs to be done once after a power up or restart of the OP2.

3. Go the directory containing the rgrop2 program and start the RGR server with the command:
    ```bash
    sudo ./rgrop2 -pm sitting
    ```
    which will start the RGR server and keep the robot in the sitting position.  When you are comfortable with the operation of the OP2 with the Labanotation Suite, you may instead start the server with:
    ````bash
    sudo ./rgrop2
    ````
    which will have the OP2 stand up when a client connects to the server.
### Startup on the Control Computer
1. On the control computer open a *Command Prompt* window and go to the src\Samples\RobotisOP2 directory under the Labanotation Suite installation directory.
2. Run the command:
    ```Command Prompt
    python main.py
    ````
3. Open a web browser and go the URL "http://*computer_name*:8001" where *computer_name* is the host name or IP address of the control computer.  If the web browser is running on the control computer use the URL "http://localhost:8001".
4. The *Labanotion Suite Robotis DARwin-OP2 Controller* web page should appear.  In the *Hardware* section, click in the *Port@Server* edit box and change to the value to "5324@*op2_IP_address*" where *op2_IP_address* is the IP address of the OP2 robot noted above in step 2.
5. Press the *Connect* button inthe *Hardware* section to connect to the OP2 robot.

The Labanotation Suite and the OP2 robot are now ready for use.

## Shut Down
To shut down the Labanotation Suite and the robot, do the following:
1. (Optional) On the web page in the *Hardware* section click the *Disconnect* button.
2. On the control computer in the *Command Prompt* window running the "python main.py" command, press the Control+C keys.  If that does not work, try Control+Break.
3. **Warning**: The OP2 robot will move to the Exit pose.

    On the OP2 in the shell running *rgrop2*, press Control+C.  

The Labanotation Suite and the OP2 RGR server are now shut down.

## Notes
* To see the usage text for the *rgrop2* program, run the command:
    ```bash
    ./rgrop2 -h
    ```
    ("sudo" is not needed to display the usage text.)
* As noted above in *Startup on the OP2*, if you start the *rgrop2* program on the OP2 without any parameters like this:
    ```bash
    sudo ./rgrop2
    ```
    the robot will start sitting down and stand up when the *Connect* button is pressed on the controller web page.  When the controller disconnects or *rgrop2* is shutdown, the robot will sit back down.  The behavior is set by the "-pm" command line flag which is described in the usage text (also see below.)

* The robot has four standard "poses": Start Up, Home, Safe, and Exit.
    Pose | Description
    --- | ---
    Start&nbsp;Up | The pose the robot takes when the RGR server first starts up.  It is currently the same as the Safe pose.
    Safe | Assumed by the robot when no client is connected or has been idle longer than the *Safe Activity Timeout* (see below.)  Ideally the robot is be able to sustain this pose indefinitely (using the least or no motor/servor power) and generally places the robot in least physical danger if the robot loses power.
    Home | Assumed by the robot when a client first connects or has been idle longer than the *Home Activity Timeout* (see below.)  The robot is "ready for action" but is in a neutral or waiting stance.  This pose compromises between readiness to make a gesture and a reduced load on the motors/servos.
    Exit | The pose the robot takes when the RGR server is shut down.
    
    Currently each pose is either sitting or standing.  The configuration of the poses is determined by the "-&NoBreak;pm" command line flag.  The possible values are:

    Value | Start Up Pose | Home Pose | Safe Pose | Exit Pose | Description
    --- | --- | --- | --- | --- | ---
    normal | Sitting | Standing | Sitting | Sitting | The default value.  The robot stands in the Home pose or when gesturing and sits down otherwise.
    sitting | Sitting | Sitting | Sitting | Sitting | The robot always remains sitting.
    standing | Standing | Standing | Standing | Sitting | The robot stands as long as the server is running and sits down when the server is shut down.
    standingAlways | Standing | Standing | Standing | Standing | The robot always stands.
* The *Home Activity Timeout* and *Safe Activity Timeout* values determine when the robot will automatically move to the Home and Safe poses after the last command received from the controller.  They are set by the following command line flags:
    Flag | Description
    --- | ---
    -&NoBreak;th&nbsp;*seconds* | (Default: 60 seconds) Sets the Home Activity Timeout to *seconds*.  After *seconds* has elapsed since the last command from the controller, the robot automatically moves to the Home pose.  This must be less than the Safe Activity Timeout.
    -&NoBreak;ts&nbsp;*seconds* | (Default: 300 seconds) Sets the Safe Activity Timeout to *seconds*.  After *seconds has elapsed since the last command from the controller, the robot automatically moves to the Safe pose.  This must be greater than the Home Activity Timeout.

## Authors
January 31, 2021: John H. Lee, Microsoft Applied Robotics Research, jlee@microsoft.com