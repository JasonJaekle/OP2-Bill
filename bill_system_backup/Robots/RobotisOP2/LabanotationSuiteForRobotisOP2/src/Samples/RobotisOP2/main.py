# --------------------------------------------------------------------------------------------
# Copyright (c) Microsoft Corporation. All rights reserved.
# Licensed under the MIT License.
# --------------------------------------------------------------------------------------------

import sys
import os
import threading
import time

sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..', 'Libraries'))
import Common.settings as settings
import Common.webSocket as webSocket
import Controller.controller as controller
import RobotisOP2.op2 as op2

# -----------------------------------------------------------------------------
#
class application:
    #------------------------------------------------------------------------------
    # Class initialization
    #
    def __init__(self):
        # set global application variable now so all other objects have access 
        # to the application object.
        settings.application = self

        print('Labanotation Sample: OP2 ' + settings.appVersion + '\r\n')

        self.controller = None
        self.op21 = None
        self.op22 = None

        self.shutdownEvent = threading.Event()

        #
        # Create labanotation controller
        self.controller = controller.Controller(
            fnStatusUpdate=self.onControllerStatusUpdate, 
            fnGestureUpdate=self.onControllerGestureUpdate, 
            fnRequestShutdown=self.requestShutdownApplication,
            httpPort=8000)

        #
        # load default gesture
        if (self.controller is not None):
            self.controller.loadDefaultGesture()

        #
        # Create OP2 
        self.op21 = op2.OP2(self.controller, httpPort=8001, context="op21")

        #
        # Create a second and separate instance of OP2
        # self.op22 = op2.OP2(self.controller, httpPort=8002, context="op22")

        webSocket.startHttpServerIOLoop()

    #------------------------------------------------------------------------------
    #
    def onControllerStatusUpdate(self, status):
        if (self.op21 is not None):
            self.op21.onControllerStatusUpdate(status)

        if (self.op22 is not None):
            self.op22.onControllerStatusUpdate(status)

    #------------------------------------------------------------------------------
    #
    def onControllerGestureUpdate(self, info):
        if (self.op21 is not None):
            self.op21.onGestureUpdate(info)

        if (self.op22 is not None):
            self.op22.onGestureUpdate(info)

    # -----------------------------------------------------------------------------
    #
    def requestShutdownApplication(self):
        self.shutdownEvent.set()

    #------------------------------------------------------------------------------
    #
    def cleanup(self):
        webSocket.stopHttpServerIOLoop()

        if (self.op21 is not None):
            self.op21.close()
            del self.op21
            self.op21 = None

        if (self.op22 is not None):
            self.op22.close()
            del self.op22
            self.op22 = None

        if (self.controller is not None):
            self.controller.close()
            del self.controller
            self.controller = None

    #------------------------------------------------------------------------------
    #
    def run(self):
        # wait a few milliseconds for all previous print() calls to complete...
        time.sleep(0.03)

        print("Ready.")

        #
        # loop until shutdown request or Ctrl-C...
        try:
            while not (self.shutdownEvent.wait(timeout=0.5)):
                continue
        except KeyboardInterrupt:
            pass

        print("Shutting down...")
        self.cleanup()

#------------------------------------------------------------------------------
#
# main code
#
if __name__ == '__main__':
    # initialize global variables
    settings.initialize()

    # create main application object, then run it
    settings.application = application()
    settings.application.run()
