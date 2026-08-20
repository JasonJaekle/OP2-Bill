###############################################################
#
# Purpose: Makefile for "laban_play"
# Author.: Microsoft Applied Robotics
# Version: 0.1
# License: GPL
#
###############################################################

TARGET = labandriver

CXX = g++
INCLUDE_DIRS = -I/robotis/Linux/include -I/robotis/Framework/include
CXXFLAGS +=	-O2 -DLINUX -g -Wall -fmessage-length=0 $(INCLUDE_DIRS)
LIBS += -lpthread -lrt

OBJS = main.o Laban.o RemoteGestureRobotProtocol.o RGRRobotisOP2.o RobotisOP2.o Server.o


all: darwin.a $(TARGET)

clean:
	rm -f *.a *.o $(TARGET) core *~ *.so *.lo

libclean:
	make -C /robotis/Linux/build clean

distclean: clean libclean

darwin.a:
	make -C /robotis/Linux/build

$(TARGET): $(OBJS) /robotis/Linux/lib/darwin.a
	$(CXX) -o $(TARGET) $(OBJS) /robotis/Linux/lib/darwin.a $(LIBS)
	chmod 755 $(TARGET)

# useful to make a backup "make tgz"
tgz: clean
	mkdir -p backups
	tar czvf ./backups/read_write_`date +"%Y_%m_%d_%H.%M.%S"`.tgz --exclude backups *
