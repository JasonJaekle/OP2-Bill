###############################################################
#
# Purpose: Makefile for "bill_control"
# TCP control server for ROBOTIS-OP2
#
###############################################################

TARGET = bill_control

INCLUDE_DIRS = -I/robotis/Linux/include -I/robotis/Framework/include

CXX = g++
CXXFLAGS += -O2 -DLINUX -Wall $(INCLUDE_DIRS)
LFLAGS += -lpthread -ljpeg -lrt

OBJECTS = main.o

all: $(TARGET)

clean:
	rm -f *.a *.o $(TARGET) core *~ *.so *.lo

darwin.a:
	make -C /robotis/Linux/build

main.o: bill_control_server.cpp
	$(CXX) $(CXXFLAGS) -c bill_control_server.cpp -o main.o

$(TARGET): darwin.a $(OBJECTS)
	$(CXX) $(CFLAGS) $(OBJECTS) /robotis/Linux/lib/darwin.a -o $(TARGET) $(LFLAGS)
	chmod 755 $(TARGET)
