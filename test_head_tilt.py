#!/usr/bin/env python
"""Read HEAD_TILT servo limits and test max tilt."""
import socket, time

s = socket.socket()
s.connect(('127.0.0.1', 5555))
print s.recv(1024).strip()

# Command max tilt up
s.send('HEAD 0.0 80.0\n')
time.sleep(1)
print 'Tilt 80:', s.recv(1024).strip()

# Start log briefly to capture servo positions
s.send('LOG_START\n')
time.sleep(0.5)
print s.recv(1024).strip()

time.sleep(2)

s.send('LOG_STOP\n')
time.sleep(0.5)
print s.recv(1024).strip()

# Reset head
s.send('HEAD 0.0 35.0\n')
time.sleep(0.5)
print 'Reset:', s.recv(1024).strip()

s.close()
