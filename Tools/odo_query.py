"""Query odometer scale/mm via bluetooth serial (COM8 @115200)."""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM8"
CMD = sys.argv[2] if len(sys.argv) > 2 else "xc"

ser = serial.Serial(PORT, 115200, timeout=0.3)
ser.reset_input_buffer()
time.sleep(0.2)
ser.write((CMD + "\r").encode("ascii"))
time.sleep(0.6)
data = ser.read(ser.in_waiting or 4096)
print(data.decode("utf-8", errors="replace"))
ser.close()
