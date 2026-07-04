import serial
import time

ser = serial.Serial(
    "/dev/ttyUSB0",
    baudrate=9600,
    bytesize=8,
    parity="N",
    stopbits=1,
    rtscts=True,
    timeout=1,
)

#cmd = b"\x1b.KIN;!MC0;PA;"
#for i in range(5):
#    cmd += b"PU0,0;PU1000,0;"
#cmd += b"PU0,0;"
#ser.write(cmd)
#ser.flush()

ser.write(b"\x1b.0;")
time.sleep(0.2)
print(ser.read(64))

#ser.write(b"\x1b.KIN;!MC0;PA;PU0,0;PU100,0;PU0,0;")
#ser.write(b"\x1b.KIN;!MC0;")
ser.flush()
ser.close()
