# Jetson Orin Nano 

import serial

# UART port on Jetson Orin Nano (usually /dev/ttyTHS1)
ser = serial.Serial('/dev/ttyTHS1', 115200, timeout=1)

print("Waiting for data from Raspberry Pi...")

try:
    while True:
        if ser.in_waiting > 0:
            line = ser.readline().decode('utf-8').strip()
            print(f"Received: {line}")

except KeyboardInterrupt:
    print("Program terminated by user.")

finally:
    ser.close()

