import serial

ser = serial.Serial('/dev/ttyTHS1', 115200, timeout=1)

print("Waiting for data from Raspberry Pi...")

try:
    while True:
        if ser.in_waiting > 0:
            try:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    print(f"Received: {line}")
            except UnicodeDecodeError as e:
                print(f"Decode error: {e}")

except KeyboardInterrupt:
    print("Program terminated by user.")
finally:
    ser.close()

