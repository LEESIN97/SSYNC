# UART receive test
#!/usr/bin/python3
import time
import serial

print("Jetson UART Receiver")

# Configure UART port
serial_port = serial.Serial(
    port="/dev/ttyTHS1",          # Use the correct UART port on Jetson
    baudrate=115200,
    bytesize=serial.EIGHTBITS,
    parity=serial.PARITY_NONE,
    stopbits=serial.STOPBITS_ONE,
    timeout=1                     # Optional: avoid blocking forever
)

time.sleep(2)  # Wait for the port to stabilize

try:
    print("Waiting for data...")
    while True:
        if serial_port.in_waiting > 0:
            data = serial_port.readline()  # Reads until '\n' or timeout
            print("Received:", data.decode(errors='ignore').strip())

except KeyboardInterrupt:
    print("Exiting Program")

except Exception as e:
    print("Error occurred:", str(e))

finally:
    serial_port.close()


