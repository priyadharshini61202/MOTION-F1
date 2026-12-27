import serial
import time

PORT = "/dev/ttyACM0"
SERIAL_BAUD = 1000000

with serial.Serial(PORT, SERIAL_BAUD, timeout=1) as ser:

    commands = [
        b"\r",
        b"C\r",
        b"S8\r",
        b"O\r",
        b"F\r"
    ]

    for cmd in commands:
        ser.write(cmd)
        time.sleep(0.2)
        response = ser.read(10)
        print("Command:", cmd, "Response:", response)

    print("\nListening for CAN frames...")
    print("Move or rotate your Mini V3.")
    print("Press Ctrl+C to stop.\n")

    try:
        buffer = b""

        while True:
            byte = ser.read(1)

            if byte:
                buffer += byte

            if byte == b"\r":
                frame = buffer.decode(
                    "ascii",
                    errors="replace"
                ).strip()

                if frame.startswith("T"):
                    print("CAN:", frame)

                buffer = b""

    except KeyboardInterrupt:
        print("\nStopping CAN monitor...")

    finally:
        ser.write(b"C\r")
        time.sleep(0.1)

print("CAN channel closed.")
