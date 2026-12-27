import dronecan
import time

PORT = "/dev/ttyACM0"

print("Connecting to RaccoonLab Mini V3...")

driver = dronecan.driver.SLCAN(
    PORT,
    bitrate=1000000,
    baudrate=1000000
)

node = dronecan.make_node(
    driver,
    node_id=100
)

def handle_imu(event):
    msg = event.message

    print(
        f"Node: {event.transfer.source_node_id} | "
        f"Accel: {msg.accelerometer_latest} | "
        f"Gyro: {msg.rate_gyro_latest}"
    )

node.add_handler(
    dronecan.uavcan.equipment.ahrs.MagneticFieldStrength,
    lambda event: None
)

node.add_handler(
    dronecan.uavcan.equipment.ahrs.RawIMU,
    handle_imu
)

print("Listening for IMU data...")

try:
    while True:
        node.spin(0.1)
except KeyboardInterrupt:
    print("Stopped.")
finally:
    node.close()
