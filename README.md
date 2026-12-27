# 🏎️ MOTION-F1

A small 2D F1 racing simulator built with Python and Pygame.

Not just keyboard controls — I'm using a Node V3 IMU to control Player 1 through DroneCAN. Player 2 can race using arrow keys.

## ✨ Features

- 2-player racing
- Node V3 IMU-based controls
- Real-time CAN communication
- Keyboard controls
- Steering, acceleration and braking 
- Lap and checkpoint system

## 🎮 Controls

| Action | Player 1 | Player 2 |
|---|---|---|
| Accelerate | IMU / W | ↑ |
| Brake | IMU / S | ↓ |
| Steer | IMU / A / D | ← / → |

`R` – Reset  
`F11` – Fullscreen  
`Esc` – Exit

## 🛠️ Built With

- Python
- Pygame-ce
- DroneCAN
- PySerial
- Node V3

## 🚀 Run Locally

```bash
git clone https://github.com/YOUR-USERNAME/MOTION-F1.git
cd MOTION-F1

python3 -m venv .venv
source .venv/bin/activate

pip install -r requirements.txt
python src/main.py
```

## 🔌 Node V3 Setup

The simulator uses a CAN interface named `slcan0` at 1 Mbps.

Start the SLCAN interface:

```bash
sudo slcand -F -o -s8 -S 1000000 /dev/ttyACM0 slcan0
```

In another terminal:

```bash
sudo ip link set slcan0 up
```

Check incoming CAN frames:

```bash
candump slcan0
```

The USB device name may vary depending on your connection.

## 🙌 Credits

Big thanks to the RaccoonLab team for providing the Node V3 hardware and making experimentation with IMU and CAN-based controls possible!

## 📌 Status

Still experimenting, building and improving. More features coming soon!
