Controller:

```
[ AA Battery Holder ] (3x AA = 4.5V or 4x AA NiMH = 4.8V)
       │          │
     (+V)       (GND)
       │          │
       ▼          ▼
  ┌───────────────────┐          ┌───────────────────┐
  │       ESP32       │          │      MPU6050      │
  │                   │          │   (IMU Sensor)    │
  │  VIN         3.3V ├─────────►│ VCC               │
  │  GND         GND  ├─────────►│ GND               │
  │                   │          │                   │
  │           GPIO 21 ├─────────►│ SDA (I2C Data)    │
  │           GPIO 22 ├─────────►│ SCL (I2C Clock)   │
  └───────────────────┘          └───────────────────┘
         │  ▲  ▲
         └──┴──┘  (Wireless via ESP-NOW to Robot ESP32)
```

#### Controller Pinout Table

|**Component**|**Pin**|**ESP32 Pin**|**Notes**|
|---|---|---|---|
|**Battery Holder (+)**|Red Wire|`VIN`|Add a small inline slide switch if your battery box doesn't have one|
|**Battery Holder (-)**|Black Wire|`GND`|Common ground|
|**MPU6050**|`VCC`|`3.3V`|Powered from ESP32's regulated 3.3V output|
|**MPU6050**|`GND`|`GND`|Common ground|
|**MPU6050**|`SDA`|`GPIO 21`|Default ESP32 I2C Data pin|
|**MPU6050**|`SCL`|`GPIO 22`|Default ESP32 I2C Clock pin|


Robot:
```
1. POWER DISTRIBUTION (5V & GND RAILS)
--------------------------------------------------------------------------------
  [ USB-C 5V Supply ]
     │           │
   (+5V)       (GND)
     │           │
 [ Switch ]      │
     │           │
     ▼           ▼
  +5V RAIL    GND RAIL   <-- (Tie together on a breadboard or soldered splice)
     │           │
     ├───────────┼──► [ ESP32 ]         (VIN = +5V, GND = GND)
     ├───────────┼──► [ L-Shoulder ]    (Red = +5V, Brown/Black = GND)
     ├───────────┼──► [ L-Elbow ]       (Red = +5V, Brown/Black = GND)
     ├───────────┼──► [ R-Shoulder ]    (Red = +5V, Brown/Black = GND)
     ├───────────┼──► [ R-Elbow ]       (Red = +5V, Brown/Black = GND)
     └───────────┴──► [ Chest Switch ]  (COM = GND only)


2. SIGNAL WIRES (1-TO-1 DIRECT CONNECTIONS)
--------------------------------------------------------------------------------
  +-------------------+
  |       ESP32       |
  |                   |
  |           GPIO 13 ├───────────────────► [ L-Shoulder ]   (Orange/Yellow)
  |                   |
  |           GPIO 14 ├───────────────────► [ L-Elbow ]      (Orange/Yellow)
  |                   |
  |           GPIO 25 ├───────────────────► [ R-Shoulder ]   (Orange/Yellow)
  |                   |
  |           GPIO 26 ├───────────────────► [ R-Elbow ]      (Orange/Yellow)
  |                   |
  |           GPIO 32 ├───────────────────► [ Chest Switch ] (NO Pin)
  +-------------------+
```

Note: these servo pins (13 / 14 / 25 / 26) are the ones the robot is actually wired to and was calibrated on (Dec 3). Avoid GPIO 12: it's a boot pin, and if it's held HIGH at power-on the ESP32 won't boot. The pins here must match `JOINTS[]` in `FIRMWARE/robot/config.h` and `hand_controller_4/hand_controller_4/robot_receiver/config.h`, and `PIN_HIT` (32) in `FIRMWARE/robot/config.h`.

Supply: 5V, 3A or more (4 servos can all move at once, e.g. at power-on).

When USB is plugged in for the Serial Monitor: disconnect the rail's +5V from the ESP32's VIN (keep GND connected), so the board isn't powered from two sources at once.

Required: 2x 1000µF Electrolytic Capacitors (10V or 16V rated)

Where it goes: Plugged directly across the +5V and GND rails on each robot (watch polarity: striped leg to GND).
Why: When two MG90S servos suddenly stall against a block or punch impact, they draw a sharp current spike (~1.5A–2A combined). Without a capacitor acting as a tiny local battery, that spike can cause the ESP32 to brown out and reboot mid-match.