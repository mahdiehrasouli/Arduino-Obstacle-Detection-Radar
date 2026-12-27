# 📡 Arduino Obstacle Detection Radar

An Arduino-based obstacle detection radar system using an ultrasonic sensor and a servo motor. The project detects nearby obstacles, displays their positions in a real-time radar interface, and stores detection data in an SQLite database.

## 🧩 Project Components

- **🔌 Arduino Uno:** Controls the sensor and servo motor and transmits detection data through serial communication.
- **📏 HC-SR04 Ultrasonic Sensor:** Measures the distance to nearby obstacles.
- **⚙️ SG90 Servo Motor:** Rotates the sensor to scan the surrounding area.
- **🖥️ Processing:** Provides a graphical radar interface and visualizes detected obstacles.
- **🗄️ SQLite Database:** Stores detection records, including date, time, distance, and alert status.

## 📂 Source Code Structure

- `Arduino/` – Arduino code for sensor readings, servo control, and serial communication.
- `Processing/` – Radar visualization, serial data reception, and graphical interface.
- `Database/` – SQLite database files used to store detection records (if included).

## 🚀 Running the Project

1. 🔧 Connect the Arduino Uno, HC-SR04 sensor, and servo motor.
2. 💻 Upload the Arduino code to the board.
3. 🔌 Connect the Arduino to the computer.
4. 🖥️ Open and run the Processing sketch.
5. 📡 The radar interface displays detected obstacles in real time.

## 👩‍💻 Developer

**Mahdieh Rasouli**  
GitHub: @mahdiehrasouli
