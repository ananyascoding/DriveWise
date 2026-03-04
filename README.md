# 🚗 DriveWise – Real-Time Eco Driving Assistant

DriveWise is a smart driving assistant built using **ESP32 and ELM327 OBD-II adapter** that analyzes vehicle data in real-time and provides eco-driving feedback to the driver.

The system processes vehicle telemetry data and gives **live driving tips and an eco-score** to promote fuel-efficient and safe driving.

---

## 📌 Features

- Real-time vehicle data analysis
- Eco driving score calculation
- Driving behavior monitoring
- Instant driver feedback
- Dual OLED display system
- Harsh acceleration and braking detection
- Overspeed monitoring
- Idle time tracking

---

## ⚙️ Hardware Used

- **ESP32 Microcontroller**
- **ELM327 OBD-II Adapter**
- **2x SSD1306 OLED Displays (128x64)**
- I2C Communication
- Vehicle OBD-II Port

---

## 📊 Parameters Monitored

DriveWise reads the following vehicle data:

- Speed
- Engine RPM
- Fuel Flow Rate
- Instant Fuel Efficiency
- Accelerator Position
- Air Fuel Ratio

---

## 🧠 System Logic

The system calculates an **Eco Score (0–100)** based on:

- Harsh acceleration events
- Harsh braking events
- Idle time
- Overspeed duration

Weighted penalties are applied to determine the final score.

```
Eco Score = 100 − Weighted Penalties
```

---

## 💡 Driver Feedback Tips

DriveWise provides smart driving tips like:

- Drive Smoothly
- Avoid Hard Braking
- Avoid Long Idling
- Reduce Speed
- Maintain Lower RPM
- Good Driving – Keep It Up

---

## 🖥️ Display System

### OLED 1 – Vehicle Statistics

Displays:

- Speed
- RPM
- Instant fuel efficiency
- Fuel flow rate
- Trip distance
- Eco score

### OLED 2 – Driver Tips

Displays real-time driving suggestions.

---

## 📂 Project Structure

```
DriveWise
│
├── drivewise.ino        # ESP32 firmware
├── data-obd.csv         # Sample OBD dataset for simulation
├── README.md            # Project documentation
├── LICENSE
└── .gitignore
```

---

## 🚀 How It Works

1. ESP32 reads vehicle data via **ELM327 OBD-II adapter**
2. Data is processed in real-time
3. Driving behavior is analyzed
4. Eco score is calculated
5. Driver tips are displayed on OLED screen

---

## 🧪 Simulation Mode

For development and testing, the system supports a **CSV-based simulator mode**, where recorded OBD data is replayed to simulate real-time driving.

---

## 📸 Future Improvements

- Mobile app integration
- Cloud driving analytics
- GPS-based trip tracking
- Machine learning driving behavior analysis

---

## 👨‍💻 Authors

Team: DriveWise
Contributors: Ananya Sharma, [Sammed Sagare](https://github.com/sammedsagare), and [Ayaan Shaikh](https://github.com/amilkshakes)

---

## ⭐ If you like this project

Give it a star on GitHub ⭐
