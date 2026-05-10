# Development-of-Mobile-Robotics-Testbed
# 🤖 Mobile Robotics Testbed for Soccer and Service Robots  

## 📌 Project Overview  
This project presents the design and development of a **mobile robotics testbed** for soccer-playing and service robots. The system uses **computer vision, wireless communication, and intelligent control algorithms** to enable multiple robots to detect, track, and interact with objects (like a ball) in real time.  

The main goal is to create a platform where **AI, robotics, and multi-agent systems** can be tested and improved in a dynamic environment.  

---

## 🎯 Features  
- 🎥 **Global Vision System** for real-time tracking  
- 📡 **Wireless Communication (ESP8266)** between robots and control system  
- 🧠 **Centralized Control (OFC)** for decision-making  
- ⚙️ **PID Controller** for smooth robot motion  
- 🚧 **Obstacle Avoidance Algorithm**  
- 🧭 **Path Planning (DWA-based)**  
- 🤝 **Multi-Robot Coordination (Swarm Behavior)**  

---

## 🏗️ System Architecture  

### 🔹 Hardware Components  
- NodeMCU ESP8266 (Microcontroller)  
- DC Motors (12V, 150 RPM)  
- L298N Motor Driver  
- 12V Li-ion Battery + BMS  
- Logitech Camera (Global Vision)  
- Robot Chassis (4-wheel design)  

### 🔹 Software Tools  
- Python (OpenCV for image processing)  
- Arduino IDE (Microcontroller programming)  
- Visual Studio Code  

---

## ⚙️ Working Principle  
1. The **camera captures live video** of the field.  
2. The system detects **robots and ball using color filtering (HSV)**.  
3. Positions are sent to the **Off-Field Computer (OFC)**.  
4. OFC processes data and generates **movement commands**.  
5. Commands are transmitted via **WiFi (ESP8266)** to robots.  
6. Robots execute actions using **motor drivers and PID control**.  

---

## 🧠 Algorithms Used  
- Color Filtering (HSV)  
- Contour Detection  
- Object Tracking  
- Path Planning (Dynamic Window Approach)  
- Obstacle Avoidance  
- PID Velocity Control  

---

## 📊 Results  
- Real-time object detection achieved  
- Smooth robot navigation using PID  
- Reliable communication between OFC and robots  
- Effective obstacle avoidance and coordination  

---

## 🚀 Applications  
- 🤖 Autonomous robotics research  
- 🚗 Self-driving vehicle simulation  
- 🏭 Industrial automation  
- 🏥 Service robots (healthcare, delivery)  
- 🎓 Educational robotics platforms  

---

## 🔮 Future Improvements  
- Integration of **Machine Learning / Deep Learning**  
- Expansion to **larger robot teams**  
- Improved **strategy and decision-making AI**  
- Better **hardware optimization and efficiency**  

---

## 👨‍💻 Authors  
- Aiman Saeed  
- Talha Ahmad Khan  
- Muhammad Farukh Javed  
- Syed Qasim Ali Naqvi  

---

## 📜 License  
This project is developed for academic purposes. You can modify and use it with proper credit.  

---

## ⭐ Contributing  
Contributions are welcome!  
Feel free to fork the repo and submit a pull request.  

---

## 📬 Contact  
📧 ahmadkhantalha01@gmail.com
+923244721086

---

✨ *This project demonstrates how robotics, AI, and computer vision can work together to solve real-world problems in a smart and efficient way.*  
