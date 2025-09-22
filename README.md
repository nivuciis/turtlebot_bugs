# 🐢 TurtleBot Bug Algorithms

This repository contains a **ROS 2 package** that implements classic **Bug algorithms** for obstacle avoidance and navigation using a **TurtleBot3  Burguer simulated in Webots**.  

The package is written in **Python**, publishes velocity commands as **TwistStamped** messages with timestamps, and follows ROS 2 node conventions for easy integration into robotic projects.

---

## 📦 Dependencies

- [ROS 2](https://docs.ros.org/en/) (Kilted recommended)  
- [Webots](https://cyberbotics.com/)  
- [TurtleBot3 ROS 2 packages](https://github.com/ROBOTIS-GIT/turtlebot3)  

---

## ⚙️ Installation

Clone this repository into your ROS 2 workspace:

```bash
cd ~/bugs_ws/src
git clone https://github.com/nivuciis/turtlebot_bugs
```
Build the workspace
```bash
cd ~/bugs_ws
colcon build
```
Source the setup file
```bash
source install/setup.bash
```
## 🚀 Usage
### Launch the Webots simulation
```bash
ros2 launch webots_ros2_turtlebot robot_launch.py
```
⚠️ **DISCLAIMER: It is necessary to have Webots installed on your computer. You can found the tutorial here: [WeBots](https://cyberbotics.com/#download) and execute the code above taken from https://github.com/cyberbotics/webots_ros2/wiki/Example-TurtleBot3-Burger**

### Run the Bugs node 
```bash
ros2 run turtlebot_bug <selected-algoritm-bug-node>
```
