#!/usr/bin/env python3
"""
slamware_ros_bridge erweitern: Stations-/Lade-/Akkustatus aus ROS ans Slamkit melden.

Die Bridge spielt gegenüber slamwared das Fahrwerk ("Control Bus", RosBaseDevice). Dessen
getBaseStatus() war im Original leer – slamwared erfuhr nie, dass der Roboter in der Station steht
oder lädt, und ging deshalb nie in den Schlafmodus ("HalfSleep", Sensoren/Lidar herunterfahren).
Danach füllt die Bridge BaseStatusData aus:
    /mower/docked   std_msgs/Bool              → isDockLocked   (Parameter docked_sub_topic)
    /mower/charging std_msgs/Bool              → isCharging     (Parameter charging_sub_topic)
    /mower/battery  sensor_msgs/BatteryState   → battery_percentage (0..100, Parameter battery_sub_topic)
Ohne Daten: nicht in der Station, lädt nicht, 100 %.

Aufruf auf dem Orange Pi (idempotent, legt beim ersten Mal eine Sicherung an):
    python3 bridge_dock_status.py [~/slamware_ros_bridge]
danach:  cd ~/slamware_ros_bridge && catkin_make    und    sudo systemctl restart slamware-bridge
"""
import os
import sys
import tarfile
import time

WS = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/slamware_ros_bridge")
PKG = os.path.join(WS, "src", "slamware_ros_bridge")
MARK = "MOWER_DOCK_STATUS"


def patch(rel, reps):
    p = os.path.join(PKG, rel)
    s = open(p, encoding="utf-8").read()
    if MARK in s:
        print(f"  {rel}: schon erweitert")
        return
    for a, b in reps:
        if a not in s:
            sys.exit(f"{rel}: Stelle nicht gefunden – Bridge-Version anders?\n{a}")
        s = s.replace(a, b, 1)
    open(p, "w", encoding="utf-8").write(s)
    print(f"  {rel}: erweitert")


def main():
    if not os.path.isdir(PKG):
        sys.exit(f"{PKG} fehlt")
    backup = os.path.expanduser(f"~/slamware_ros_bridge_src_original.tgz")
    if not os.path.exists(backup):
        with tarfile.open(backup, "w:gz") as t:
            t.add(PKG, arcname="slamware_ros_bridge")
        print(f"Sicherung des Originals: {backup}")

    patch("include/config.h", [
        ("        MsgTypeVelocity\n", "        MsgTypeVelocity,\n        MsgTypeCharging,   // MOWER_DOCK_STATUS\n"
                                     "        MsgTypeDocked,\n        MsgTypeBattery\n"),
        ("        std::string velocity_pub_topic;\n",
         "        std::string velocity_pub_topic;\n"
         "        std::string charging_sub_topic;   // MOWER_DOCK_STATUS\n"
         "        std::string docked_sub_topic;\n"
         "        std::string battery_sub_topic;\n"),
    ])
    patch("src/config.cpp", [
        ('        velocity_pub_topic = "/cmd_vel";\n',
         '        velocity_pub_topic = "/cmd_vel";\n'
         '        charging_sub_topic = "/mower/charging";   // MOWER_DOCK_STATUS\n'
         '        docked_sub_topic = "/mower/docked";\n'
         '        battery_sub_topic = "/mower/battery";\n'),
        ('        nhRos.getParam("velocity_pub_topic", velocity_pub_topic);\n',
         '        nhRos.getParam("velocity_pub_topic", velocity_pub_topic);\n'
         '        nhRos.getParam("charging_sub_topic", charging_sub_topic);   // MOWER_DOCK_STATUS\n'
         '        nhRos.getParam("docked_sub_topic", docked_sub_topic);\n'
         '        nhRos.getParam("battery_sub_topic", battery_sub_topic);\n'),
    ])
    patch("include/ros1_node.h", [
        ("#include <geometry_msgs/Vector3Stamped.h>\n",
         "#include <geometry_msgs/Vector3Stamped.h>\n"
         "#include <std_msgs/Bool.h>                 // MOWER_DOCK_STATUS\n"
         "#include <sensor_msgs/BatteryState.h>\n#include <atomic>\n"),
        ("        void registerBaseDevice(boost::shared_ptr<PseudoBaseDevice> baseDevice){ baseDevice_ = baseDevice; }\n",
         "        void registerBaseDevice(boost::shared_ptr<PseudoBaseDevice> baseDevice){ baseDevice_ = baseDevice; }\n"
         "        void getBaseStatus(bool& docked, bool& charging, int& percentage);   // MOWER_DOCK_STATUS\n"),
        ("        void deadReckonCallback_(const geometry_msgs::Vector3Stamped::ConstPtr& msg);\n",
         "        void deadReckonCallback_(const geometry_msgs::Vector3Stamped::ConstPtr& msg);\n"
         "        void chargingCallback_(const std_msgs::Bool::ConstPtr& msg);\n"
         "        void dockedCallback_(const std_msgs::Bool::ConstPtr& msg);\n"
         "        void batteryCallback_(const sensor_msgs::BatteryState::ConstPtr& msg);\n"),
        ("        ros::Publisher pubVelocity_;\n",
         "        ros::Publisher pubVelocity_;\n"
         "        ros::Subscriber subCharging_, subDocked_, subBattery_;\n"
         "        std::atomic<bool> charging_{false}, docked_{false};\n"
         "        std::atomic<int> batteryPercentage_{100};\n"),
    ])
    patch("src/ros1_node.cpp", [
        ("        subOdometry_ = ros::Subscriber();\n    }\n",
         "        subOdometry_ = ros::Subscriber();\n"
         "        subCharging_ = ros::Subscriber();   // MOWER_DOCK_STATUS\n"
         "        subDocked_ = ros::Subscriber();\n"
         "        subBattery_ = ros::Subscriber();\n    }\n"),
        ("        else if ( msgType == MsgTypeDeadreckon)\n",
         "        else if (msgType == MsgTypeCharging)   // MOWER_DOCK_STATUS\n"
         "        {\n"
         "            subCharging_ = nh_.subscribe(msgTopic, queueSize, &Ros1Node::chargingCallback_, this);\n"
         "            ROS_INFO(\"subscribe charging topic: %s\", msgTopic.c_str());\n"
         "        }\n"
         "        else if (msgType == MsgTypeDocked)\n"
         "        {\n"
         "            subDocked_ = nh_.subscribe(msgTopic, queueSize, &Ros1Node::dockedCallback_, this);\n"
         "            ROS_INFO(\"subscribe docked topic: %s\", msgTopic.c_str());\n"
         "        }\n"
         "        else if (msgType == MsgTypeBattery)\n"
         "        {\n"
         "            subBattery_ = nh_.subscribe(msgTopic, queueSize, &Ros1Node::batteryCallback_, this);\n"
         "            ROS_INFO(\"subscribe battery topic: %s\", msgTopic.c_str());\n"
         "        }\n"
         "        else if ( msgType == MsgTypeDeadreckon)\n"),
        ("    void Ros1Node::generateTimeOffset_()\n",
         "    // MOWER_DOCK_STATUS: Station/Laden/Akku für BaseStatusData\n"
         "    void Ros1Node::chargingCallback_(const std_msgs::Bool::ConstPtr& msg) { charging_.store(msg->data); }\n"
         "    void Ros1Node::dockedCallback_(const std_msgs::Bool::ConstPtr& msg) { docked_.store(msg->data); }\n"
         "    void Ros1Node::batteryCallback_(const sensor_msgs::BatteryState::ConstPtr& msg)\n"
         "    {\n"
         "        float p = msg->percentage;               // 0..1, NaN = unbekannt\n"
         "        if (std::isfinite(p))\n"
         "            batteryPercentage_.store(std::max(0, std::min(100, (int)std::lround(p * 100.0f))));\n"
         "    }\n"
         "    void Ros1Node::getBaseStatus(bool& docked, bool& charging, int& percentage)\n"
         "    {\n"
         "        docked = docked_.load();\n"
         "        charging = charging_.load();\n"
         "        percentage = batteryPercentage_.load();\n"
         "    }\n\n"
         "    void Ros1Node::generateTimeOffset_()\n"),
    ])
    patch("include/ros_node_service.h", [
        ("        virtual void registerBaseDevice(boost::shared_ptr<PseudoBaseDevice> baeDevice) = 0;\n",
         "        virtual void registerBaseDevice(boost::shared_ptr<PseudoBaseDevice> baeDevice) = 0;\n"
         "        virtual void getBaseStatus(bool& docked, bool& charging, int& percentage) = 0;   // MOWER_DOCK_STATUS\n"),
        ("        virtual void registerBaseDevice(boost::shared_ptr<PseudoBaseDevice> baeDevice);\n",
         "        virtual void registerBaseDevice(boost::shared_ptr<PseudoBaseDevice> baeDevice);\n"
         "        virtual void getBaseStatus(bool& docked, bool& charging, int& percentage);\n"),
    ])
    patch("src/ros_node_service.cpp", [
        ("        rosNode_->template advertise<geometry_msgs::Twist>(config_.velocity_pub_topic, 10, MsgType::MsgTypeVelocity);\n",
         "        rosNode_->template advertise<geometry_msgs::Twist>(config_.velocity_pub_topic, 10, MsgType::MsgTypeVelocity);\n"
         "        // MOWER_DOCK_STATUS\n"
         "        rosNode_->subscribe(config_.charging_sub_topic, 1, MsgType::MsgTypeCharging);\n"
         "        rosNode_->subscribe(config_.docked_sub_topic, 1, MsgType::MsgTypeDocked);\n"
         "        rosNode_->subscribe(config_.battery_sub_topic, 1, MsgType::MsgTypeBattery);\n"),
        ("    template <typename RosHandlerT>\n    void RosNodeService<RosHandlerT>::registerBaseDevice(",
         "    template <typename RosHandlerT>\n"
         "    void RosNodeService<RosHandlerT>::getBaseStatus(bool& docked, bool& charging, int& percentage)\n"
         "    {\n"
         "        rosNode_->getBaseStatus(docked, charging, percentage);\n"
         "    }\n\n"
         "    template <typename RosHandlerT>\n    void RosNodeService<RosHandlerT>::registerBaseDevice("),
    ])
    patch("include/devices_manager_service.h", [
        ("        void getMovementEstimation(rpos::message::Message<rpos::message::base::MovementEstimation>& estimation);\n",
         "        void getMovementEstimation(rpos::message::Message<rpos::message::base::MovementEstimation>& estimation);\n"
         "        void getBaseStatus(PseudoBaseDevice::BaseStatusData& data);   // MOWER_DOCK_STATUS\n"),
    ])
    patch("src/devices_manager_service.cpp", [
        ("    void DevicesManagerService::workThread_()\n",
         "    void DevicesManagerService::getBaseStatus(PseudoBaseDevice::BaseStatusData& data)   // MOWER_DOCK_STATUS\n"
         "    {\n"
         "        rosNode_->getBaseStatus(data.isDockLocked, data.isCharging, data.battery_percentage);\n"
         "    }\n\n"
         "    void DevicesManagerService::workThread_()\n"),
    ])
    patch("src/devices/ros_base.cpp", [
        ("    bool RosBaseDevice::getBaseStatus(BaseStatusData& data)\n    {\n        return true;\n    }\n",
         "    bool RosBaseDevice::getBaseStatus(BaseStatusData& data)   // MOWER_DOCK_STATUS\n"
         "    {\n"
         "        data.isDockLocked = false;               // ohne Daten: nicht in der Station, 100 %\n"
         "        data.isCharging = false;\n"
         "        data.battery_percentage = 100;\n"
         "        if (!deviceManager_.expired())\n"
         "            deviceManager_.lock()->getBaseStatus(data);\n"
         "        return true;\n"
         "    }\n"),
    ])
    print("Fertig – jetzt:  cd", WS, "&& catkin_make")


if __name__ == "__main__":
    main()
