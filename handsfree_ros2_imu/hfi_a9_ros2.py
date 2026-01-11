#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import struct
import threading
import time

import serial
import serial.tools.list_ports

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu, MagneticField


def find_ttyUSB():
    print(
        "Default IMU serial port is /dev/ttyUSB0. "
        "If multiple serial devices are detected, modify the IMU port in the launch file."
    )
    ports = [p.device for p in serial.tools.list_ports.comports() if "USB" in p.device]
    print(f"Detected {len(ports)} USB serial device(s): {ports}")


def checkSum(list_data, check_data_2bytes):
    data = bytearray(list_data)
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if (crc & 1) != 0:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1

    calc = ((crc & 0xFF) << 8) + (crc >> 8)
    recv = (check_data_2bytes[0] << 8) | check_data_2bytes[1]
    return calc == recv


def hex_to_ieee(raw_data):
    data = list(raw_data)
    data.reverse()
    ieee_data = []
    for i in range(0, len(data), 4):
        data2str = (
            f"{(data[i] | 0xFF00):#06x}"[4:6]
            + f"{(data[i + 1] | 0xFF00):#06x}"[4:6]
            + f"{(data[i + 2] | 0xFF00):#06x}"[4:6]
            + f"{(data[i + 3] | 0xFF00):#06x}"[4:6]
        )
        ieee_data.append(struct.unpack(">f", bytes.fromhex(data2str))[0])
    ieee_data.reverse()
    return ieee_data


def quaternion_from_euler(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


class HandsfreeA9ImuNode(Node):
    def __init__(self):
        super().__init__("imu")

        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 921600)
        self.declare_parameter("gra_normalization", True)

        self.port = self.get_parameter("port").get_parameter_value().string_value
        self.baudrate = self.get_parameter("baudrate").get_parameter_value().integer_value
        self.gra_normalization = (
            self.get_parameter("gra_normalization").get_parameter_value().bool_value
        )

        self.imu_pub = self.create_publisher(Imu, "handsfree/imu", qos_profile_sensor_data)
        self.mag_pub = self.create_publisher(
            MagneticField, "handsfree/mag", qos_profile_sensor_data
        )

        self.imu_msg = Imu()
        self.mag_msg = MagneticField()

        self.key = 0
        self.buff = {}
        self.angularVelocity = [0.0, 0.0, 0.0]
        self.acceleration = [0.0, 0.0, 0.0]
        self.magnetometer = [0.0, 0.0, 0.0]
        self.angle_degree = [0.0, 0.0, 0.0]
        self.pub_flag = [True, True]
        self.data_right_count = 0

        self._serial = None
        self._stop = threading.Event()
        self._thread = None

        find_ttyUSB()
        self._open_serial()
        self._start_reader_thread()

    def _open_serial(self):
        try:
            self._serial = serial.Serial(
                port=self.port, baudrate=int(self.baudrate), timeout=0.5
            )
            if self._serial.is_open:
                self.get_logger().info("Serial port opened successfully...")
            else:
                self._serial.open()
                self.get_logger().info("Serial port opened successfully...")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            raise

    def destroy_node(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        try:
            if self._serial is not None and self._serial.is_open:
                self._serial.close()
        except Exception:
            pass
        super().destroy_node()

    def _start_reader_thread(self):
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _read_loop(self):
        period = 1.0 / 300.0
        while rclpy.ok() and not self._stop.is_set():
            try:
                buff_count = self._serial.in_waiting
            except Exception as e:
                self.get_logger().error(f"exception: {e}")
                self.get_logger().error(
                    "IMU connection lost (poor contact or disconnected)."
                )
                rclpy.shutdown()
                return

            if buff_count and buff_count > 0:
                try:
                    buff_data = self._serial.read(buff_count)
                except Exception as e:
                    self.get_logger().error(f"Serial read failed: {e}")
                else:
                    for b in buff_data:
                        self.handleSerialData(b)

            time.sleep(period)

    def handleSerialData(self, raw_byte_int):
        if self.data_right_count > 200000:
            self.get_logger().error("Device data transmission error; exiting.")
            rclpy.shutdown()
            return

        self.buff[self.key] = raw_byte_int
        self.key += 1

        if self.buff.get(0, None) != 0xAA:
            self.data_right_count += 1
            self.key = 0
            return

        if self.key < 3:
            return

        if self.buff.get(1, None) != 0x55:
            self.key = 0
            return

        length = self.buff.get(2, 0)
        if self.key < length + 5:
            return

        self.data_right_count = 0
        data_buff = list(self.buff.values())

        if length == 0x2C and self.pub_flag[0]:
            if checkSum(data_buff[2:47], data_buff[47:49]):
                data = hex_to_ieee(data_buff[7:47])
                self.angularVelocity = data[1:4]
                self.acceleration = data[4:7]
                self.magnetometer = data[7:10]
            else:
                self.get_logger().warn("Checksum failed")
            self.pub_flag[0] = False

        elif length == 0x14 and self.pub_flag[1]:
            if checkSum(data_buff[2:23], data_buff[23:25]):
                data = hex_to_ieee(data_buff[7:23])
                self.angle_degree = data[1:4]
            else:
                self.get_logger().warn("Checksum failed")
            self.pub_flag[1] = False

        else:
            self.get_logger().warn(
                f"No parser implemented for length {length}, or invalid data."
            )
            self.buff = {}
            self.key = 0
            return

        self.buff = {}
        self.key = 0

        self.pub_flag[0] = True
        self.pub_flag[1] = True

        stamp = self.get_clock().now().to_msg()

        self.imu_msg.header.stamp = stamp
        self.imu_msg.header.frame_id = "base_link"

        self.mag_msg.header.stamp = stamp
        self.mag_msg.header.frame_id = "base_link"

        angle_radian = [self.angle_degree[i] * math.pi / 180.0 for i in range(3)]
        qx, qy, qz, qw = quaternion_from_euler(
            angle_radian[0], -angle_radian[1], -angle_radian[2]
        )

        self.imu_msg.orientation.x = float(qx)
        self.imu_msg.orientation.y = float(qy)
        self.imu_msg.orientation.z = float(qz)
        self.imu_msg.orientation.w = float(qw)

        self.imu_msg.angular_velocity.x = float(self.angularVelocity[0])
        self.imu_msg.angular_velocity.y = float(self.angularVelocity[1])
        self.imu_msg.angular_velocity.z = float(self.angularVelocity[2])

        acc_k = math.sqrt(
            self.acceleration[0] ** 2
            + self.acceleration[1] ** 2
            + self.acceleration[2] ** 2
        )
        if acc_k == 0:
            acc_k = 1.0

        if self.gra_normalization:
            self.imu_msg.linear_acceleration.x = float(self.acceleration[0] * -9.8 / acc_k)
            self.imu_msg.linear_acceleration.y = float(self.acceleration[1] * -9.8 / acc_k)
            self.imu_msg.linear_acceleration.z = float(self.acceleration[2] * -9.8 / acc_k)
        else:
            self.imu_msg.linear_acceleration.x = float(self.acceleration[0] * -9.8)
            self.imu_msg.linear_acceleration.y = float(self.acceleration[1] * -9.8)
            self.imu_msg.linear_acceleration.z = float(self.acceleration[2] * -9.8)

        self.mag_msg.magnetic_field.x = float(self.magnetometer[0])
        self.mag_msg.magnetic_field.y = float(self.magnetometer[1])
        self.mag_msg.magnetic_field.z = float(self.magnetometer[2])

        self.imu_pub.publish(self.imu_msg)
        self.mag_pub.publish(self.mag_msg)


def main():
    rclpy.init()
    node = None
    try:
        node = HandsfreeA9ImuNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
