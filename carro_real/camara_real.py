#!/usr/bin/python3
"""Cámara USB del carro -> /image_raw/compressed (JPEG), para la consola web."""
import array
import glob
import re
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def abrir():
    """Primera /dev/videoN que entregue imagen (la Pi 5 tiene otras que no son cámaras)."""
    nums = sorted(int(re.search(r'\d+$', d).group()) for d in glob.glob('/dev/video[0-9]*'))
    for n in nums:
        cap = cv2.VideoCapture(n, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if cap.isOpened() and cap.read()[0]:
            return n, cap
        cap.release()
    return None, None


def main():
    rclpy.init()
    nodo = Node('camara_real')
    pub = nodo.create_publisher(CompressedImage, '/image_raw/compressed', qos_profile_sensor_data)
    cap, t_pub = None, 0.0
    try:
        while rclpy.ok():
            if cap is None:
                n, cap = abrir()
                if cap is None:
                    nodo.get_logger().warn('No encuentro la cámara USB (se puede manejar sin ella)',
                                           throttle_duration_sec=30.0)
                    time.sleep(3.0)
                    continue
                nodo.get_logger().info(f'Cámara en /dev/video{n}')
            ok, img = cap.read()
            if not ok:
                cap.release()
                cap = None
                continue
            if time.monotonic() - t_pub < 1.0 / 15.0:
                continue
            t_pub = time.monotonic()
            m = CompressedImage()
            m.header.stamp = nodo.get_clock().now().to_msg()
            m.format = 'jpeg'
            j = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 60])[1]
            m.data = array.array('B', j.tobytes())
            pub.publish(m)
    except KeyboardInterrupt:
        pass
    except Exception as e:  # noqa: BLE001  (al cerrar, publish falla con el contexto apagado)
        if rclpy.ok():
            raise e


if __name__ == '__main__':
    main()
