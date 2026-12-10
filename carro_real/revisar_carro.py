#!/usr/bin/python3
"""Revisa el carro SIN moverlo: que lleguen /scan y /odom_raw, y hacia dónde mira el LiDAR."""
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def minimo(m, grados):
    """Distancia mínima en ±20° alrededor de `grados` (0 = frente, +90 = izquierda)."""
    r = []
    for i, d in enumerate(m.ranges):
        a = math.degrees(m.angle_min + i * m.angle_increment) - grados
        if abs((a + 180) % 360 - 180) <= 20 and m.range_min <= d <= m.range_max:
            r.append(d)
    return f'{min(r):.2f} m' if r else '  --  '


def main():
    rclpy.init()
    n = rclpy.create_node('revisar_carro')
    u, c = {}, {'scan': 0, 'odom': 0}

    def cb(k):
        def f(m):
            u[k] = m
            c[k] += 1
        return f
    n.create_subscription(LaserScan, '/scan', cb('scan'), qos_profile_sensor_data)
    n.create_subscription(Odometry, '/odom_raw', cb('odom'), qos_profile_sensor_data)

    def girar(s):
        t = time.monotonic()
        while time.monotonic() - t < s:
            rclpy.spin_once(n, timeout_sec=0.05)
    girar(3.0)
    c.update(scan=0, odom=0)
    girar(4.0)
    motor, otros = n.count_subscribers('/cmd_vel'), n.count_publishers('/cmd_vel')
    ok = lambda b: ' OK  ' if b else 'FALLA'  # noqa: E731
    print(f"[{ok(c['scan'])}] LiDAR    /scan      {c['scan'] / 4:.0f} Hz (normal: unos 11)")
    print(f"[{ok(c['odom'])}] Ruedas   /odom_raw  {c['odom'] / 4:.0f} Hz (normal: unos 20)")
    print(f"[{ok(motor)}] Motores  /cmd_vel   {'la placa está escuchando' if motor else 'nadie escucha'}")
    print(f"[{ok(not otros)}] Nadie más manda /cmd_vel" + ('' if not otros else f': hay {otros} (¿el control de Yahboom?)'))
    if not (c['scan'] and c['odom'] and motor):
        print('\nOprime RESET en la placa microROS, espera 10 s y repite.')
        return
    print('\nPon la mano a unos 30 cm de cada lado: debe bajar el número de ESE lado.')
    try:
        for _ in range(25):
            girar(1.0)
            m = u['scan']
            print('   '.join(f'{k}: {minimo(m, g)}' for k, g in
                             (('FRENTE', 0), ('IZQUIERDA', 90), ('ATRÁS', 180), ('DERECHA', -90))), flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
