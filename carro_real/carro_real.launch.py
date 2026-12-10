"""
Carro REAL (Yahboom MicroROS-Pi5). Corre en la Raspberry, dentro del docker Humble de Yahboom;
lo lanza en_la_pi.sh. Es robot_yahboom.launch.py sin Gazebo:

    celular ─► volante_web ─► /cmd_vel_teleop ─┐
               wall_follow ─► /cmd_vel_auto  ──┴─► aeb_mux ─► /cmd_vel ─► placa microROS
                                                     ▲ /scan, /odom_raw (placa microROS)

El carro real publica la odometría en /odom_raw (no en /odom): por eso los remaps.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

AQUI = os.path.dirname(os.path.abspath(__file__))
ODOM = [('/odom', '/odom_raw')]


def nodo(script, **kw):
    return Node(executable=os.path.join(AQUI, script), output='screen', **kw)


def generate_launch_description():
    v = ParameterValue(LaunchConfiguration('v_max'), value_type=float)
    w = ParameterValue(LaunchConfiguration('w_max'), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument('v_max', default_value='0.3', description='tope de velocidad [m/s]'),
        DeclareLaunchArgument('w_max', default_value='2.0', description='tope de giro [rad/s]'),
        # Si el AEB se cae, se apaga todo
        nodo('aeb_mux.py', remappings=ODOM, on_exit=Shutdown(), parameters=[{
            'modo': 'teleop', 'frente': 0.118, 'atras': 0.0805, 'semiancho': 0.0765,
            'v_lim': v, 'w_lim': w,
            # más conservador que en Gazebo: LiDAR, serial, motores e inercia reales
            'ttc_threshold': 0.8, 't_latency': 0.25, 'a_max': 1.0, 'timeout_teleop': 0.5}]),
        nodo('wall_follow.py', parameters=[{
            'activo': False, 'v_max': v, 'v_min': 0.12, 'v_estrecho': 0.2}]),
        nodo('camara_real.py'),
        nodo('volante_web.py', remappings=ODOM, parameters=[{
            'real': True, 'ip': os.environ.get('IP_CARRO', ''), 'aviso_url_s': 6.0,
            'v_max': v, 'w_max': w, 'timeout': 0.5, 'carpeta_cert': os.path.join(AQUI, 'cert')}]),
    ])
