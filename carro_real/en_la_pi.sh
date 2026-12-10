#!/bin/bash
# Corre EN LA RASPBERRY (lo llama carro.sh):  en_la_pi.sh revisar | manejar [v_max:=0.3] | parar
# No modifica nada de Yahboom: usa su misma imagen docker en un contenedor aparte.
DIR=$(cd "$(dirname "$0")" && pwd)
NOMBRE=carro_laura
DOMINIO=${DOMINIO:-20}                       # ROS_DOMAIN_ID de la placa (de fábrica: 20)
IP_CARRO=$(echo "${SSH_CONNECTION:-}" | awk '{print $3}')
IP_CARRO=${IP_CARRO:-10.42.0.1}

parar() { docker stop "$NOMBRE" >/dev/null 2>&1 && echo "Carro detenido."; true; }

preparar() {
  # La imagen que usa Yahboom en su propio script
  IMG=${IMG:-$(grep -v '^ *#' ~/ros2_humble.sh | grep -oE '[^ ]*ros-humble:[^ ]+' | head -1)}
  if [ -z "$IMG" ]; then
    echo "No encontré la imagen ros-humble en ~/ros2_humble.sh. Imágenes que hay:"; docker images; exit 1
  fi
  if ! pgrep -f micro_ros_agent >/dev/null; then
    echo "El agente microROS NO está corriendo. En OTRA terminal del PC:  bash carro.sh agente"; exit 1
  fi
  parar >/dev/null
  while docker inspect "$NOMBRE" >/dev/null 2>&1; do sleep 0.3; done
  # El docker de arranque de Yahboom maneja con el control y también publica /cmd_vel (se
  # saltaría el AEB): se apaga por esta vez. El del agente NO se toca.
  for c in $(docker ps -q); do
    if docker top "$c" | grep -q micro_ros_agent; then continue; fi
    if [ "$(docker inspect -f '{{.Config.Image}}' "$c")" = "$IMG" ]; then
      echo "Apagando el docker del control de Yahboom (vuelve al reiniciar el carro)"
      docker stop -t 2 "$c" >/dev/null
    fi
  done
  OPC=(--rm --name "$NOMBRE" --init --stop-signal SIGINT --net=host --privileged
       -v /dev:/dev -v "$DIR":/carro
       -e ROS_DOMAIN_ID="$DOMINIO" -e IP_CARRO="$IP_CARRO" -e PYTHONUNBUFFERED=1
       -e FASTRTPS_DEFAULT_PROFILES_FILE=/carro/fastdds_udp.xml --entrypoint /bin/bash)
}

ROS='source /opt/ros/humble/setup.bash; exec "$@"'
case "${1:-}" in
  revisar)
    preparar
    docker run -i "${OPC[@]}" "$IMG" -c "$ROS" _ python3 /carro/revisar_carro.py ;;
  manejar)
    shift; preparar
    trap : INT                               # Ctrl+C corta el log y sigue hasta parar
    trap parar EXIT                          # también si se cae el SSH
    trap 'exit 1' HUP TERM
    docker run -d "${OPC[@]}" "$IMG" -c "$ROS" _ ros2 launch /carro/carro_real.launch.py "$@" >/dev/null || exit 1
    echo "En el celular:  https://$IP_CARRO:8443      (Ctrl+C aquí detiene el carro)"
    docker logs -f "$NOMBRE" ;;
  parar) parar ;;
  *) echo "uso: $0 revisar | manejar [v_max:=0.3] | parar"; exit 1 ;;
esac
