#!/bin/bash
# Corre EN EL PC. Clave de la Raspberry: yahboom
#   bash carro.sh instalar                copia el código al carro (repetir si cambias un .py)
#   bash carro.sh revisar                 prueba LiDAR/ruedas sin mover el carro
#   bash carro.sh manejar [v_max:=0.5]    AEB + consola web; Ctrl+C detiene el carro
#   bash carro.sh parar                   detiene el carro desde otra terminal
#   bash carro.sh agente                  arranca el agente microROS si no está corriendo
# Si el carro está en otra red:  PI=192.168.1.50 bash carro.sh manejar
set -e
PI=${PI:-10.42.0.1}
USUARIO=${USUARIO:-pi}
AQUI=$(cd "$(dirname "$0")" && pwd)
SCR="$AQUI/../src/mi_robot_diferencial/scripts"
# Una sola conexión compartida: pide la clave una vez cada 10 min
OPC=(-o ControlMaster=auto -o "ControlPath=/tmp/carro-%C" -o ControlPersist=10m
     -o ConnectTimeout=30 -o ServerAliveInterval=15 -o ServerAliveCountMax=8 -o StrictHostKeyChecking=accept-new)
remoto() { ssh -t "${OPC[@]}" "$USUARIO@$PI" "$@"; }

case "${1:-}" in
  instalar)
    mkdir -p "$AQUI/cert"
    if [ ! -f "$AQUI/cert/cert.pem" ]; then
      openssl req -x509 -newkey rsa:2048 -nodes -keyout "$AQUI/cert/key.pem" -out "$AQUI/cert/cert.pem" \
        -days 365 -subj /CN=volante-robot 2>/dev/null
    fi
    remoto 'mkdir -p ~/carro_laura'
    scp -r "${OPC[@]}" "$SCR"/{aeb_mux,wall_follow,volante_web}.py "$AQUI"/{camara_real,revisar_carro}.py \
      "$AQUI/carro_real.launch.py" "$AQUI/fastdds_udp.xml" "$AQUI/en_la_pi.sh" "$AQUI/cert" "$USUARIO@$PI:carro_laura/"
    remoto 'chmod +x ~/carro_laura/*.py ~/carro_laura/*.sh'
    echo "Listo: código copiado al carro." ;;
  revisar|parar) remoto "bash ~/carro_laura/en_la_pi.sh $1" ;;
  manejar) shift; remoto "bash ~/carro_laura/en_la_pi.sh manejar $*" ;;
  agente)  remoto 'sh ~/start_agent_rpi5.sh' ;;
  *) sed -n '2,9p' "$0"; exit 1 ;;
esac
