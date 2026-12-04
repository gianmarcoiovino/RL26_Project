#!/bin/bash
# Avvia il container del progetto senza wizard.
#
# Uso:  ./docker_run_container.sh [IMAGE_NAME] [CONTAINER_NAME] [HOST_SRC_DIR]
#   default: project-img  project-img_cont  <cartella che contiene officina_project>
#
# La cartella montata si ricava dalla posizione dello script:
#   <HOST_SRC_DIR>/officina_project/project_docker/docker_run_container.sh
#   => <HOST_SRC_DIR>  ->  /home/user/ros2_ws/src  nel container
# Così funziona da qualunque directory e su qualunque PC che cloni il repo.

if [[ "$1" == "--help" || "$1" == "-h" ]]; then
	echo "Usage: $0 [IMAGE_NAME] [CONTAINER_NAME] [HOST_SRC_DIR]"
	exit 0
fi

SCRIPT_DIR="$(cd "$(dirname "$(realpath "$0")")" && pwd)"   # .../officina_project/project_docker
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"                        # .../officina_project
DEFAULT_SRC_DIR="$(dirname "$PROJECT_DIR")"                   # .../RL26project

img_name="${1:-project-img}"
cont_name="${2:-${img_name}_cont}"
src_dir="$(realpath -m "${3:-$DEFAULT_SRC_DIR}")"

# Controlli
if ! docker image inspect "$img_name" > /dev/null 2>&1; then
	echo "[ERROR] Immagine '$img_name' non trovata. Costruiscila con ./docker_build_image.sh"
	exit 1
fi
if [ ! -d "$src_dir" ]; then
	echo "[ERROR] Cartella '$src_dir' inesistente"
	exit 1
fi

# Se il container è già attivo, apri solo una nuova shell (come docker_connect.sh)
if [ "$(docker container inspect -f '{{.State.Running}}' "$cont_name" 2>/dev/null)" == "true" ]; then
	echo "Container '$cont_name' già attivo: apro un nuovo terminale"
	exec docker container exec -it "$cont_name" bash
fi

echo "Immagine : $img_name"
echo "Container: $cont_name"
echo "Mount    : $src_dir  ->  /home/user/ros2_ws/src"

xhost +local:root > /dev/null
docker run --privileged --rm -it \
	--name="$cont_name" \
	--net=host \
	--env="DISPLAY=$DISPLAY" \
	--volume="/tmp/.X11-unix:/tmp/.X11-unix:ro" \
	--volume="$src_dir:/home/user/ros2_ws/src" \
	"$img_name"
xhost -local:root > /dev/null
