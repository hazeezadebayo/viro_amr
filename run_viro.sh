#!/bin/bash

# Viro AMR Run Script (Viro Nav)
PROJECT_ROOT=$(pwd)
DOCKER_DIR="${PROJECT_ROOT}/docker"

case "$1" in
    "build")
        docker compose -f "${DOCKER_DIR}/docker-compose.yml" build
        ;;
    "clean-build")
        docker compose -f "${DOCKER_DIR}/docker-compose.yml" build --no-cache
        ;;
    "up")
        # Ensure X11 access
        xhost +local:docker > /dev/null
        docker compose -f "${DOCKER_DIR}/docker-compose.yml" up -d
        ;;
    "run")
        # Now automated in entrypoint.sh via 'up'
        echo "Simulation is now automated within the container entrypoint."
        echo "Run './run_viro.sh up' to start everything."
        ;;
    "shell")
        # Enter the container with a pre-sourced interactive shell
        docker exec -it viro_amr_container bash
        ;;
    "stop")
        docker compose -f "${DOCKER_DIR}/docker-compose.yml" stop
        ;;
    *)
        echo "Usage: ./run_viro.sh {build|clean-build|up|shell|stop}"
        echo "  build:       Quick rebuild using Docker cache"
        echo "  clean-build: Force rebuild from scratch (fixes cache corruption)"
        echo "  up:          Start the simulation environment"
        echo "  shell:       Enter the running container (automatically sources ROS 2)"
        echo "  stop:        Stop all running containers"
        ;;
esac
