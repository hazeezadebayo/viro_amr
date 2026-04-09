#!/bin/bash

# Viro AMR Kill Script (Viro Nav)
PROJECT_ROOT=$(pwd)
DOCKER_DIR="${PROJECT_ROOT}/docker"

docker compose -f "${DOCKER_DIR}/docker-compose.yml" down --remove-orphans
echo "Viro Nav system stopped and containers removed."
