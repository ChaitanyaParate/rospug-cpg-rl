#!/usr/bin/env bash
# ==============================================================================
# Setup Script: ROSpug RL (Ubuntu / Linux)
# Run from the workspace root (where docker-compose.yml lives):
#   chmod +x setup_linux.sh && ./setup_linux.sh
# ==============================================================================

set -e

# --- Colors ---
RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'
CYAN='\033[0;36m'; BOLD='\033[1m'; NC='\033[0m'

echo -e "${CYAN}
╔══════════════════════════════════════════════════════════════╗
║     ROSpug RL — Ubuntu/Linux Setup                           ║
║     ROS Melodic  ·  MuJoCo  ·  PyTorch CUDA  ·  Docker      ║
╚══════════════════════════════════════════════════════════════╝
${NC}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE_NAME="rospug-rl:latest"
CONTAINER_NAME="rospug_dev"

# ------------------------------------------------------------------------------
# Step 1: Verify NVIDIA Drivers
# ------------------------------------------------------------------------------
echo -e "${BOLD}[Step 1/4]${NC} Verifying NVIDIA GPU drivers..."
if ! command -v nvidia-smi &> /dev/null; then
    echo -e "${RED}✗  nvidia-smi not found. Installing NVIDIA drivers...${NC}"
    sudo ubuntu-drivers autoinstall
    echo -e "${YELLOW}⚠  Drivers installed. Please REBOOT and re-run this script.${NC}"
    exit 1
fi
echo -e "${GREEN}✓  GPU: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader)${NC}"

# ------------------------------------------------------------------------------
# Step 2: Check Docker + Docker Compose
# ------------------------------------------------------------------------------
echo -e "\n${BOLD}[Step 2/4]${NC} Checking Docker Engine..."
if ! command -v docker &> /dev/null; then
    echo -e "${CYAN}  Installing Docker...${NC}"
    curl -fsSL https://get.docker.com -o /tmp/get-docker.sh
    sudo sh /tmp/get-docker.sh && rm /tmp/get-docker.sh
    sudo usermod -aG docker "$USER"
    echo -e "${GREEN}✓  Docker installed.${NC}"
else
    echo -e "${GREEN}✓  Docker: $(docker --version)${NC}"
fi

# Docker Compose v2 (plugin)
if ! docker compose version &> /dev/null; then
    echo -e "${CYAN}  Installing Docker Compose plugin...${NC}"
    sudo apt-get update -qq
    sudo apt-get install -y docker-compose-plugin
    echo -e "${GREEN}✓  Docker Compose installed.${NC}"
else
    echo -e "${GREEN}✓  Docker Compose: $(docker compose version --short)${NC}"
fi

# ------------------------------------------------------------------------------
# Step 3: Install & Configure NVIDIA Container Toolkit
# ------------------------------------------------------------------------------
echo -e "\n${BOLD}[Step 3/4]${NC} Checking NVIDIA Container Toolkit..."
if ! dpkg -l | grep -q nvidia-container-toolkit; then
    echo -e "${CYAN}  Adding NVIDIA package repos...${NC}"
    curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | \
        sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
    curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
        sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
        sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list > /dev/null
    sudo apt-get update -qq
    sudo apt-get install -y nvidia-container-toolkit
    sudo nvidia-ctk runtime configure --runtime=docker
    sudo systemctl restart docker
    echo -e "${GREEN}✓  NVIDIA Container Toolkit installed and configured.${NC}"
else
    echo -e "${GREEN}✓  NVIDIA Container Toolkit already installed.${NC}"
fi

# ------------------------------------------------------------------------------
# Step 4: Build image and start the container
# ------------------------------------------------------------------------------
echo -e "\n${BOLD}[Step 4/4]${NC} Building Docker image and starting container..."
cd "${SCRIPT_DIR}"

# Grant X11 display access for GUI (MuJoCo viewer, Gazebo)
echo -e "${CYAN}  Granting X11 display access...${NC}"
xhost +local:docker 2>/dev/null || xhost +local:root

# Check if image already exists; if not, build it
if docker images --format "{{.Repository}}:{{.Tag}}" | grep -q "^${IMAGE_NAME}$"; then
    echo -e "${GREEN}✓  Image already built: ${IMAGE_NAME}${NC}"
    echo -e "${CYAN}  Tip: To rebuild from scratch run: docker compose build --no-cache${NC}"
else
    echo -e "${CYAN}  Building ${IMAGE_NAME} — this may take 10-20 min on first run...${NC}"
    docker compose build
    echo -e "${GREEN}✓  Image built successfully.${NC}"
fi

# Start (or restart) the persistent container
if docker ps -a --format "{{.Names}}" | grep -q "^${CONTAINER_NAME}$"; then
    echo -e "${CYAN}  Container '${CONTAINER_NAME}' already exists. Starting it...${NC}"
    docker start "${CONTAINER_NAME}" 2>/dev/null || true
else
    echo -e "${CYAN}  Creating and starting container '${CONTAINER_NAME}'...${NC}"
    docker compose up -d
fi

echo -e "${YELLOW}
  ┌─────────────────────────────────────────────────────────┐
  │  Container '${CONTAINER_NAME}' is running.                      │
  │                                                         │
  │  Workspace is mounted at: /root/pug_ws                  │
  │                                                         │
  │  To open a shell:                                       │
  │    docker exec -it ${CONTAINER_NAME} bash                       │
  │                                                         │
  │  Quick commands inside the container:                   │
  │    rl-python pug_rl/visualize.py    # MuJoCo viewer     │
  │    rl-python pug_rl/train.py        # PPO training      │
  │    tb                               # TensorBoard       │
  │                                                         │
  │  To stop the container:                                 │
  │    docker stop ${CONTAINER_NAME}                                │
  └─────────────────────────────────────────────────────────┘
${NC}"

# Drop into an interactive shell immediately
echo -e "${GREEN}  Dropping into container shell...${NC}\n"
docker exec -it "${CONTAINER_NAME}" bash
