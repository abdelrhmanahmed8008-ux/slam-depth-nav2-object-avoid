# ROS 2 Installation Guide for Windows

## Prerequisites
- Windows 10/11 (64-bit)
- Administrative privileges
- Internet connection

## Option 1: Install from Binaries (Recommended)

### Step 1: Download ROS 2
1. Visit https://github.com/ros2/ros2/releases
2. Download the latest ROS 2 Humble/Iron Windows release
3. Choose the file ending in `-win64.zip`

### Step 2: Extract and Install
1. Create a directory: `C:\opt\ros\`
2. Extract the downloaded ZIP to `C:\opt\ros\humble\` (or `iron`)
3. The extracted folder should contain `setup.bat`, `bin`, `lib`, etc.

### Step 3: Install Chocolatey (Package Manager)
Open PowerShell as Administrator and run:
```powershell
Set-ExecutionPolicy Bypass -Scope Process -Force; [System.Net.ServicePointManager]::SecurityProtocol = [System.Net.ServicePointManager]::SecurityProtocol -bor 3072; iex ((New-Object System.Net.WebClient).DownloadString('https://community.chocolatey.org/install.ps1'))
```

### Step 4: Install Dependencies
In PowerShell as Administrator:
```powershell
choco install -y cmake visualstudio2019buildtools vcredist140 python
```

### Step 5: Install Gazebo
```powershell
choco install -y gazebo
```

### Step 6: Install Python Dependencies
```powershell
pip install setuptools distutils wheel
pip install opencv-python numpy scikit-learn
```

### Step 7: Set Environment Variables
Add to System Environment Variables:
- `ROS_DISTRO=humble` (or `iron`)
- `ROS_PYTHON_VERSION=3`
- Add `C:\opt\ros\humble\bin` to PATH
- Add `C:\opt\ros\humble\scripts` to PATH

### Step 8: Verify Installation
Open new PowerShell/CMD and run:
```bash
C:\opt\ros\humble\setup.bat
ros2 --version
```

## Option 2: Install via WSL2 (Linux Environment)

### Step 1: Enable WSL2
In PowerShell as Administrator:
```powershell
dism.exe /online /enable-feature /featurename:Microsoft-Windows-Subsystem-Linux /all /norestart
dism.exe /online /enable-feature /featurename:VirtualMachinePlatform /all /norestart
wsl --set-default-version 2
```

### Step 2: Install Ubuntu
From Microsoft Store, install "Ubuntu 20.04 LTS" or "Ubuntu 22.04 LTS"

### Step 3: Install ROS 2 in WSL
```bash
# Update packages
sudo apt update && sudo apt upgrade -y

# Install ROS 2 Humble
sudo apt install software-properties-common -y
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install ros-humble-desktop -y

# Install Gazebo
sudo apt install ros-humble-gazebo-ros-pkgs -y

# Install Python dependencies
pip3 install opencv-python numpy scikit-learn
```

## After Installation

### For Windows Native Installation:
1. Open PowerShell/CMD
2. Source ROS 2: `C:\opt\ros\humble\setup.bat`
3. Navigate to gigabot workspace: `cd e:\doc\gigabot_rviz`
4. Run setup script: `.\setup.bat`

### For WSL2 Installation:
1. Open Ubuntu terminal
2. Source ROS 2: `source /opt/ros/humble/setup.bash`
3. Navigate to gigabot workspace (mounted from Windows): `cd /mnt/e/doc/gigabot_rviz`
4. Build: `colcon build --packages-select gigabot_rviz`

## Common Installation Issues

### Issue: "ros2 command not found"
**Solution**: Ensure ROS 2 is sourced in the current terminal session

### Issue: "colcon command not found"
**Solution**: Install colcon: `pip install colcon-common-extensions`

### Issue: "Visual Studio Build Tools required"
**Solution**: Install via Chocolatey: `choco install visualstudio2019buildtools`

### Issue: "Gazebo not found"
**Solution**: Install Gazebo separately or use the ROS 2 Gazebo packages

## Verification Commands
```bash
# Check ROS 2 version
ros2 --version

# Check available packages
ros2 pkg list | grep gazebo

# Test Gazebo
ros2 run gazebo_ros gazebo --ros-args -p physics:=ode

# Check Python packages
python -c "import rclpy; print('rclpy OK')"
python -c "import cv2; print('OpenCV OK')"
python -c "import numpy; print('NumPy OK')"
python -c "import sklearn; print('scikit-learn OK')"
```

## Next Steps
After successful installation, return to the main gigabot directory and run:
```bash
.\setup.bat
```

This will build the workspace and prepare it for running the simulation.
