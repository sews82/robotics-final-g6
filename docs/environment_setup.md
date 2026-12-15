# 실행 환경 준비

## A. 실습실 PC (주 환경): Isaac Sim 5.1 + WSL2 Ubuntu 22.04 ROS 2 Humble

```
[Windows]     Isaac Sim 5.1 (C:\isaacsim, 내장 ROS 2 Humble 라이브러리)
      ⇅  FastDDS
[WSL2 Ubuntu 22.04]  ROS 2 Humble (/opt/ros/humble) — duckie_sim 노드 실행
```

| 항목 | 값 |
|---|---|
| Isaac Sim | `C:\isaacsim`, VERSION 파일 `5.1.0-rc.19+release.26219.9c81211b.gl` |
| 브리지 내장 라이브러리 | `exts\isaacsim.ros2.bridge\humble`, `...\jazzy` 둘 다 있음 (Windows는 humble 사용) |
| GPU | RTX 3060 12GB, 드라이버 560.94 (Isaac Sim 5.1 테스트 드라이버 580.88보다 낮지만 수업에서 쓰는 설정 그대로 사용) |
| WSL 배포판 | `Ubuntu-22.04` (ROS 2 Humble 설치됨) 사용. 기본 배포판 `Ubuntu`(26.04)는 Isaac Sim 5.1이 지원하지 않아 사용 안 함 |

### 1. WSL 통신 설정 (공식 문서 방법)
관리자 PowerShell. Windows IP는 `ipconfig`, WSL IP는 WSL에서 `hostname -I`.
```powershell
$Windows_IP = "<Windows IP>"
$WSL2_IP = "<WSL IP>"
netsh interface portproxy add v4tov4 listenport=7400 listenaddress=$Windows_IP connectport=7400 connectaddress=$WSL2_IP
netsh interface portproxy add v4tov4 listenport=7410 listenaddress=$Windows_IP connectport=7410 connectaddress=$WSL2_IP
netsh interface portproxy add v4tov4 listenport=9387 listenaddress=$Windows_IP connectport=9387 connectaddress=$WSL2_IP
```
- WSL을 재시작하면 WSL IP가 바뀔 수 있어 다시 설정해야 합니다.
- 공용 PC이므로 작업 후 `netsh interface portproxy reset`으로 지웁니다.
- 12-15 작업에서는 이 설정을 했는지 기록이 없어, 이 단계 없이도 연결되는지는 확인이 필요합니다.

### 2. Isaac Sim 실행 (cmd)
PowerShell이 아니라 **명령 프롬프트(cmd)**에서:
```bat
set isaac_sim_package_path=C:\isaacsim
set ROS_DISTRO=humble
set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set PATH=%PATH%;%isaac_sim_package_path%\exts\isaacsim.ros2.bridge\humble\lib
%isaac_sim_package_path%\isaac-sim.bat --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge
```

### 3. WSL 쪽 준비 (한 번만)
```bash
# PowerShell에서: wsl -d Ubuntu-22.04   (sudo 비밀번호를 모르면 wsl -d Ubuntu-22.04 -u root)
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-opencv ros-humble-rqt-image-view
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
git clone -b IsaacSim-5.1.0 --depth 1 https://github.com/isaac-sim/IsaacSim-ros_workspaces.git ~/IsaacSim-ros_workspaces
cd ~/IsaacSim-ros_workspaces/humble_ws && colcon build --packages-select isaac_ros2_messages
echo "source ~/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash" >> ~/.bashrc
```

### 4. 연결 확인
Isaac Sim에서 **Tools > Robotics > ROS 2 OmniGraphs > Clock** → OK → ▶ Play, WSL에서:
```bash
ros2 topic list
ros2 topic echo /clock --once
```

### 5. 측정값 (12-15)
| 항목 | 값 | 측정 방법 |
|---|---|---|
| 카메라 토픽 | 20.4 Hz (간격 0.046~0.057 s) | `ros2 topic hz /duckie/camera/image_raw` |
| 실시간 비율 | 0.40 (실제 12 s 동안 시뮬레이션 4.83 s) | 카메라 메시지 `header.stamp`(시뮬레이션 시각)와 실제 시계 비교 |
| 뷰포트 | 1280×720, 약 12.6~20 FPS | Isaac Sim 화면 표시 |

실시간 비율 0.40이면 카메라 한 장 사이 시뮬레이션 시간은 약 0.02 s, 즉 시뮬레이션 시간 기준 약 50 Hz로 제어합니다.
`line_follower`의 `search_timeout`(6 s)은 실제 시계 기준이라 시뮬레이션 안에서는 약 2.4 s 동안만 라인을 찾습니다.

### 6.2에서 만든 장면을 5.1에서 열 때 생긴 문제
- 6.2에서 만든 Joint States 그래프를 5.1에서 열면 `/joint_command` 구독은 되지만 `/joint_states` 발행이 되지 않았습니다. 그래프를 지우고 5.1 메뉴(**Tools > Robotics > ROS 2 OmniGraphs > Joint States**, Articulation Root `/World/duckiebot`, Publisher·Subscriber 둘 다 체크)로 다시 만들어 해결했습니다.
- 카메라 그래프와 LED용 ROS2 Service Prim 그래프는 그대로 동작했습니다.

---

## B. 예비 환경 (12-12 개발): Windows 11 + Isaac Sim 6.2 + ROS 2 Jazzy (Pixi)

PowerShell 기준. 이 환경에서 R1을 처음 만들고 확인했습니다.

1. 도구: `winget install --id Git.Git -e --source winget`, `winget install --id prefix-dev.pixi -e --source winget`, Visual Studio 2022 Build Tools (VCTools 워크로드)
2. Isaac Sim 6.2.0 Windows zip을 [다운로드 페이지](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/download.html)에서 받아 `C:\isaacsim`에 풀고 `.\post_install.bat` → `.\isaac-sim.compatibility_check.bat`
3. ROS 2 작업공간:
   ```powershell
   git clone --branch IsaacSim-6.2.0 --recurse-submodules https://github.com/isaac-sim/IsaacSim-ros_workspaces.git
   cd IsaacSim-ros_workspaces\jazzy_ws
   pixi install
   pixi run build
   ```
4. 실행: 터미널 1 `pixi run zenoh`, 터미널 2 `pixi run sim` (Isaac Sim), 나머지 터미널은 `Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass` → `pixi shell` 안에서 `python duckie_drive.py` 등 실행

측정값 (RTX 5060 8GB): Duckiebot + 카메라 640×480 발행 시 전용 GPU 메모리 2.8/8.0 GB, 카메라 토픽 약 46 Hz.
