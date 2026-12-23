# arm_mobile 로컬 Launch 체인 정리

## 1. 무엇을 실행하는가

이번에 추가한 실행 진입점은 아래입니다.

```bash
ros2 launch frjoco_bringup arm_mobile/bringup.launch.py
```

이 체인은 다음을 포함합니다.

- `arm_sdk` 기반 arm bringup
- `mobile_sdk` 기반 mobile bringup
- `moveit_ros_move_group` 기반 MoveIt
- `robot_localization` EKF + Nav2 주요 노드
- `robot_web_interface` 기반 WEB UI
- `arm_teleop.py` helper node

이 체인은 의도적으로 아래를 제외합니다.

- `gripper_sdk`
- `topic_pick_place.py`
- `sensors.launch.py`
- pick and place 실행 경로


## 2. 실행에 필요한 하드웨어

### 2.1 최소 하드웨어: arm + mobile + WEB UI 수동 제어

이 정도만 하려면 아래가 필요합니다.

- PC 1대
  - Ubuntu + ROS 2 Jazzy 권장
  - 브라우저 접속 가능
- 모바일 베이스
  - `mobile_sdk`가 붙는 front/rear 모터 드라이버
  - 기본 설정 기준 시리얼 포트 2개
    - `/dev/ttyUSB0`
    - `/dev/ttyUSB1`
- 로봇팔
  - `arm_sdk`가 붙는 4축 actuator
  - 기본 설정 기준
    - backend: `myactuator`
    - CAN channel: `0`
    - baudrate: `1000000`
    - motor id: `1, 2, 3, 4`
- 전원
  - arm, mobile 드라이버 모두 충분한 전원 필요

현재 로컬 `arm_mobile` launch는 arm 쪽 세부 파라미터를 상위에서 다시 노출하지 않았습니다. 따라서 실제 arm 하드웨어가 아래 기본값과 다르면 그대로는 맞지 않을 수 있습니다.

- CAN channel `0`
- baudrate `1000000`
- motor id `1, 2, 3, 4`

반면 mobile 쪽 포트는 상위 launch에서 바꿀 수 있습니다.

- `mobile_port_front`
- `mobile_port_rear`


### 2.2 MoveIt까지 쓰려면

추가 하드웨어는 필수는 아닙니다. 다만 아래가 전제입니다.

- arm joint state가 정상적으로 올라와야 함
- TF가 정상이어야 함
- `arm_controller`가 떠 있어야 함

즉 MoveIt은 추가 센서보다 arm/mobile bringup이 정상이어야 의미가 있습니다.


### 2.3 Nav2까지 실제로 쓰려면

여기서부터는 하드웨어 요구가 늘어납니다.

- wheel odom
  - 현재 `mobile_sdk`에서 `/mobile/diff_drive_controller/odom`
- IMU
  - 현재 EKF 설정은 아래 두 토픽을 기대합니다.
    - `/livox/imu`
    - `/d455/d455/imu`
- 2D 장애물 입력
  - 현재 Nav2 파라미터는 `/scan`을 기대합니다.
- 맵 또는 localization 경로
  - 현재 `arm_mobile/navigation.launch.py`는 Nav2 주요 노드는 띄우지만
  - map server, amcl, SLAM launch까지 같이 띄우지는 않습니다.

즉 지금 로컬 `arm_mobile` 체인에서 Nav2는 "노드가 뜨는 것"과 "실제 자율주행이 완성되는 것"이 다릅니다.


## 3. 현재 로컬 환경 상태

실제 셸에서 확인한 값은 아래와 같습니다.

### 3.1 현재 셸

- `ROS_DISTRO=jazzy`
- `ROS_VERSION=2`
- `Python 3.12.3`
- `python3=/usr/bin/python3`
- `CONDA_DEFAULT_ENV=` 비어 있음
- `CONDA_PREFIX=` 비어 있음

즉 지금 이 셸에서는 conda가 활성화되어 있지 않습니다.


### 3.2 현재 source 상태의 핵심 문제

현재 `AMENT_PREFIX_PATH`는 아래를 먼저 보고 있습니다.

- `/home/lim-hyun-su/ros2_ws/install/robot_sdk_common`
- `/home/lim-hyun-su/ros2_ws/install/mobile_sdk`
- `/home/lim-hyun-su/ros2_ws/install/gripper_sdk`
- `/home/lim-hyun-su/ros2_ws/install/arm_sdk`
- `/opt/ros/jazzy`

즉 현재 셸은 `frjoco_ws/install`이 아니라 `ros2_ws/install` 쪽 `arm_sdk`, `mobile_sdk`를 먼저 보고 있습니다.

실제로 현재 셸에서 확인한 결과:

- `ros2 pkg prefix arm_sdk` → `/home/lim-hyun-su/ros2_ws/install/arm_sdk`
- `ros2 pkg prefix mobile_sdk` → `/home/lim-hyun-su/ros2_ws/install/mobile_sdk`
- `ros2 pkg prefix frjoco_bringup` → `Package not found`
- `ros2 pkg prefix mobile_manipulator_moveit_config` → `Package not found`
- `ros2 pkg prefix robot_web_interface` → `Package not found`
- `ros2 pkg prefix robot_nav2` → `Package not found`

이건 매우 중요합니다. 지금 상태 그대로는 `arm_mobile/bringup.launch.py`를 실행할 수 없습니다. 이유는 새 launch 파일이 `frjoco_ws` source에만 추가되었고, 현재 셸이 그 install space를 보지 않기 때문입니다.


### 3.3 `frjoco_ws`를 source하면 달라지는 점

아래처럼 source하면 해당 패키지들은 정상 인식됩니다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/lim-hyun-su/frjoco_ws/install/setup.bash
```

그 상태에서 확인한 결과:

- `frjoco_bringup` 인식됨
- `mobile_manipulator_moveit_config` 인식됨
- `robot_web_interface` 인식됨
- `robot_nav2` 인식됨

즉 실행은 반드시 `frjoco_ws/install`을 source한 셸에서 해야 합니다.


### 3.4 현재 빠져 있는 외부 런타임 패키지

현재 셸과 `frjoco_ws/install` source 상태 둘 다에서 아래 패키지는 잡히지 않았습니다.

- `rosbridge_server`
- `web_video_server`
- `rosapi`

이건 WEB UI 실행에 직접 영향을 줍니다.

- `robot_web_interface/launch/web_interface.launch.py`는 실제로 위 세 패키지를 사용합니다.
- 그런데 현재 환경에서는 세 패키지가 보이지 않습니다.

추가로 선언과 실제 사용 사이 차이도 있습니다.

- `robot_web_interface/package.xml`에는
  - `rosbridge_server`
  - `web_video_server`
  만 선언되어 있습니다.
- 하지만 launch 파일은 `rosapi`도 사용합니다.

즉 현재 WEB UI 쪽은 "실행 코드가 요구하는 런타임"과 "package.xml 선언" 사이에도 차이가 있습니다.


## 4. conda를 써도 되는가

짧게 말하면:

- conda는 지금 문제의 본질적인 해결책이 아닙니다.

이유는 아래와 같습니다.

- 지금 문제는 conda Python 패키지 문제가 아니라
- `ROS distro 일관성`
- `workspace overlay 순서`
- `ROS 패키지 설치 유무`
- `하드웨어 드라이버 접근`
  쪽이기 때문입니다.

### 현재 판단

- 현재 ROS는 `Jazzy`
- Python도 `3.12`
- `/opt/ros/jazzy` 기준으로 돌아가고 있음

따라서 이 프로젝트는 적어도 지금 로컬 머신에서는 **Jazzy 기준으로 맞춰서 실행하는 쪽**이 가장 현실적입니다.

### conda 사용에 대한 권장

- conda를 굳이 써야 한다면
  - ROS 실행 셸에서는 비활성화 상태를 유지하는 편이 안전합니다.
- 특히 `rclpy`, `pluginlib`, `ros2_control`, MoveIt, Nav2는
  - system Python/ROS ABI와 엮여 있어서
  - conda가 중간에 끼면 문제 추적이 더 어려워집니다.

즉 이 스택은 "conda로 해결"보다 "깨끗한 ROS 셸"이 더 중요합니다.


## 5. Humble/Jazzy 중 무엇을 써야 하나

현재 기준에서는 **한 셸에서 하나의 ROS distro만** 써야 합니다.

하면 안 되는 것:

- Humble과 Jazzy를 같은 셸에 섞어 source
- Humble로 빌드한 패키지와 Jazzy install space를 혼용
- Jazzy 환경 위에 Humble binary나 overlay를 섞는 것

현재 머신에서 확인된 사실은 아래입니다.

- `/opt/ros/jazzy` 존재
- 현재 `ROS_DISTRO=jazzy`
- arm/mobile SDK도 현재는 Jazzy 쪽 환경에서 보임

그래서 현재 선택지는 사실상 두 가지입니다.

### 권장 1. 네이티브 Jazzy로 통일

이게 가장 현실적입니다.

- `/opt/ros/jazzy`
- `/home/lim-hyun-su/frjoco_ws/install`

이 두 개만 clean shell에서 쓰는 방식입니다.

### 대안 2. Docker

Docker는 가능은 합니다. 다만 하드웨어가 붙는 순간 난도가 높아집니다.

- USB serial pass-through
- CAN 장치 pass-through
- 카메라 access
- host network
- RViz/X11

즉 "재현성"만 보면 Docker가 좋지만, 지금처럼 arm/mobile 실기 하드웨어와 WEB UI까지 같이 쓰려면 네이티브가 더 단순합니다.

결론:

- 지금 단계에서는 **Docker보다 native Jazzy 정리**를 먼저 권장합니다.


## 6. 실행 전에 필요한 선행 작업

### 6.1 새 launch 파일은 아직 install space에 없음

현재 `install/frjoco_bringup/share/frjoco_bringup/launch`에는 기존 launch만 있고, 이번에 추가한 `arm_mobile/*`는 아직 들어가 있지 않습니다.

즉 새 파일을 실행하려면 최소한 `frjoco_bringup`는 다시 빌드해야 합니다.

### 6.2 추천 실행 순서

가장 안전한 방법은 새 터미널에서 아래 순서대로 하는 것입니다.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lim-hyun-su/frjoco_ws
colcon build --symlink-install --packages-select arm_sdk mobile_sdk mobile_manipulator_moveit_config robot_nav2 robot_web_interface frjoco_bringup
source /home/lim-hyun-su/frjoco_ws/install/setup.bash
```

최소만 하려면 아래도 가능합니다.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lim-hyun-su/frjoco_ws
colcon build --symlink-install --packages-select frjoco_bringup
source /home/lim-hyun-su/frjoco_ws/install/setup.bash
```

다만 현재 셸이 `ros2_ws/install`를 물고 있어서 혼란이 크므로, 실제로는 clean shell + 관련 패키지 재빌드 쪽을 더 권장합니다.


## 7. 실행 명령

### 7.1 기본 실행

```bash
ros2 launch frjoco_bringup arm_mobile/bringup.launch.py
```

### 7.2 실제 하드웨어 기준 권장 예시

```bash
ros2 launch frjoco_bringup arm_mobile/bringup.launch.py \
  enable_web:=true \
  enable_ekf:=true \
  enable_nav2:=true \
  rviz:=true \
  mobile_port_front:=/dev/ttyUSB0 \
  mobile_port_rear:=/dev/ttyUSB1
```

### 7.3 Nav2 없이 먼저 확인하고 싶을 때

하드웨어 bringup + MoveIt + WEB UI만 먼저 보려면:

```bash
ros2 launch frjoco_bringup arm_mobile/bringup.launch.py \
  enable_web:=true \
  enable_ekf:=false \
  enable_nav2:=false \
  rviz:=true
```

이쪽이 첫 확인용으로는 더 안전합니다.


## 8. 예상 결과

### 8.1 잘 되면 보일 것

- arm/mobile controller manager 기동
- `arm_controller`, `diff_drive_controller` 기동
- `move_group` 기동
- `cmd_vel_relay` 기동
- WEB UI 접속 가능
- arm trajectory 명령 가능
- mobile 조이스틱 명령 가능

확인 포인트:

- `/joint_states`
- `/arm/arm_controller/joint_trajectory`
- `/mobile/diff_drive_controller/cmd_vel_unstamped`
- `/cmd_vel`


### 8.2 의도적으로 안 되는 것

이번 로컬 launch 체인에서는 아래는 정상 비기능 상태입니다.

- gripper action
- pick and place 실행
- YOLO 타겟 처리
- sensor bringup

즉 WEB UI에서 gripper / pick&place 버튼이 보이더라도 동작하지 않아도 이상이 아닙니다.


### 8.3 현재 구조상 예상되는 제한

#### WEB UI 관련

- `rosbridge_server`, `web_video_server`, `rosapi`가 현재 설치되어 있지 않으면 WEB UI launch 단계에서 실패합니다.
- sensors launch를 포함하지 않았기 때문에 영상 패널은 비거나 에러일 수 있습니다.
- `robot_description` 패널은 현재 구성상 기대만큼 완전하게 채워지지 않을 가능성이 있습니다.

#### Nav2 관련

- 현재 local `navigation.launch.py`는 Nav2 주요 노드는 띄우지만
- map server / AMCL / SLAM까지 같이 띄우지 않습니다.
- 또한 Nav2 파라미터는 `/scan`을 기대합니다.

즉 현재 launch에서 Nav2는

- 노드가 뜨는 것
- 실제로 목표점 주행이 되는 것

사이에 차이가 있습니다.

#### EKF 관련

현재 EKF는 아래 입력을 기대합니다.

- `/mobile/diff_drive_controller/odom`
- `/livox/imu`
- `/d455/d455/imu`

IMU가 없으면 EKF 품질이 떨어지거나 launch 후 경고가 날 수 있습니다.


## 9. 현재 상태에 대한 판단

현재 이 프로젝트를 실행하는 데 가장 큰 차이는 코드보다 환경입니다.

정리하면:

1. 새 `arm_mobile` launch는 source에는 추가됐지만 아직 build/install 반영이 필요합니다.
2. 현재 셸은 `frjoco_ws`가 아니라 `/home/lim-hyun-su/ros2_ws/install` overlay를 먼저 보고 있습니다.
3. WEB UI 필수 런타임인 `rosbridge_server`, `web_video_server`, `rosapi`가 현재 보이지 않습니다.
4. 현재 머신 기준으로는 Humble 혼용보다 **Jazzy 단일 환경으로 정리**하는 것이 맞습니다.
5. conda는 현재 문제를 해결해주지 않습니다.

실행 우선순위를 추천하면 아래 순서가 맞습니다.

1. clean shell에서 `Jazzy + frjoco_ws/install`만 source
2. `frjoco_bringup` 포함 관련 패키지 재빌드
3. WEB UI 외부 패키지 설치 여부 확인
4. 먼저 `enable_nav2:=false enable_ekf:=false`로 arm/mobile/web만 확인
5. 그 다음 Nav2/EKF를 켜서 범위를 넓히기
