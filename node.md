# 상위 제어 관점의 SDK 노드 정리

## 목적

이 문서는 `mobile_sdk`, `arm_sdk`, `gripper_sdk`에서
"상위 제어 계층이 실제로 붙는 진입점"이 무엇인지 정리한 문서다.

여기서 상위 제어 계층은 예를 들면 아래를 뜻한다.

- Nav2
- MoveIt
- 웹 인터페이스
- teleop 노드
- pick-and-place 로직

중요한 점:

- `mobile_sdk`, `arm_sdk`는 `ros2_control` 기반이라 일반 노드보다 `controller_manager`와 controller가 더 중요하다.
- `gripper_sdk`는 `ros2_control` plugin보다 독립 Python 노드가 중심이다.

즉, 세 패키지가 같은 방식으로 상위 제어와 연결되는 것은 아니다.

또한 이 문서는 **실제 런치 구성을 기준으로만** 본다.
즉 "실제로 어떤 이름의 토픽/액션/서비스가 서로 맞물리느냐"만 평가한다.

## 한눈에 보기

| SDK | 상위 제어가 붙는 핵심 진입점 | 형태 | 상위에서 보내는 대표 명령 | 하위로 연결되는 실제 계층 |
|---|---|---|---|---|
| `mobile_sdk` | `diff_drive_controller` | controller | `cmd_vel` | `MobileSystemInterface -> MDDriver` |
| `arm_sdk` | `arm_controller` | controller | `JointTrajectory` / `FollowJointTrajectory` | `ArmSystemInterface -> ArmDriver` |
| `arm_sdk` | `arm_teleop.py` | helper node | `/arm_teleop/joint_delta`, `/arm_teleop/joint_cmd` | `/arm_controller/joint_trajectory`로 변환 |
| `gripper_sdk` | `gripper_action_server.py` | action server node | `GripperCommand` | `gripper_node.py`로 목표값 전달 |
| `gripper_sdk` | `gripper_node.py` | runtime node | `cmd_position`, `cmd_current`, `enable/disable` | 실제 gripper runtime |

## 구성 평가

실제 코드 기준으로 봤을 때, **SDK 내부 구조 자체는 비교적 일관되지만 패키지 사이 연결 이름에는 중요한 불일치가 있다.**

핵심 평가:

- `mobile_sdk` 내부 연결은 비교적 명확하다. 상위 제어 진입점이 `diff_drive_controller`로 일관된다.
- `arm_sdk` 내부 연결도 비교적 명확하다. 상위 제어 진입점이 `arm_controller`로 모인다.
- `gripper_sdk` 내부 연결도 자체만 보면 단순하다. `gripper_action_server.py -> gripper_node.py` 흐름이 분명하다.
- 하지만 **bringup에서 부여한 namespace와 상위 패키지들이 사용하는 토픽/액션 이름이 서로 안 맞는 부분이 있다.**
- 따라서 "각 SDK 내부 설계"보다 "패키지 사이 wiring"에서 실제 실행 문제가 먼저 날 가능성이 높다.

## 1. `mobile_sdk`

## 결론

`mobile_sdk`에서 상위 제어가 직접 붙는 핵심은 **일반 커스텀 노드가 아니라 `diff_drive_controller`** 다.

즉, 상위 제어 계층은 보통 아래 경로로 들어온다.

```text
Nav2 / Web / Teleop
  -> /cmd_vel 또는 /mobile/diff_drive_controller/cmd_vel_unstamped
  -> diff_drive_controller
  -> MobileSystemInterface
  -> MDDriver
  -> 실제 바퀴 드라이버
```

## 관련 런치 구조

`mobile_sdk/ros2/launch/mobile.launch.py`를 보면 실제로 올라가는 것은 아래다.

- `robot_state_publisher`
- `controller_manager`의 `ros2_control_node`
- `joint_state_broadcaster`
- `diff_drive_controller`

즉 `mobile_sdk`에는 사용자가 직접 명령을 보내는 별도 Python 제어 노드가 없고,
상위 제어는 controller 쪽에 붙는다.

## 상위 제어 진입점

### 1. `diff_drive_controller`

역할:

- 상위에서 받은 `cmd_vel`을 wheel velocity 명령으로 변환
- mobile base 제어의 실질적 상위 인터페이스

대표 입력:

- `/mobile/diff_drive_controller/cmd_vel_unstamped`

대표 출력:

- odometry
- TF
- wheel state

하위 연결:

```text
diff_drive_controller
  -> MobileSystemInterface.write()
  -> MDDriver.writeVelocity()
```

## 내부 하드웨어 브리지

### 2. `ros2_control_node`

형태:

- `controller_manager` 패키지의 노드

역할:

- `mobile_sdk/MobileSystemInterface` plugin 로드
- `diff_drive_controller`와 `joint_state_broadcaster`를 호스팅

중요한 점:

- 이 노드는 존재하지만, 상위 제어가 직접 명령을 보내는 인터페이스는 보통 여기가 아니라 `diff_drive_controller`다.
- 즉 `ros2_control_node`는 기반 인프라에 가깝다.

## 참고 포인트

- `mobile_sdk/ros2/package.xml`을 보면 `diff_drive_controller`, `ros2_control`, `controller_manager` 의존성이 명시되어 있다.
- `mobile_sdk/ros2/config/diff_drive_controller.yaml`에 상위 제어 입력이 최종적으로 어떤 바퀴 그룹으로 매핑되는지 정의되어 있다.

## 2. `arm_sdk`

## 결론

`arm_sdk`에서 상위 제어가 직접 붙는 핵심은 **`arm_controller`** 다.

즉 상위 제어 계층은 보통 아래 경로를 따른다.

```text
MoveIt / Web / pick-and-place / teleop helper
  -> /arm_controller/follow_joint_trajectory 또는 /arm_controller/joint_trajectory
  -> arm_controller
  -> ArmSystemInterface
  -> ArmDriver
  -> 실제 arm motor
```

## 관련 런치 구조

`arm_sdk/ros2/launch/arm.launch.py`에서 실제로 올라가는 것은 아래다.

- `robot_state_publisher`
- `controller_manager`의 `ros2_control_node`
- `joint_state_broadcaster`
- `arm_controller`
- 선택적으로 RViz

즉 mobile과 비슷하게, 핵심 진입점은 custom node가 아니라 controller다.

## 상위 제어 진입점

### 1. `arm_controller`

형태:

- `JointTrajectoryController`

역할:

- 상위 제어가 보낸 joint trajectory를 받아 arm joint command로 풀어냄
- arm 제어의 핵심 상위 인터페이스

대표 입력:

- `/arm_controller/follow_joint_trajectory`
- `/arm_controller/joint_trajectory`

대표 출력:

- `/joint_states`에 반영되는 arm state

하위 연결:

```text
arm_controller
  -> ArmSystemInterface.write()
  -> ArmDriver.writeAll()
```

## 보조 상위 제어 노드

### 2. `arm_teleop.py`

형태:

- helper node

역할:

- 상위 UI나 teleop에서 보내는 간단한 증감/절대값 명령을
  `JointTrajectory`로 바꿔서 `arm_controller`에 전달

입력:

- `/arm_teleop/joint_delta`
- `/arm_teleop/joint_cmd`

출력:

- `/arm_controller/joint_trajectory`

즉 `arm_teleop.py`는 arm을 직접 하드웨어 수준에서 제어하지 않고,
상위 명령을 controller가 이해하는 메시지로 바꾸는 adapter node다.

## 내부 하드웨어 브리지

### 3. `ros2_control_node`

형태:

- `controller_manager` 패키지의 노드

역할:

- `arm_sdk/ArmSystemInterface` plugin 로드
- `arm_controller`와 `joint_state_broadcaster`를 호스팅

중요한 점:

- 상위 제어가 직접 목표를 보내는 실질적 인터페이스는 `arm_controller`다.
- `ros2_control_node`는 그 아래에서 controller와 plugin을 묶는 기반 런타임이다.

## 참고 포인트

- `arm_sdk/ros2/package.xml`을 보면 `joint_trajectory_controller`, `forward_command_controller`, `ros2_control`, `controller_manager` 의존성이 들어 있다.
- `arm_sdk/ros2/config/arm_controllers.yaml`이 상위 trajectory 명령이 어떤 interface로 내려가는지 보여준다.

## 3. `gripper_sdk`

## 결론

`gripper_sdk`는 `arm_sdk`, `mobile_sdk`와 달리
**상위 제어가 붙는 핵심이 실제 Python 노드들**이다.

즉 구조는 아래와 같다.

```text
MoveIt / Web / pick-and-place
  -> gripper_action_server.py
  -> cmd_position
  -> gripper_node.py
  -> 실제 gripper runtime
```

## 관련 런치 구조

`gripper_sdk/ros2/launch/gripper.launch.py`에서 실제로 올라가는 것은 아래 두 노드다.

- `gripper_node.py`
- `gripper_action_server.py`

즉 gripper는 controller 기반이 아니라 노드 기반 진입점이 명확하다.

## 상위 제어 진입점

### 1. `gripper_action_server.py`

형태:

- action server node

역할:

- MoveIt이나 상위 로직이 보내는 `GripperCommand`를 수신
- open/close 비율을 motor별 target position으로 변환
- `gripper_node.py`가 받는 `cmd_position`으로 전달

대표 입력:

- `gripper_cmd` action

대표 출력:

- `cmd_position`
- action feedback/result

이 노드가 gripper의 가장 대표적인 "상위 제어 진입점"이다.

### 2. `gripper_node.py`

형태:

- 실제 runtime node

역할:

- gripper hardware runtime과 직접 연결
- state 발행
- current/position 명령 수신
- enable/disable/mode service 제공

대표 입력:

- `cmd_position`
- `cmd_current`
- `enable`
- `disable`
- `set_mode`

대표 출력:

- `state`

즉 `gripper_node.py`는 상위 제어와 실제 gripper runtime 사이의 직접적인 실행 노드다.

## 4. 정리: 각 SDK에서 상위 제어가 붙는 위치

### `mobile_sdk`

- 상위 제어가 붙는 핵심: `diff_drive_controller`
- 하드웨어 브리지: `ros2_control_node` + `MobileSystemInterface`
- 커스텀 상위 제어 노드: 사실상 없음

### `arm_sdk`

- 상위 제어가 붙는 핵심: `arm_controller`
- 보조 상위 제어 노드: `arm_teleop.py`
- 하드웨어 브리지: `ros2_control_node` + `ArmSystemInterface`

### `gripper_sdk`

- 상위 제어가 붙는 핵심: `gripper_action_server.py`
- 실제 실행 노드: `gripper_node.py`
- `ros2_control` controller 중심 구조는 아님

## 5. 초보자용 한 줄 요약

```text
mobile_sdk: 상위 제어는 diff_drive_controller에 붙는다
arm_sdk: 상위 제어는 arm_controller에 붙는다
gripper_sdk: 상위 제어는 gripper_action_server / gripper_node에 붙는다
```

## 6. 파일 기준으로 다시 보면

읽어볼 가치가 큰 파일:

- `mobile_sdk/ros2/launch/mobile.launch.py`
- `mobile_sdk/ros2/config/diff_drive_controller.yaml`
- `mobile_sdk/ros2/src/mobile_system_interface.cpp`
- `arm_sdk/ros2/launch/arm.launch.py`
- `arm_sdk/ros2/config/arm_controllers.yaml`
- `arm_sdk/ros2/arm_teleop.py`
- `arm_sdk/ros2/src/arm_system_interface.cpp`
- `gripper_sdk/ros2/launch/gripper.launch.py`
- `gripper_sdk/ros2/gripper_node.py`
- `gripper_sdk/ros2/gripper_action_server.py`

## 7. 가장 중요한 구분

이 문서에서 제일 중요한 구분은 이것이다.

```text
mobile/arm:
  상위 제어가 controller에 붙음
  -> ros2_control 중심

gripper:
  상위 제어가 Python node/action server에 붙음
  -> standalone node 중심
```

이 구분을 머리에 넣고 보면,
왜 세 SDK의 구조가 비슷해 보이면서도 실제 제어 방식은 다르게 느껴지는지 이해하기 쉬워진다.
