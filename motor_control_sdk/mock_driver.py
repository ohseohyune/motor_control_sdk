import math

from motor_control_sdk.driver_base import MotorDriverBase
from motor_control_sdk.models import DriverStatus, MotorSdkConfig, WheelCommand, WheelState

"""
[ 입력 ]

- 생성자 입력: MotorSdkConfig
    - ticks_per_revolution
    - mock_accel_limit_rad_s2
- 동작 입력: WheelCommand
    - set_command(command)로 좌우 바퀴 목표 속도 입력
- 시간 입력: dt
    - update(dt)에서 경과 시간 입력

[ 실행 흐름 ]

1. MockMotorDriver(config) 생성
- 내부 상태(위치, 속도, 목표 명령)를 0으로 초기화
2. set_command() 호출
- 목표 좌우 바퀴 속도를 저장
3. update(dt) 반복 호출
- 현재 속도를 목표 속도 쪽으로 조금씩 변경
- 변경된 속도로 바퀴 위치를 누적 계산
4. read_state() 호출
- 현재 위치, 속도, 엔코더 tick 반환
5. 필요 시 stop()
- 목표 속도와 현재 속도를 0으로 만듦

[ 출력 ] 

- read_state()의 출력: WheelState
    - left_position_rad
    - right_position_rad
    - left_velocity_rad_s
    - right_velocity_rad_s
    - left_ticks
    - right_ticks
- get_status()의 출력: DriverStatus
    - 드라이버 종류
    - 연결 상태
    - 현재 상태 메시지
    - 목표 좌우 속도

"""

class MockMotorDriver(MotorDriverBase):
    """Simple in-process motor simulation for development without hardware.

    The mock behaves like a limited-acceleration actuator. This makes tests
    more realistic than an instant jump to the target velocity.

    목표 속도를 바로 적용하지 않고, 가속도 제한을 두고 조금씩 목표 속도에 가까워지게 만듦

    """

    def __init__(self, config: MotorSdkConfig) -> None:
        super().__init__(config)
        self._ticks_per_revolution = config.ticks_per_revolution  # 엔코더의 해상도 (1회전당 틱 수)
        self._accel_limit_rad_s2 = config.mock_accel_limit_rad_s2 # 가속도 제한 (rad/s^2)

        self._command = WheelCommand.zero() # 초기 명령은 0으로 설정 (바퀴가 정지 상태에서 시작)

        self._left_position_rad = 0.0 # 바퀴의 현재 위치 (라디안)
        self._right_position_rad = 0.0 # 바퀴의 현재 위치 (라디안)
        self._left_velocity_rad_s = 0.0     # 바퀴의 현재 속도 (rad/s)
        self._right_velocity_rad_s = 0.0    # 바퀴의 현재 속도 (rad/s)

    def set_command(self, command: WheelCommand) -> None:
        self._command = command

    def update(self, dt: float) -> None:
        if dt <= 0.0:
            return

        # 현재 속도에서 목표 속도로 조금씩 이동s
        next_left_velocity = self._step_velocity(
            current_velocity=self._left_velocity_rad_s,
            target_velocity=self._command.left_velocity_rad_s,
            dt=dt,
        )
        next_right_velocity = self._step_velocity(
            current_velocity=self._right_velocity_rad_s,
            target_velocity=self._command.right_velocity_rad_s,
            dt=dt,
        )

        # 위치 업데이트는 사다리꼴 적분으로 계산
        # Trapezoidal integration keeps the position update stable even when the
        # timer period has small jitter.
        self._left_position_rad += 0.5 * (self._left_velocity_rad_s + next_left_velocity) * dt
        self._right_position_rad += 0.5 * (self._right_velocity_rad_s + next_right_velocity) * dt

        self._left_velocity_rad_s = next_left_velocity
        self._right_velocity_rad_s = next_right_velocity

    def read_state(self) -> WheelState:  
        """
        read_state()는 WheelState를 만들어 반환

        - 좌우 바퀴 위치(rad) 
        - 좌우 바퀴 속도(rad/s)
        - 좌우 엔코더 tick 값
        """
        return WheelState(
            left_position_rad=self._left_position_rad,
            right_position_rad=self._right_position_rad,
            left_velocity_rad_s=self._left_velocity_rad_s,
            right_velocity_rad_s=self._right_velocity_rad_s,
            left_ticks=self._rad_to_ticks(self._left_position_rad),
            right_ticks=self._rad_to_ticks(self._right_position_rad),
        )

    def stop(self) -> None:
        self._command = WheelCommand.zero()
        self._left_velocity_rad_s = 0.0
        self._right_velocity_rad_s = 0.0

    # 디버깅용 상태를 DriverStatus로 반환
    def get_status(self) -> DriverStatus:
        return DriverStatus(
            driver_type="mock",
            connected=True,
            state="ready",
            message="Mock driver active.",
            target_left_velocity_rad_s=self._command.left_velocity_rad_s,
            target_right_velocity_rad_s=self._command.right_velocity_rad_s,
        )

    # 속도를 한 번에 얼마나 바꿀지 계산
    def _step_velocity(self, current_velocity: float, target_velocity: float, dt: float) -> float:
        max_delta = self._accel_limit_rad_s2 * dt
        delta = target_velocity - current_velocity

        if delta > max_delta:
            delta = max_delta
        elif delta < -max_delta:
            delta = -max_delta

        return current_velocity + delta

    def _rad_to_ticks(self, position_rad: float) -> int:
        revolutions = position_rad / (2.0 * math.pi)
        return int(round(revolutions * self._ticks_per_revolution))


# Extension point:
# When real hardware is available, create SerialMotorDriver in a new module and
# keep the same MotorDriverBase API so MotorSdkNode can swap drivers by config.
