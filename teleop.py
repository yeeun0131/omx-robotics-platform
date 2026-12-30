"""실제 OMX-F를 OMX-L로 조종할 때의 안전 규칙. ROS와 무관한 계산만 있어 따로 시험할 수 있다.

각도 단위는 도(°), 순서는 joint1~5, 그리퍼.
"""
from math import cos, radians, sin

LIMITS = [(-150, 150), (-105, 93), (-88, 94), (-110, 110), (-175, 175), (0, 60)]
SPEEDS = {'slow': 20, 'normal': 60}  # 관절 최고 속도(도/초)
GRIPPER_SPEED = 90
FLOOR = 0.005          # 그리퍼와 손목이 이보다(m) 낮아지는 쪽으로는 움직이지 않는다
STALE = 0.4            # 리더나 팔로워 각도가 이 시간(초)보다 오래되면 정지
MAX_ERROR = 20         # 명령과 실제 각도가 이만큼(도) 벌어진 채
ERROR_TIME = 0.5       # 이 시간(초)이 지나면 정지
NEAR = 5               # 리더와 이 각도(도) 안으로 가까워지면 '따라가는 중'


def lowest_point(q):
    """손목과 그리퍼에서 가장 낮은 점의 높이(m). 공식 URDF 치수를 쓴다."""
    _, q2, q3, q4, q5, grip = (radians(v) for v in q)
    # joint2~4는 모두 y축 회전이라 joint1과 관계없이 옆에서 본 평면에서 계산한다.
    def move(x, z, pitch, dx, dz):
        return x + cos(pitch) * dx + sin(pitch) * dz, z - sin(pitch) * dx + cos(pitch) * dz
    x, z = -0.01125, 0.034 + 0.0635
    x, z = move(x, z, q2, 0.0415, 0.11315)
    elbow = z
    x, z = move(x, z, q2 + q3, 0.162, 0)
    wrist = z - 0.0225
    pitch = q2 + q3 + q4
    points = [elbow - 0.027, wrist]
    for y in (0.0075 + 0.065 * sin(grip), -0.0108 - 0.065 * sin(grip)):
        tip = (0.0287 + 0.0295 + 0.065 * cos(grip), y)
        for edge in (0.021, -0.021):  # 손가락 두께
            local_z = sin(q5) * tip[1] + cos(q5) * edge
            points.append(move(x, z, pitch, tip[0], local_z)[1])
    return min(points)


class Teleop:
    def __init__(self):
        self.active = False
        self.speed = 'slow'
        self.message = ''
        self.command = None
        self.leader = None       # 끊김 없이 이어 붙인 리더 각도
        self.aligned = False
        self.blocked = False
        self._error_since = None

    def update_leader(self, q):
        """±180도 경계를 넘어도 값이 튀지 않게 이어 붙인다."""
        if self.leader is None:
            self.leader = list(q)
        else:
            self.leader = [old + (new - old + 180) % 360 - 180 for old, new in zip(self.leader, q)]

    def start(self, actual, actual_age, leader_age, speed):
        if actual is None or actual_age > STALE:
            self.message = '실제 OMX-F의 각도를 받지 못해 시작할 수 없습니다.'
        elif self.leader is None or leader_age > STALE:
            self.message = 'OMX-L이 연결되지 않아 시작할 수 없습니다.'
        else:
            self.speed = speed if speed in SPEEDS else 'slow'
            self.leader = [(v + 180) % 360 - 180 for v in self.leader]
            self.command = list(actual)
            self.active, self.message = True, ''
            self.aligned = self.blocked = False
            self._error_since = None
        return self.active

    def stop(self, actual, message=''):
        """그 자리에서 멈춘다. 힘은 풀지 않으므로 팔이 떨어지지 않는다."""
        if self.active and actual:
            # 많이 밀려 있던 관절은 현재 위치에, 나머지는 마지막 명령 위치에 멈춘다. 그리퍼는 쥔 힘을 유지한다.
            hold = [a if abs(c - a) > NEAR else c for c, a in zip(self.command, actual)]
            self.command = hold[:5] + [self.command[5]]
        self.active, self.message = False, message
        self.aligned = self.blocked = False
        return self.command

    def step(self, now, dt, actual, actual_age, leader_age):
        """다음 명령 각도를 돌려준다. 보낼 것이 없으면 None."""
        if not self.active:
            return None
        if leader_age > STALE:
            return self.stop(actual, 'OMX-L 연결이 끊겨 정지했습니다.')
        if actual_age > STALE:
            return self.stop(None, 'OMX-F 연결이 끊겨 정지했습니다.')
        if max(abs(c - a) for c, a in zip(self.command[:5], actual[:5])) > MAX_ERROR:
            self._error_since = self._error_since or now
            if now - self._error_since > ERROR_TIME:
                return self.stop(actual, '팔이 명령을 따라가지 못해 정지했습니다. 걸린 곳이 없는지 확인하세요.')
        else:
            self._error_since = None

        goal = self.leader[:5] + [-self.leader[5]]  # 그리퍼는 리더와 부호가 반대
        goal = [min(hi, max(lo, g)) for g, (lo, hi) in zip(goal, LIMITS)]
        diff = [g - c for g, c in zip(goal, self.command)]
        widest = max(abs(d) for d in diff[:5])
        self.aligned = self.aligned or widest < NEAR
        scale = min(1, SPEEDS[self.speed] * dt / widest) if widest else 1
        grip = max(-GRIPPER_SPEED * dt, min(GRIPPER_SPEED * dt, diff[5]))
        arm = [c + d * scale for c, d in zip(self.command, diff[:5])]
        # 바닥에 닿는 방향이면 이번 움직임은 건너뛴다.
        before, after = lowest_point(self.command), lowest_point(arm + [self.command[5]])
        self.blocked = after < FLOOR and after < before
        if self.blocked:
            arm = self.command[:5]
        new = arm + [self.command[5] + grip]
        if lowest_point(new) < FLOOR and lowest_point(new) < lowest_point(arm + [self.command[5]]):
            new[5] = self.command[5]
        self.command = new
        return new

    def status(self):
        if not self.active:
            state = 'stopped'
        elif self.blocked:
            state = 'floor'
        else:
            state = 'following' if self.aligned else 'aligning'
        return {'state': state, 'message': self.message, 'speed': self.speed}
