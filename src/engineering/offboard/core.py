"""Flight execution and reference geometry; no ROS or PX4 parameter access."""
from dataclasses import dataclass, field, replace
from enum import Enum
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


@dataclass
class Reference:
    p: np.ndarray
    v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    a: np.ndarray = field(default_factory=lambda: np.zeros(3))
    yaw: float = 0.
    yaw_rate: float = 0.

    def stopped(self):
        return Reference(self.p.copy(), yaw=self.yaw)


@dataclass
class Alignment:
    """Fixed planning odom -> PX4 ROS local frame, established at rest."""
    r: np.ndarray
    t: np.ndarray
    yaw: float

    @classmethod
    def at_rest(cls, planning_p, planning_yaw, fcu_p, fcu_yaw):
        yaw = wrap(fcu_yaw - planning_yaw)
        r = rotation(yaw)
        return cls(r, fcu_p - r @ planning_p, yaw)

    def to_fcu(self, ref):
        return Reference(self.r @ ref.p + self.t, self.r @ ref.v,
                         self.r @ ref.a, wrap(ref.yaw + self.yaw), ref.yaw_rate)

    def from_fcu(self, p, v, yaw):
        return Reference(self.r.T @ (p - self.t), self.r.T @ v,
                         yaw=wrap(yaw - self.yaw))


@dataclass
class Settings:
    publish_hz: float = 50.
    takeoff_height: float = .2
    max_speed: float = .2
    max_acceleration: float = .3
    max_jerk: float = .6
    position_tolerance: float = .04
    speed_tolerance: float = .08
    stable_s: float = 1.
    execution_timeout: float = .3
    telemetry_timeout: float = .5
    future_tolerance: float = .05
    pose_pair_tolerance: float = .1
    prestream_s: float = 1.2
    command_timeout: float = 3.
    takeoff_warning_s: float = 15.
    reference_timeout: float = .3


class Profile:
    """Internal takeoff/stop curve; derivatives are not sent as feedforward."""
    def __init__(self, start, end_p, duration):
        self.duration = duration
        self.yaw = start.yaw
        c0, c1, c2 = start.p, start.v * duration, start.a * duration**2 / 2
        d0, d1, d2 = end_p - c0 - c1 - c2, -c1 - 2*c2, -2*c2
        self.c = np.array([c0, c1, c2, 10*d0 - 4*d1 + d2/2,
                           -15*d0 + 7*d1 - d2, 6*d0 - 3*d1 + d2/2])

    def sample(self, elapsed):
        s = min(max(elapsed / self.duration, 0.), 1.)
        p = np.array([s**i for i in range(6)]) @ self.c
        v = np.array([0.] + [i*s**(i-1) for i in range(1, 6)]) @ self.c / self.duration
        a = np.array([0., 0.] + [i*(i-1)*s**(i-2) for i in range(2, 6)]) @ self.c / self.duration**2
        if elapsed >= self.duration:
            v, a = np.zeros(3), np.zeros(3)
        return Reference(p, v, a, self.yaw)

    def check(self, settings):
        # Validate the internally generated curve, not an upstream sample stream.
        previous = None
        dt = self.duration / 100
        for t in np.linspace(0, self.duration, 101):
            ref = self.sample(t)
            if (any(np.asarray(x).shape != (3,) or not np.isfinite(x).all()
                    for x in (ref.p, ref.v, ref.a)) or not math.isfinite(ref.yaw)):
                raise ValueError('内部曲线必须包含有限的位置、速度、加速度和朝向')
            if np.linalg.norm(ref.v) > settings.max_speed + 1e-7:
                raise ValueError('内部曲线速度超限')
            if np.linalg.norm(ref.a) > settings.max_acceleration + 1e-7:
                raise ValueError('内部曲线加速度超限')
            if previous is not None:
                if np.linalg.norm(ref.a - previous.a) > settings.max_jerk * dt + 1e-6:
                    raise ValueError('内部曲线 jerk 超限')
                if np.linalg.norm(ref.v - previous.v - previous.a * dt) > settings.max_jerk * dt**2/2 + 1e-4:
                    raise ValueError('内部曲线速度变化超限')
                prediction = previous.p + previous.v * dt + .5 * previous.a * dt * dt
                if np.linalg.norm(ref.p - prediction) > settings.max_jerk * dt**3/6 + 1e-4:
                    raise ValueError('内部曲线位置变化超限')
            previous = ref


def rise(start, settings):
    d = settings.takeoff_height
    duration = 1.02 * max(1.875*d/settings.max_speed,
                          math.sqrt(5.774*d/settings.max_acceleration),
                          (60*d/settings.max_jerk)**(1/3))
    profile = Profile(start.stopped(), start.p + [0., 0., d], duration)
    profile.check(settings)
    return profile


def brake(start, settings):
    # A diagonal upstream trajectory can exceed the takeoff curve's 3-D speed
    # setting. Allow its initial state while still shaping a controlled stop.
    settings = replace(settings, max_speed=max(settings.max_speed, np.linalg.norm(start.v)),
                       max_acceleration=max(settings.max_acceleration, np.linalg.norm(start.a)))
    if np.linalg.norm(start.v) < 1e-8 and np.linalg.norm(start.a) < 1e-8:
        return Profile(start.stopped(), start.p, 1 / settings.publish_hz)
    duration = max(.2, 2*np.linalg.norm(start.v)/settings.max_acceleration,
                   math.sqrt(10*np.linalg.norm(start.v)/settings.max_jerk),
                   4*np.linalg.norm(start.a)/settings.max_jerk)
    for _ in range(12):
        end = start.p + start.v * duration/2 + start.a * duration**2/12
        profile = Profile(start, end, duration)
        try:
            profile.check(settings)
            return profile
        except ValueError:
            duration *= 1.15
    raise ValueError('无法在运动限制内生成停车参考')


class Phase(str, Enum):
    IDLE = 'IDLE'
    STARTING = 'STARTING'
    TAKEOFF = 'TAKEOFF'
    HOLD = 'HOLD'
    TRACK = 'TRACK'
    BRAKE = 'BRAKE'
    LANDING = 'LANDING'
    RELEASING = 'RELEASING'
    RELEASED = 'RELEASED'


@dataclass
class Telemetry:
    healthy: bool = False
    reason: str = '等待定位与飞控反馈'
    connected: bool = False
    armed: bool = False
    mode: str = ''
    on_ground: bool = False
    planning_p: np.ndarray = field(default_factory=lambda: np.zeros(3))
    planning_yaw: float = 0.
    fcu_p: np.ndarray = field(default_factory=lambda: np.zeros(3))
    fcu_v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    fcu_yaw: float = 0.


@dataclass(frozen=True)
class Command:
    serial: int
    kind: str
    value: object


@dataclass
class Output:
    reference: Reference | None = None
    command: Command | None = None
    feedforward: bool = False


class Flight:
    def __init__(self, settings):
        self.cfg = settings
        self.phase = Phase.IDLE
        self.detail = '待命；启动节点不会解锁'
        self.error = ''
        self.session = 0
        self.alignment = None
        self.current = None
        self.pending = None
        self.serial = 0
        self.command_started = 0.
        self.stage = ''
        self.entered_offboard = False
        self.confirmed_armed = False
        self.stable_since = None
        self.profile = None
        self.profile_started = 0.
        self.settled = False
        self.landing_confirmed = False
        self.release_sent = False
        self.initial_mode = ''
        self.reference_received = None
        self.profile_feedforward = False

    @property
    def uses_feedforward(self):
        return (self.phase == Phase.TRACK or
                (self.phase in (Phase.BRAKE, Phase.RELEASING) and self.profile_feedforward))

    def track(self, now):
        if self.phase != Phase.HOLD or not self.settled or self.error:
            raise ValueError('轨迹执行只能从无错误的稳定悬停开始')
        self.profile = None
        self.current = self.current.stopped()
        self.reference_received = now
        self._phase(Phase.TRACK, '执行外部轨迹；等待参考输入')

    def receive_reference(self, reference, now):
        if self.phase != Phase.TRACK:
            return
        if any(np.asarray(x).shape != (3,) or not np.isfinite(x).all()
               for x in (reference.p, reference.v, reference.a)) or not all(map(math.isfinite, (reference.yaw, reference.yaw_rate))):
            self.source_failed(now, '外部参考包含无效数值')
            return
        self.current = reference
        self.reference_received = now

    def source_failed(self, now, reason):
        if self.phase == Phase.TRACK:
            self._begin_land(now, reason)

    def _phase(self, phase, detail):
        self.phase, self.detail = phase, detail
        self.stable_since, self.settled = None, False

    def _request(self, kind, value, now):
        self.serial += 1
        self.pending = Command(self.serial, kind, value)
        self.command_started = now
        return self.pending

    def _release(self, detail):
        self.pending = None
        self._phase(Phase.RELEASED, detail)

    def takeoff(self, now, telemetry):
        t = telemetry
        if self.phase not in (Phase.IDLE, Phase.RELEASED):
            raise ValueError('当前飞行阶段不能重新起飞')
        if not t.healthy:
            raise ValueError(t.reason)
        if t.armed or not t.on_ground:
            raise ValueError('自动起飞入口只接受已上锁、确认在地面的飞机')
        if np.linalg.norm(t.fcu_v) > self.cfg.speed_tolerance:
            raise ValueError('请静止放置后起飞')
        self.alignment = Alignment.at_rest(t.planning_p, t.planning_yaw,
                                           t.fcu_p, t.fcu_yaw)
        start = Reference(t.planning_p.copy(), yaw=t.planning_yaw)
        self.profile = rise(start, self.cfg)
        self.current = start
        self.session += 1
        self.error = ''
        self.pending = None
        self.stage = 'prestream'
        self.initial_mode = t.mode
        self.entered_offboard = self.confirmed_armed = False
        self.landing_confirmed = self.release_sent = False
        self.profile_started = now
        self._phase(Phase.STARTING, '预发送地面悬停参考')

    def hold(self, now):
        if self.phase == Phase.STARTING:
            self.release(now, '取消起飞准备；不再解锁或上升，交回 Position')
            return
        if self.phase not in (Phase.TAKEOFF, Phase.HOLD, Phase.BRAKE, Phase.TRACK):
            raise ValueError('当前阶段不能请求悬停')
        self.error = ''
        self._stop(now, '减速后在 Offboard 内悬停')

    def _stop(self, now, detail):
        self.profile_feedforward = (self.phase == Phase.TRACK or
                                    (self.phase == Phase.BRAKE and self.profile_feedforward))
        try:
            self.profile = brake(self.current, self.cfg)
        except ValueError as error:
            self._begin_land(now, str(error))
            return
        self.profile_started = now
        self._phase(Phase.BRAKE, detail)

    def land(self, now):
        if self.phase not in (Phase.TAKEOFF, Phase.HOLD, Phase.BRAKE, Phase.TRACK):
            raise ValueError('当前阶段不拥有可降落的自动飞行')
        self._begin_land(now)

    def _begin_land(self, now, error=''):
        self.error = error
        self.profile = None
        # Request Land without waiting for a stop curve. Until the mode is confirmed,
        # keep the last commanded position alive; do not induce Offboard-loss disarm.
        self.current = self.current.stopped()
        self.pending = None
        self.landing_confirmed = False
        prefix = error + '；' if error else ''
        self._phase(Phase.LANDING, prefix + '请求 AUTO.LAND，确认切换前保持最后位置参考')

    def release(self, now, detail='退出执行节点；请求 Position 交接'):
        if self.phase in (Phase.IDLE, Phase.RELEASED):
            return
        self.pending = None
        self.release_sent = False
        self.profile_feedforward = (self.phase == Phase.TRACK or
                                    (self.phase == Phase.BRAKE and self.profile_feedforward))
        # Used for explicit shutdown/start cancellation, never for RC takeover.
        try:
            self.profile = brake(self.current, self.cfg) if self.current is not None else None
        except ValueError:
            self.profile = None
            self.current = self.current.stopped()
        self.profile_started = now
        self._phase(Phase.RELEASING, detail)

    def command_result(self, command, accepted, now, reason=None):
        if self.pending != command:
            return  # A result from an abandoned flight stage cannot advance this session.
        if accepted:
            return  # Confirmation comes from actual state, not service ACK.
        self.pending = None
        self.error = reason or f'飞控拒绝命令：{command.kind}={command.value}'
        if self.phase == Phase.STARTING:
            self.release(now, self.error)
        elif self.phase == Phase.LANDING:
            # Land itself failed. Keep the stream alive for manual takeover,
            # rather than repeatedly requesting Land or triggering loss/disarm.
            self._phase(Phase.HOLD, self.error + '；保持位置参考，请遥控器接管或明确重试降落')
        elif self.phase == Phase.RELEASING:
            if self.confirmed_armed:
                self._begin_land(now, self.error)
            else:
                self.release_sent = True
                self.detail = self.error + '；未确认解锁，不继续起飞，请人工检查模式'

    def _stable(self, now, t):
        target = self.alignment.to_fcu(self.current)
        stable = (np.linalg.norm(t.fcu_p - target.p) <= self.cfg.position_tolerance and
                  np.linalg.norm(t.fcu_v) <= self.cfg.speed_tolerance)
        self.stable_since = (self.stable_since if self.stable_since is not None else now) if stable else None
        self.settled = self.stable_since is not None and now - self.stable_since >= self.cfg.stable_s

    def _sample_profile(self, now):
        if self.profile is not None:
            self.current = self.profile.sample(now - self.profile_started)

    def tick(self, now, t):
        output = Output()
        if self.phase in (Phase.IDLE, Phase.RELEASED):
            return output

        # Landing no longer needs the external localization or reference stream.
        if self.phase == Phase.LANDING and t.connected and t.mode == 'AUTO.LAND':
            self.pending = None
            self.landing_confirmed = True
            self.detail = 'PX4 已接管降落；不再发送 Offboard 参考'
        if self.phase == Phase.LANDING and self.landing_confirmed:
            if not t.connected:
                self._release('降落期间连接中断；由 PX4 继续处理')
            elif not t.armed and t.on_ground:
                self._phase(Phase.IDLE, '已确认落地并上锁')
            elif t.mode != 'AUTO.LAND':
                self._release('降落模式已被接管；不自动恢复')
            return output

        if not t.healthy:
            self.error = t.reason
            self._release(t.reason + '；停止发送，由 PX4 既定失联保护处理')
            return output
        if self.entered_offboard and t.mode != 'OFFBOARD':
            self._release('实际模式已离开 Offboard；释放控制，不自动抢回')
            return output
        if self.confirmed_armed and not t.armed:
            self._release('飞机已上锁；停止当前任务')
            return output
        if self.phase == Phase.STARTING and not self.entered_offboard:
            expected = self.initial_mode if self.stage == 'prestream' else 'OFFBOARD'
            if ((self.stage == 'prestream' and t.mode != expected) or
                    (self.stage == 'mode' and t.mode not in (self.initial_mode, expected)) or
                    t.armed):
                self._release('准备阶段模式或解锁状态被外部改变；取消起飞')
                return output

        if self.phase == Phase.STARTING:
            if self.stage == 'prestream' and now - self.profile_started >= self.cfg.prestream_s:
                self.stage = 'mode'
                output.command = self._request('mode', 'OFFBOARD', now)
                self.detail = '等待实际模式变为 OFFBOARD'
            elif self.stage == 'mode' and t.mode == 'OFFBOARD':
                self.entered_offboard = True
                self.pending = None
                self.stage = 'arm'
                output.command = self._request('arm', True, now)
                self.detail = '等待实际解锁确认'
            elif self.stage == 'arm' and t.armed:
                self.confirmed_armed = True
                self.pending = None
                # Start the reference clock on actual arming confirmation.
                # PX4 handles its motor preparation and takeoff ramp internally.
                self.profile_started = now
                self._phase(Phase.TAKEOFF, '沿平滑位置参考起飞')
        elif self.phase == Phase.TAKEOFF:
            self._sample_profile(now)
            if now - self.profile_started >= self.profile.duration:
                self._stable(now, t)
                if self.settled:
                    stable_since = self.stable_since
                    self._phase(Phase.HOLD, '已稳定起飞；等待任务')
                    self.stable_since, self.settled = stable_since, True
                elif now - self.profile_started > self.cfg.takeoff_warning_s:
                    self.detail = '起飞尚未稳定；保持目标，不自动取消或上锁'
        elif self.phase == Phase.BRAKE:
            self._sample_profile(now)
            if now - self.profile_started >= self.profile.duration:
                self.current = self.current.stopped()
                self._phase(Phase.HOLD, '已停止参考运动；等待实际稳定')
        elif self.phase == Phase.HOLD:
            self._stable(now, t)
        elif self.phase == Phase.TRACK:
            if now - self.reference_received > self.cfg.reference_timeout:
                self.source_failed(now, '轨迹参考停更；请求 PX4 Land')
            elif np.linalg.norm(self.current.v)<1e-6 and np.linalg.norm(self.current.a)<1e-6:
                self._stable(now, t)
            else:
                self.stable_since, self.settled = None, False
        elif self.phase == Phase.LANDING:
            self._sample_profile(now)
            if self.pending is None:
                output.command = self._request('mode', 'AUTO.LAND', now)
        elif self.phase == Phase.RELEASING:
            self._sample_profile(now)
            if not self.entered_offboard and t.mode != 'OFFBOARD':
                self._release('起飞已取消；未获得 Offboard 控制')
                return output
            if not self.release_sent:
                output.command = self._request('mode', 'POSCTL', now)
                self.release_sent = True

        if self.pending is not None and now - self.command_started > self.cfg.command_timeout:
            command = self.pending
            self.command_result(command, False, now,
                                f'等待实际飞控状态超时：{command.kind}={command.value}')
        if self.current is not None:
            output.reference = self.alignment.to_fcu(self.current)
            output.feedforward = self.uses_feedforward
        return output
