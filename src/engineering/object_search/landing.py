"""Object-mission completion policy; the existing Offboard owner requests Land."""


class CompletionLanding:
    def __init__(self, dwell_s=2.):
        self.dwell_s = dwell_s
        self.stable_since = None

    def decide(self, now, *, owned, manual, outcome, landing_reason,
               settled, at_goal):
        if not owned or manual or outcome in ('MANUAL', 'RELEASED', 'CANCELED'):
            self.stable_since = None
            return None
        # Exhaustion/no candidate is a mode handover, not another hold timer.
        if landing_reason and outcome != 'REACHED':
            self.stable_since = None
            return landing_reason
        if outcome != 'REACHED' or not settled or not at_goal:
            self.stable_since = None
            return None
        if self.stable_since is None:
            self.stable_since = now
        if now-self.stable_since >= self.dwell_s:
            return '目标位置/航向已到位，连续稳定保持 2 秒'
        return None
