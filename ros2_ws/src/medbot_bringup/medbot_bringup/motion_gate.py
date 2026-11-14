"""Final velocity arbitration. A heartbeat can renew, but never create, a lease."""
import math


class MotionGate:
    def __init__(self, lease_s=0.5, command_s=0.3):
        self.lease_s, self.command_s = lease_s, command_s
        self.mode, self.token = 'STOPPED', ''
        self.last_heartbeat = float('-inf')
        self.commands = {}

    def stop(self):
        self.mode, self.token = 'STOPPED', ''
        self.commands.clear()

    def arm(self, mode, token, now):
        if mode == 'STOPPED':
            self.stop()
            return True
        if mode not in ('AUTO', 'MANUAL') or not token:
            return False
        self.stop()
        self.mode, self.token, self.last_heartbeat = mode, token, now
        return True

    def heartbeat(self, token, now):
        # Check expiry before renewal: a late packet cannot resurrect a lease.
        self.expire(now)
        if self.mode != 'STOPPED' and token == self.token:
            self.last_heartbeat = now

    def command(self, mode, linear, angular, now):
        if math.isfinite(linear) and math.isfinite(angular):
            self.commands[mode] = (now, linear, angular)
        else:
            self.stop()

    def expire(self, now):
        if now - self.last_heartbeat > self.lease_s:
            self.stop()

    def output(self, now):
        self.expire(now)
        stamp, linear, angular = self.commands.get(self.mode, (float('-inf'), 0, 0))
        if self.mode == 'STOPPED' or now - stamp > self.command_s:
            return 0.0, 0.0
        return linear, angular
