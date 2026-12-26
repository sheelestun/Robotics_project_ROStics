"""One operator session. No mode, arm or parameter changes."""
import secrets
from threading import RLock
from time import monotonic

from geometry_msgs.msg import TwistStamped
from std_srvs.srv import SetBool, Trigger


class Race:
    def __init__(self, node, samples):
        self.node, self.samples = node, samples
        self.lock = RLock()
        self.pub = node.create_publisher(TwistStamped, '/cmd_vel', 1)
        self.check = node.create_client(Trigger, '/robocar/check_ready')
        self.switch = node.create_client(SetBool, '/robocar/enable_control')
        self.phase = 'idle'
        self.reason = ''
        self.session = None
        self.pending = self.poll = None
        self.checked = self.last_poll = -100.
        self.ready = False
        self.token = secrets.token_hex(24)
        self.deadline = 0.

    def block(self, now):
        def read(k, ttl):
            t, v = self.samples.get(k, (-100., None))
            return v if now-t < ttl else None
        status = read('status', 1.4)
        if not status or status[2]:
            return 'Проверьте связь и ошибки Pixhawk'
        if read('pose', .4) is None or read('speed', .4) is None:
            return 'Нет свежей одометрии'
        points = read('scan', .4) or []
        # laser_frame is 13 cm behind the axle and rotated by pi.
        front = [y-.13 for x,y in points if y > 0 and abs(x) < .23]
        if len(front) < 3 or min(front) < .45:
            return 'Проверьте лидар и свободный путь впереди'
        if read('frame', .35) is None:
            return 'Нет кадра камеры'
        if read('lane', .35) is None:
            return 'Не видны обе границы полосы'
        if read('red', .35) is not False:
            return 'Проверьте светофор'
        if status[:2] != [15, True]:
            return 'Ожидание Guided и Arm от оператора'
        if not self.ready or now-self.checked > 1.4 or not self.switch.service_is_ready():
            return 'Нет допуска robocar_runtime'
        if self.node.count_publishers('/cmd_vel') != 1 or not self.pub.get_subscription_count():
            return 'Проверьте источники команд и runtime'
        return ''

    def state(self):
        with self.lock:
            reason = self.block(monotonic())
            return dict(phase=self.phase, reason=reason or self.reason,
                        ready=self.phase == 'idle' and not reason, token=self.token)

    def request(self, action, key):
        with self.lock:
            now = monotonic()
            if action == 'stop':
                self.token = secrets.token_hex(24)
                if self.phase in ('starting','running'):
                    self.stop('Остановлено оператором')
                return True
            if action == 'pulse':
                if self.phase not in ('starting','running') or self.session != key or now >= self.deadline:
                    return False
                self.deadline = now + .8
                return True
            if action != 'start' or key != self.token or self.phase != 'idle' or self.block(now):
                return False
            self.session, self.token = self.token, secrets.token_hex(24)
            self.phase, self.reason = 'starting', ''
            self.start = now
            self.deadline = now + .8
            self.pending = self.switch.call_async(SetBool.Request(data=True))
            return True

    def send(self, speed, yaw):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = speed, yaw
        self.pub.publish(msg)

    def stop(self, reason):
        self.phase, self.reason = 'stopping', reason
        self.session = None
        self.send(0., 0.)
        self.pending = self.switch.call_async(SetBool.Request(data=False))
        self.stopped = monotonic()

    def tick(self):
        with self.lock:
            now = monotonic()
            if self.poll and self.poll.done():
                self.ready = not self.poll.exception() and self.poll.result().success
                self.checked = self.last_poll
                self.poll = None
            if now-self.last_poll > 1.0 and self.poll:
                self.poll.cancel()
                self.poll = None
                self.ready = False
            if not self.poll and now-self.last_poll > .4 and self.check.service_is_ready():
                self.last_poll = now
                self.poll = self.check.call_async(Trigger.Request())
            if self.phase == 'stopping':
                t,s = self.samples.get('status', (-1, None))
                if t > self.stopped and (s[0] == 4 or not s[1]) and self.pending.done():
                    self.phase = 'idle'
                elif now-self.stopped > 1.5:
                    self.reason = 'Остановка не подтверждена! Отключите привод'
                return
            if self.phase == 'idle':
                return
            reason = self.block(now)
            if reason or now >= self.deadline or now-self.start >= 300:
                return self.stop(reason or 'Истекло время или потеряна связь')
            if self.phase == 'starting':
                if now-self.start > 1. or (self.pending.done() and self.pending.exception()):
                    return self.stop('Нет подтверждения запуска')
                if not self.pending.done():
                    return
                if not self.pending.result().success:
                    return self.stop('Runtime отклонил запуск')
                self.phase = 'running'
            error = self.samples['lane'][1]
            if error is None:
                return self.stop('Потеряна полоса')
            self.send(.1, max(-.3, min(.3, -.65*error)))
