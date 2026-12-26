import unittest
from unittest.mock import Mock
from time import monotonic
from race_control import Race


class Tests(unittest.TestCase):
    def setUp(self):
        node = Mock()
        node.count_publishers.return_value = 1
        node.get_clock.return_value.now.return_value.to_msg.return_value = __import__(
            'builtin_interfaces.msg', fromlist=['Time']).Time(sec=1)
        now = monotonic()
        self.r = Race(node, {k: (now,v) for k,v in dict(status=[15,True,[]], pose=(0,0,0),
            speed=(0,0), scan=[[0,2]]*4, frame=b'jpeg', lane=.1, red=False).items()})
        self.r.ready = True
        self.r.checked = now
        result = self.r.switch.call_async.return_value
        result.done.return_value = True
        result.exception.return_value = None
        result.result.return_value.success = True

    def start(self):
        token = self.r.token
        self.assertTrue(self.r.request('start',token))
        self.assertFalse(self.r.request('start',token))
        self.r.tick()
        self.assertEqual(self.r.phase,'running')
        self.assertTrue(self.r.request('pulse',token))
        v = self.r.pub.publish.call_args.args[0].twist
        self.assertEqual(v.linear.x,.1)
        self.assertLess(v.angular.z,0)

    def test_stop(self):
        self.start()
        self.r.request('stop','')
        self.assertEqual(self.r.pub.publish.call_args.args[0].twist.linear.x,0)
        self.assertFalse(self.r.switch.call_async.call_args.args[0].data)

    def test_no_arm(self):
        self.r.samples['status'] = (monotonic(),[4,False,[]])
        self.assertFalse(self.r.request('start',self.r.token))
        self.r.pub.publish.assert_not_called()

    def test_disconnect(self):
        self.start()
        self.r.deadline = 0
        self.r.tick()
        self.assertEqual(self.r.phase,'stopping')

    def test_obstacle(self):
        self.start()
        self.r.samples['scan'] = (monotonic(), [[0,.5]]*5+[[0,-2]]*5)
        self.r.tick()
        self.assertEqual(self.r.phase,'stopping')

    def test_stale(self):
        for k in self.r.samples:
            orig = self.r.samples[k]
            self.r.samples[k] = (0,orig[1])
            self.assertFalse(self.r.request('start',self.r.token))
            self.r.samples[k] = orig
