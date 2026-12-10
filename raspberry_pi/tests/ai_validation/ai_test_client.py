"""AI VALIDATION ONLY: optional/removable tests. No real serial port is opened."""
import copy
import json
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from quadralearn_client import RobotClient
from quadralearn_client import robot_link
import terminal_example


class FakePort:
    """Split UART writes/reads and interleave automatic status with replies."""
    def __init__(self):
        self.rx = bytearray()
        self.tx = bytearray()
        self.sent = []
        self.closed = False
        self.ignore = None
        self.finish_at = None
        self.last_status = 0
        self.status = dict(boot_id=1234, state='STATE_DISABLED', pwm_state='PWM_DISABLED',
                           floor_confirmed=False, command={})

    def emit(self, message):
        self.rx.extend((json.dumps(message) + '\n').encode())

    @property
    def in_waiting(self):
        now = time.monotonic()
        if self.finish_at and now >= self.finish_at:
            self.status['command']['prepare']['latest']['result'] = 'OP_COMPLETED'
            self.finish_at = None
        if now - self.last_status > 0.06:
            self.emit(dict(version=1, type='status', module='locomotion', status=self.status))
            self.last_status = now
        return len(self.rx)

    def read(self, n):
        n = min(n, 173)
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def write(self, data):
        n = min(len(data), 59)
        self.tx.extend(data[:n])
        while b'\n' in self.tx:
            raw, _, rest = self.tx.partition(b'\n')
            self.tx[:] = rest
            m = json.loads(raw)
            self.sent.append(m)
            module, command = m['module'], m['command']
            if command == self.ignore:
                continue
            r = dict(version=1, type='reply', module=module, id=m['id'], accepted=True, code='COMM_OK')
            if command == 'get_info':
                r['info'] = dict(heartbeat_interval_us=50000, heartbeat_timeout_us=1500000)
            elif command == 'get_status':
                r['status'] = copy.deepcopy(self.status)
            elif command == 'prepare':
                self.status['command']['prepare'] = dict(latest=dict(request_id=m['id'],
                    result='OP_IN_PROGRESS', code='LOCO_OK'))
                self.finish_at = time.monotonic() + 0.25
            elif command == 'stop':
                self.status['command']['stop'] = dict(latest=dict(request_id=m['id'],
                    result='OP_COMPLETED', code='LOCO_OK'))
            elif command == 'get_snapshot' and module in ('imu', 'feedback'):
                r['data'] = dict(frame='B' if module == 'imu' else 'mathematical_joint')
            elif command == 'get_foot_positions':
                r['data'] = dict(frame='B', point='foot_ball_center', feet={})
            elif module not in ('system', 'locomotion'):
                r.update(accepted=False, code='COMM_UNKNOWN_MODULE')
            self.emit(r)
        return n

    def close(self):
        self.closed = True


class ClientTests(unittest.TestCase):
    def setUp(self):
        self.port = FakePort()
        self.patch = patch.object(robot_link.RobotLink, 'connect',
                                  lambda link, name, baud: setattr(link, 'port', self.port))
        self.patch.start()
        self.robot = RobotClient('FAKE')
        self.robot.connect()

    def tearDown(self):
        self.robot.close()
        self.patch.stop()

    def test_idle_heartbeat_no_startup_movement(self):
        time.sleep(0.25)  # Simulates blocking terminal input on the caller thread.
        commands = [m['command'] for m in self.port.sent]
        self.assertGreaterEqual(commands.count('heartbeat'), 3)
        self.assertTrue(set(commands) <= {'heartbeat', 'get_info', 'get_status'})
        self.assertTrue(self.robot.latest_status()[0])

    def test_slow_heartbeat_cannot_starve_user_requests(self):
        #The UART round trip is longer than this interval, as with large status frames.
        self.robot._heartbeat_s = 0.001
        before = time.monotonic()
        self.assertTrue(self.robot.get_feedback()['accepted'])
        self.assertLess(time.monotonic() - before, 1)

    def test_helpers_use_one_envelope_and_negative_motion(self):
        self.assertEqual(self.robot.get_feedback()['data']['frame'], 'mathematical_joint')
        self.assertEqual(self.robot.get_imu()['data']['frame'], 'B')
        self.assertEqual(self.robot.get_foot_positions('RL')['data']['point'], 'foot_ball_center')
        self.robot.confirm_on_floor()
        self.robot.set_motion(-0.02, -0.1)
        self.robot.start()
        self.robot.set_motion(0, 0)
        self.robot.stop()
        self.robot.disable_pwm()
        request = next(m for m in self.port.sent if m['command'] == 'get_foot_positions')
        self.assertEqual(request['params'], dict(leg='RL', max_age_us=250000))
        request = next(m for m in self.port.sent if m['command'] == 'set_motion')
        self.assertEqual(request['params'], dict(forward_m_s=-0.02, yaw_rate_rad_s=-0.1))
        for request in self.port.sent:
            self.assertEqual(set(request), {'version', 'type', 'id', 'module', 'command', 'params'})

    def test_rejection_returned_not_retried_and_connection_remains(self):
        reply = self.robot.request('luna', 'get_snapshot')
        self.assertFalse(reply['accepted'])
        self.assertEqual(reply['code'], 'COMM_UNKNOWN_MODULE')
        self.assertTrue(self.robot.get_status()['accepted'])
        self.assertEqual(sum(m['module'] == 'luna' for m in self.port.sent), 1)

    def test_wait_completion_heartbeats_and_snapshot_copy(self):
        reply = self.robot.prepare()
        result = self.robot.wait_for_completion('prepare', reply['id'], 2)
        self.assertEqual(result['result'], 'OP_COMPLETED')
        status, _ = self.robot.latest_status()
        status['boot_id'] = 999
        self.assertEqual(self.robot.latest_status()[0]['boot_id'], 1234)
        self.assertGreaterEqual(sum(m['command'] == 'heartbeat' for m in self.port.sent), 3)

    def test_timeout_disconnects_without_retry_or_disable(self):
        self.port.ignore = 'set_motion'
        with patch.object(robot_link, 'REPLY_TIMEOUT_S', 0.15):
            with self.assertRaises(ConnectionError):
                self.robot.set_motion(0.02, 0)
        self.assertTrue(self.port.closed)
        self.assertEqual(sum(m['command'] == 'set_motion' for m in self.port.sent), 1)
        self.assertNotIn('disable_pwm', [m['command'] for m in self.port.sent])
        with self.assertRaises(ConnectionError):
            self.robot.start()

    def test_esp32_restart_requires_explicit_reconnect(self):
        self.port.status['boot_id'] = 5678
        deadline = time.monotonic() + 1
        while not self.port.closed and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(self.port.closed)
        with self.assertRaisesRegex(ConnectionError, 'restarted'):
            self.robot.start()

    def test_invalid_request_stays_local(self):
        count = len(self.port.sent)
        for params in ([], {'v': float('nan')}, {'huge': 'x' * 1024}):
            with self.assertRaises(ValueError):
                self.robot.request('test', 'set', params)
        self.assertFalse(any(m['module'] == 'test' for m in self.port.sent[count:]))
        self.assertTrue(self.robot.get_status()['accepted'])

    def test_concurrent_requests_rejected_not_queued(self):
        self.port.ignore = 'get_snapshot'
        errors = []
        def request():
            try:
                self.robot.get_imu()
            except ConnectionError as error:
                errors.append(error)
        with patch.object(robot_link, 'REPLY_TIMEOUT_S', 0.2):
            worker = threading.Thread(target=request)
            worker.start()
            deadline = time.monotonic() + 1
            while not self.robot._request_lock.locked() and time.monotonic() < deadline:
                time.sleep(0.001)
            with self.assertRaisesRegex(RuntimeError, 'sequentially'):
                self.robot.start()
            worker.join(2)
        self.assertEqual(len(errors), 1)
        self.assertNotIn('start', [m['command'] for m in self.port.sent])

    def test_close_cancels_link_without_implicit_stop_or_disable(self):
        self.robot.close()
        self.assertTrue(self.port.closed)
        self.assertFalse(any(m['command'] in ('stop', 'disable_pwm') for m in self.port.sent))

    def test_terminal_routes_and_quit_keeps_supported_hold(self):
        with patch('builtins.print'):
            for line in ('imu', 'feedback', 'feet FL', 'motion -0.02 0.1', 'zero',
                         'request luna get_snapshot {}'):
                self.assertTrue(terminal_example.command(self.robot, line))
            self.port.status['pwm_state'] = 'PWM_ENABLED'
            self.assertTrue(terminal_example.command(self.robot, 'quit'))
        self.assertNotIn('disable_pwm', [m['command'] for m in self.port.sent])

    def test_terminal_quit_waits_for_grounded_stop_without_disabling_pwm(self):
        self.port.status.update(floor_confirmed=True, pwm_state='PWM_ENABLED')
        with patch('builtins.print'):
            self.assertFalse(terminal_example.command(self.robot, 'quit'))
        self.assertIn('stop', [m['command'] for m in self.port.sent])
        self.assertNotIn('disable_pwm', [m['command'] for m in self.port.sent])

    def test_operation_timeout_is_not_a_communication_timeout(self):
        reply = self.robot.prepare()
        with self.assertRaises(TimeoutError):
            self.robot.wait_for_completion('prepare', reply['id'], 0.001)
        self.assertTrue(self.robot.get_status()['accepted'])
        self.assertFalse(any(m['command'] in ('stop', 'disable_pwm') for m in self.port.sent))


if __name__ == '__main__':
    unittest.main()
