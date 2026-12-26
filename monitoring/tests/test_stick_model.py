"""Run only under Linux. No motor, valve or monitor services needed."""
import http.client
import json
import threading
import unittest

from monitoring.stick_model import Intent, ModelConsole, ModelHandler, ModelServer


class Steering(unittest.TestCase):
    def setUp(self):
        self.s = Intent('v4-30-standard', 0)
        self.s.settled({})

    def send(self, key, seen=None):
        s = self.s
        return s.receive(s.owner, s.sequence + 1, key, s.boundary if seen is None else seen, .1)

    def test_reverse_after_landing_only(self):
        self.assertIsNone(self.send('w'))
        self.send('-')
        self.assertEqual(self.send('w'), 'w')
        for direction in 'was':
            self.assertIsNone(self.send(direction))
        self.assertEqual(self.s.current, 'w')
        self.assertEqual(self.s.direction, 's')
        self.s.settled({})
        self.assertIsNone(self.send('w', seen=0))
        self.assertEqual(self.send('s'), 's')

    def test_center_cancels_and_held_direction_repeats(self):
        self.send('-')
        self.assertEqual(self.send('w'), 'w')
        self.send('s')
        self.send('-')
        self.s.settled({})
        self.assertIsNone(self.send('-'))
        self.assertEqual(self.send('w'), 'w')
        self.s.settled({})
        self.assertEqual(self.send('w'), 'w')

    def test_v4_reversal_requires_new_sample_after_landing(self):
        self.send('-')
        self.send('d')
        self.assertIsNone(self.send('a'))
        self.s.settled({})
        self.assertIsNone(self.send('a',seen=0))
        self.assertEqual(self.s.phase, 'hold')
        self.assertEqual(self.send('a'),'a')

    def test_v4_model_and_pair_reject_old_profile_names(self):
        for old in ('pair-v2','30-standard','v4-30','pair-v3-auto'):
            with self.assertRaises(ValueError):
                Intent(old,0)
        for profile in ('v4-30-optimized','v4-15-standard','v4-15-optimized','pair-v3'):
            self.assertEqual(Intent(profile,0).profile,profile)

    def test_stale_duplicate_wrong_session(self):
        self.send('-')
        for args in [(self.s.owner,1,'w',0,.2), ('old',2,'w',0,.2),
                     (self.s.owner,2,'w',1,.2), (self.s.owner,2,'w',0,1.0)]:
            with self.assertRaises(ValueError):
                self.s.receive(*args)
        self.assertEqual(self.s.sequence, 1)

    def test_model_port_denies_device_and_unauthorized_requests(self):
        with ModelServer(('127.0.0.1', 0), ModelHandler) as server:
            server.model = ModelConsole()
            server.control_key = 'test'
            server.boot_id = 'boot'
            threading.Thread(target=server.serve_forever, daemon=True).start()
            try:
                for path, key, status in [('/api/action','test',404), ('/api/stick-model','bad',403),
                                          ('/api/stick-model','test',409)]:
                    conn = http.client.HTTPConnection(*server.server_address, timeout=2)
                    conn.request('POST',path,json.dumps({'boot_id':'boot','op':'device'}),
                                 {'Content-Type':'application/json','Authorization':'Bearer '+key})
                    self.assertEqual(conn.getresponse().status,status)
                    conn.close()
            finally:
                server.shutdown()


if __name__ == '__main__':
    unittest.main()
