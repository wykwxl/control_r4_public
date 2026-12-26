"""Board-only turn30 checks with the existing four-PTY fixture."""
import subprocess
import unittest
import stage_pty_test as stage

FOLDER = stage.ROOT / 'trajectories' / 'R5_turn30_v2'


class Turn30(stage.StagePTY):
    # PTYs keep their synthetic ports/zeros and short HOME. The actual turn
    # uses the same gains, blending, compensation and gate settings as V2.
    turn30_test_settings = dict(row.split('=', 1) for row in
        (stage.ROOT / 'embedded_sim' / 'r5' / 'R5_1' / 'tests' / 'p002_reference.txt').read_text().splitlines())

    def play_turn(self, direction, order):
        path = FOLDER / (direction + '.csv')
        self.assertEqual(self.status()['turn30_revision'], 2)
        self.assertTrue(self.status()['turn30_p002_match'])
        self.assertTrue(self.rpc(f'turn30-start {direction} {path}').startswith('ERR'))
        self.assertTrue(self.rpc(f'turn30-v2-start {direction} {path}').startswith('OK'))
        for idx, group in enumerate(order):
            s = self.wait(lambda x: x.get('stage_ready') and x.get('stage_gate') == idx + 1, timeout=12)
            self.assertEqual(s['stage_profile'], 'r5_turn30_v2')
            self.assertEqual(s['biped_timing'], 'turn30_' + direction)
            self.assertEqual(s['stage_next_group'], group)
            self.assertEqual(s['index'], (299, 649)[idx])
            self.assertEqual(s['completed_groups'], idx)
            self.assertGreater(s['turn30_remaining_s'], 0)
            self.assertLessEqual(s['turn30_remaining_s'], 8)
            ticket = f"{s['stage_session']} {s['stage_run']} {s['stage_gate']}"
            wrong = 'right' if direction == 'left' else 'left'
            for bad in ('biped-next ', 'stage-next ', f'turn30-next turn30_{direction} {group} ',
                        f'turn30-v2-next turn30_{wrong} {group} ',
                        'turn30-v2-next turn30_' + direction + ' ' + order[1-idx] + ' '):
                self.assertTrue(self.rpc(bad + ticket).startswith('ERR'))
            permit = f'turn30-v2-next turn30_{direction} {group} {ticket}'
            self.assertTrue(self.rpc(permit).startswith('OK'))
            self.assertTrue(self.rpc(permit).startswith('ERR'))
        end = self.wait(lambda x: x['state'] == 'STAGE_COMPLETE', timeout=12)
        self.assertEqual(end['source_samples_sent'], 1000)
        self.assertEqual(end['completed_groups'], 2)
        self.assertEqual(end['completed_steps'], 1)
        self.assertFalse(end['stage_active'])

    def test_left(self):
        self.play_turn('left', 'BA')

    def test_right(self):
        self.play_turn('right', 'AB')

    def test_expired(self):
        path = FOLDER / 'left.csv'
        self.assertTrue(self.rpc(f'turn30-v2-start left {path}').startswith('OK'))
        s = self.wait(lambda x: x.get('stage_ready'), timeout=12)
        ticket = f"{s['stage_session']} {s['stage_run']} {s['stage_gate']}"
        blocked = self.wait(lambda x: x['state'] == 'STAGE_BLOCKED', timeout=11)
        self.assertIn('expired', blocked['request_error'])
        self.assertFalse(blocked['stage_ready'])
        self.assertTrue(self.rpc('turn30-v2-next turn30_left B ' + ticket).startswith('ERR'))
        self.assertEqual(self.status()['source_samples_sent'], 300)
        self.assertTrue(self.rpc('hold').startswith('OK'))

    def once(self, action, starts, path):
        before = self.status()
        self.assertEqual(before['motor_once_revision'], 1)
        self.assertEqual(before['motor_cycles_revision'], 1)
        ticket = f"{before['stage_session']} {before['stage_run']}"
        cmd = f'motor-once {ticket} {action} {starts} {path}'
        self.assertTrue(self.rpc(cmd.replace(ticket, '0-0 0')).startswith('ERR'))
        self.assertTrue(self.rpc(cmd).startswith('OK'))
        self.assertTrue(self.rpc(cmd).startswith('ERR'))
        state = self.wait(lambda s: s['state'] == 'STAGE_WAIT', timeout=10)
        self.assertEqual(state['stage_profile'], 'r5_motor_once')
        v3 = action in ('v3','v3-w','v3-s')
        self.assertEqual(state['motor_once_action'], 'v3' if v3 else action)
        self.assertEqual(state['stage_run'], before['stage_run']+1)
        self.assertFalse(state['stage_suction_automatic'])
        self.assertEqual(state['free_v3_active'], v3)
        current = f"{state['stage_session']} {state['stage_run']}"
        for legacy in ('stage-next', 'free-next', 'biped-next'):
            self.assertTrue(self.rpc(f"{legacy} {current} {state['stage_gate']}").startswith('ERR'))
        self.assertTrue(self.rpc('motor-once-hold '+ticket).startswith('ERR'))
        return current

    def complete(self, rows, gates, cycles=0):
        end = self.wait(lambda s: s['state'] == 'STAGE_COMPLETE', timeout=rows*.01+gates*2+10)
        self.assertEqual(end['source_samples_sent'], rows)
        self.assertEqual(end['stage_gate'], gates)
        self.assertFalse(end['stage_active'])
        self.assertTrue(end['motion_completed'])
        self.assertEqual(end['motor_cycles'], cycles)
        self.assertEqual(end['motor_cycle'], cycles)
        self.assertEqual(end['motor_cycles_completed'], cycles)
        if cycles:
            self.assertGreater(end['motor_last_cycle_s'], 0)
        self.assertFalse(end['request_error'])
        self.assertTrue(self.rpc('run').startswith('ERR'))

    def test_once_turn(self):
        self.once('right', '-', FOLDER/'right.csv')
        self.complete(1000, 3)

    def test_once_hold(self):
        ticket = self.once('left', '-', FOLDER/'left.csv')
        self.assertTrue(self.rpc('motor-once-hold '+ticket).startswith('OK'))
        self.assertTrue(self.rpc('motor-once-hold '+ticket).startswith('ERR'))
        state = self.status()
        self.assertEqual(state['state'], 'CURRENT_HOLD')
        self.assertFalse(state['stage_active'])
        self.assertTrue(state['stage_cancelled'])
        self.assertTrue(self.rpc('turn30-v2-next turn30_left B '+ticket+' 1').startswith('ERR'))

    def test_once_v3(self):
        self.v3(1)

    def test_two_v3(self):
        self.v3(2)

    def test_four_reverse_v3(self):
        self.v3(4, True)

    def test_hold_after_first_cycle(self):
        self.v3(4, cancel=True)

    def v3(self, cycles, reverse=False, cancel=False):
        marker = 'R5_STAGE_V3_READY' if cycles==1 else 'R5_STAGE_V3_S_READY' if reverse else 'R5_STAGE_V3_W_READY'
        groups = [('startup',-1), ('settle',-1), (marker,-1)]
        for leg in ((3,1,2,0) if reverse else (0,3,1,2))*cycles:
            groups.extend((phase, leg) for phase in ('lift','travel','lower','touchdown',
                          'R5_STAGE_LANDING_SETTLE','R5_STAGE_V3_LANDED'))
        groups.append(('done',-1))
        path = self.root/'once.csv'
        self.write(path, groups)
        ticket = self.once('v3' if cycles==1 else 'v3-s' if reverse else 'v3-w', ('3' if reverse else '0')*cycles, path)
        if cancel:
            first = self.wait(lambda s: s['motor_cycles_completed'] == 1, timeout=12)
            self.assertEqual(first['motor_cycle'], 2)
            self.assertTrue(self.rpc('motor-once-hold '+ticket).startswith('OK'))
            held = self.status()
            self.assertEqual(held['state'], 'CURRENT_HOLD')
            self.assertTrue(held['stage_cancelled'])
            self.assertFalse(held['stage_active'])
            self.assertFalse(held['motion_completed'])
            self.assertTrue(self.rpc('motor-once-hold '+ticket).startswith('ERR'))
            return
        self.complete(4*len(groups), 4*cycles+1, cycles)
        self.assertEqual(self.status()['completed_steps'], 4*cycles)
        self.assertTrue(self.status()['free_v3_active'])
        self.assertTrue(self.rpc('home').startswith('OK'))
        self.assertFalse(self.wait(lambda s: s['state'] == 'WAIT')['free_v3_active'])

    def translation(self, action, cycles=1):
        path = self.root/(action+'.csv')
        subprocess.run([str(stage.BINARY.parent/'r5_2_1_export'), '--direction', action, '--cycles', str(cycles),
                        '--output', str(path)], check=True, timeout=30)
        for direction in ('forward','backward'):
            test = subprocess.run([str(stage.BINARY), 'motor-check-'+direction, '--config', str(self.config),
                                   '--gait','R5_2-1','--trajectory',str(path)] +
                                  (['--motor-cycles',str(cycles)] if cycles>1 else []), capture_output=True)
            self.assertEqual(test.returncode == 0, direction == action, test.stderr)
        wrong = subprocess.run([str(stage.BINARY), 'motor-check-'+action, '--config', str(self.config),
                                '--gait','R5_2-1','--trajectory',str(path),'--motor-cycles',
                                '4' if cycles==2 else '2'], capture_output=True)
        self.assertNotEqual(wrong.returncode, 0)
        self.once(action, '-' if cycles==1 else str(cycles), path)
        self.complete(301+700*cycles, 2*cycles+1, cycles)

    def test_two_pair(self):
        self.translation('forward',2)

    def test_four_pair(self):
        self.translation('backward',4)

    def test_once_forward(self):
        self.translation('forward')

    def test_once_backward(self):
        self.translation('backward')

    def test_contract(self):
        def verify(filename, direction='left', config=None):
            result = subprocess.run([str(stage.BINARY), 'turn30-v2-check-' + direction,
                                     '--config', str(config or self.config), '--gait', 'R5_2-1',
                                     '--trajectory', str(filename)], capture_output=True, text=True)
            return result.returncode == 0
        path = FOLDER / 'left.csv'
        self.assertTrue(verify(path))
        self.assertFalse(verify(path, 'right'))
        altered = self.root / 'other.conf'
        settings = dict(r.split('=', 1) for r in self.config.read_text().splitlines())
        for key, value in [('support_gate_error_deg', '0.5'), ('support_blend_s', '0.3'),
                           ('integral_limit_nm', '5'), ('swing_kp', ','.join(['20']*16)),
                           ('torque_budget_nm', ','.join(['19']*16))]:
            altered.write_text(''.join(k+'='+v+'\n' for k,v in dict(settings, **{key:value}).items()))
            self.assertFalse(verify(path, config=altered), key)
        lines = path.read_text().splitlines()
        bad = self.root / 'invalid.csv'
        for column in (1, 3, 5, 6, 19, 35, 51):
            copy = lines[:]
            fields = copy[452].split(',')
            fields[column] = 'bad_phase' if column == 1 else '0.012345'
            copy[452] = ','.join(fields)
            bad.write_text('\n'.join(copy) + '\n')
            self.assertFalse(verify(bad), column)
        bad.write_text('\n'.join(lines[:-1]) + '\n')
        self.assertFalse(verify(bad))
        self.assertTrue(self.rpc(f'biped-start 1 {path}').startswith('ERR'))
        self.assertEqual(self.status()['state'], 'WAIT')


if __name__ == '__main__':
    suite = unittest.TestSuite(Turn30(name) for name in ('test_contract','test_left','test_right','test_expired',
                                                'test_once_hold','test_once_turn','test_once_v3',
                                                'test_once_forward','test_once_backward',
                                                'test_two_v3','test_four_reverse_v3','test_two_pair','test_four_pair',
                                                'test_hold_after_first_cycle'))
    raise SystemExit(0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1)
