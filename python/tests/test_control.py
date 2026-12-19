import unittest

from roz.control import URCControl, SILENT_S


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make():
    sent, handovers, clock = [], [], Clock()
    control = URCControl(sent.append, lambda old, new: handovers.append((old, new)), clock)
    return control, sent, handovers, clock


A = '28:84:85:87:ba:74'
B = 'web-k3x9'


class TestURCControl(unittest.TestCase):

    def test_first_urc_heard_gets_control(self):
        control, sent, handovers, _ = make()
        self.assertFalse(control.admit({'type': 'HELLO', 'urc': A, 'name': 'URC ba:74'}))
        self.assertEqual(control.controller, A)
        self.assertEqual(handovers, [(None, A)])
        self.assertEqual(sent[-1], {'to': A, 'type': 'control', 'you': True, 'by': 'URC ba:74'})
        self.assertTrue(control.admit({'type': 'SENSORS-START', 'urc': A}))

    def test_others_are_told_who_has_control(self):
        control, sent, _, _ = make()
        control.admit({'type': 'HELLO', 'urc': A, 'name': 'URC ba:74'})
        self.assertFalse(control.admit({'type': 'MISSION-STARTED', 'urc': B, 'name': 'web URC'}))
        self.assertEqual(sent[-1], {'to': B, 'type': 'control', 'you': False, 'by': 'URC ba:74'})
        self.assertEqual(control.controller, A)

    def test_ask_and_allow(self):
        control, sent, handovers, _ = make()
        control.admit({'type': 'HELLO', 'urc': A, 'name': 'URC ba:74'})
        control.admit({'type': 'CONTROL-REQUEST', 'urc': B, 'name': 'web URC'})
        self.assertIn({'to': A, 'type': 'control-request', 'urc': B, 'name': 'web URC'}, sent)
        self.assertEqual(sent[-1]['asking'], True)
        control.admit({'type': 'CONTROL-ANSWER', 'urc': A, 'for': B, 'allow': True})
        self.assertEqual(control.controller, B)
        self.assertEqual(handovers[-1], (A, B))
        self.assertIn({'to': A, 'type': 'control', 'you': False, 'by': 'web URC'}, sent)
        self.assertEqual(sent[-1], {'to': B, 'type': 'control', 'you': True, 'by': 'web URC'})

    def test_ask_and_refuse(self):
        control, sent, _, _ = make()
        control.admit({'type': 'HELLO', 'urc': A})
        control.admit({'type': 'CONTROL-REQUEST', 'urc': B})
        control.admit({'type': 'CONTROL-ANSWER', 'urc': A, 'for': B, 'allow': False})
        self.assertEqual(control.controller, A)
        self.assertTrue(sent[-1]['denied'])

    def test_only_the_controller_answers(self):
        control, _, _, _ = make()
        control.admit({'type': 'HELLO', 'urc': A})
        control.admit({'type': 'CONTROL-REQUEST', 'urc': B})
        control.admit({'type': 'CONTROL-ANSWER', 'urc': B, 'for': B, 'allow': True})
        self.assertEqual(control.controller, A)

    def test_a_silent_controller_loses_control(self):
        control, _, handovers, clock = make()
        control.admit({'type': 'HELLO', 'urc': A})
        clock.t += SILENT_S - 1
        control.admit({'type': 'HELLO', 'urc': B})
        self.assertEqual(control.controller, A)
        clock.t += SILENT_S + 1
        self.assertTrue(control.admit({'type': 'SENSORS-START', 'urc': B}))
        self.assertEqual(control.controller, B)
        self.assertEqual(handovers[-1], (A, B))

    def test_a_closed_page_loses_control_at_once(self):
        # A reload: the old page's link closes, the new page (a new id) asks straight away.
        pages = {B}
        control = URCControl(lambda p: None, clock=Clock(), open_pages=lambda: pages)
        control.admit({'type': 'HELLO', 'urc': B})
        new = 'web-n3w1'
        pages = {new}
        self.assertFalse(control.admit({'type': 'CONTROL-REQUEST', 'urc': new}))
        self.assertEqual(control.controller, new)

    def test_an_open_page_keeps_control(self):
        pages = {B, 'web-n3w1'}
        control = URCControl(lambda p: None, clock=Clock(), open_pages=lambda: pages)
        control.admit({'type': 'HELLO', 'urc': B})
        control.admit({'type': 'CONTROL-REQUEST', 'urc': 'web-n3w1'})
        self.assertEqual(control.controller, B)          # asked, not taken
        self.assertEqual(control.asking, 'web-n3w1')
        # A handheld isn't a web page: only its silence counts.
        control = URCControl(lambda p: None, clock=Clock(), open_pages=lambda: set())
        control.admit({'type': 'HELLO', 'urc': A})
        control.admit({'type': 'HELLO', 'urc': B})
        self.assertEqual(control.controller, A)

    def test_anyone_may_ask_for_the_mission_lists(self):
        control, sent, _, _ = make()
        control.admit({'type': 'HELLO', 'urc': A})
        self.assertTrue(control.admit({'type': 'MISSION-CATEGORIES', 'urc': B}))
        self.assertTrue(control.admit({'type': 'MISSION-LIST', 'urc': B, 'cat': 'Tests'}))
        self.assertEqual(control.controller, A)
        self.assertFalse(control.admit({'type': 'MISSION-STARTED', 'urc': B}))

    def test_packets_without_a_sender_pass(self):
        control, sent, _, _ = make()
        self.assertTrue(control.admit({'type': 'MISSION-CATEGORIES'}))
        self.assertIsNone(control.controller)
        self.assertEqual(sent, [])


if __name__ == '__main__':
    unittest.main()
