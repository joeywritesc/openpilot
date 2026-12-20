#!/usr/bin/env python3
"""CMA/SPA (Polestar 2) AOL: armed by a cruise double tap, see opendbc/safety/modes/volvo_cma_aol.h."""
import unittest

from opendbc.car.volvo.interface import SAFETY_VOLVO
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.car.volvo.tests.test_cma import _pscm_related, checksummed_lca_2

AOL = 32
LATERAL = 1
LONGITUDINAL = 2
PARK, REVERSE, NEUTRAL, DRIVE, B_MODE = 0, 1, 2, 3, 4
MAIN, PT, PARTY = 0, 1, 2
TAP_WINDOW_US = 500000  # must match VOLVO_CMA_AOL_TAP_WINDOW_US
TICK_US = 20000

# Every RX check in volvo_cma_init, so aol_rx_healthy() holds. Zero payloads where the mode ignores checksums.
PLAIN_RX = ((0x90, MAIN), (0x97, MAIN), (0x92, MAIN), (0x55, PARTY), (0x16, PARTY), (0x15, PARTY), (0x25, PT),
            (0x58, MAIN), (0x57, MAIN), (0x67, MAIN), (0x60, MAIN), (0x68, MAIN), (0x45, PARTY))


class TestVolvoCMAAol(unittest.TestCase):

  def setUp(self):
    self.pt_packer = CANPackerSafety("volvo_front_1_spa")
    self.mid_packer = CANPackerSafety("volvo_mid_1")
    self.safety = libsafety_py.libsafety
    self.safety.set_alternative_experience(AOL)
    self.assertEqual(0, self.safety.set_safety_hooks(SAFETY_VOLVO, 0))
    self.safety.init_tests()
    self.time = 1000
    self.safety.set_timer(self.time)
    self.safety.set_aol_test_heartbeat(True)
    self.cruise = False
    self.gear = DRIVE

  def tearDown(self):
    self.safety.set_alternative_experience(0)

  def _raw(self, addr, bus, data):
    return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, bytes(data)))

  def _cruise_msg(self, enabled):
    return self.pt_packer.make_can_msg_safety("BUS1_CRUISE_CONTROL", PT, {"CRUISE_CONTROL_SPA_ENABLED": int(enabled)})

  def _tick(self, us=TICK_US, *, gear=None, cruise=None):
    """Advance time and receive one healthy frame of every RX check (cruise and gear as set)."""
    if gear is not None:
      self.gear = gear
    if cruise is not None:
      self.cruise = cruise
    self.time += us
    self.safety.set_timer(self.time)
    for addr, bus in PLAIN_RX:
      self._raw(addr, bus, bytes(8))
    address, data, bus = checksummed_lca_2()
    self._raw(address, bus, data)
    self._raw(0x17, PARTY, _pscm_related(0x51, 0x85))
    gear_frame = bytearray(8)
    gear_frame[7] = self.gear
    self._raw(0x80, MAIN, gear_frame)
    self.safety.safety_rx_hook(self._cruise_msg(self.cruise))

  def _permission(self, request=LATERAL):
    self.safety.aol_set_host_request(request)
    return self.safety.aol_get_permission_mask()

  def _tap(self, on_us):
    """Engage ACC, hold for on_us, then cancel."""
    self._tick(cruise=True)
    self._tick(on_us, cruise=False)

  def _arm(self):
    self._tick()
    self._tap(200000)
    self.assertEqual(LATERAL, self._permission(), "double tap should arm")

  # --- arming ---

  def test_no_permission_before_a_tap(self):
    for _ in range(10):
      self._tick()
    self.assertEqual(0, self._permission())

  def test_quick_tap_arms(self):
    self._arm()
    self.assertFalse(self.safety.get_controls_allowed(), "the arm is not a normal engagement")

  def test_tap_window_edge(self):
    for on_us, armed in ((TAP_WINDOW_US, True), (TAP_WINDOW_US + 1, False), (TAP_WINDOW_US + 200000, False)):
      with self.subTest(on_us=on_us):
        self.setUp()
        self._tick()
        self._tap(on_us)
        self.assertEqual(LATERAL if armed else 0, self._permission())

  def test_long_engagement_across_a_timer_wrap_does_not_arm(self):
    """ACC on for one full uint32 microsecond period, then cancelled: still a normal engagement, not a tap."""
    self._tick()
    self._tick(cruise=True)
    for _ in range(20):  # 5 Hz cruise frames while ACC stays on, well past the tap window
      self._tick(200000)
    # land the cancel 0.2 s after one full timer period from the engage (where the old code saw a 0.2 s tap)
    self.time = (self.time + 2**32 - 20 * 200000 + 200000 - TICK_US) % 2**32
    self._tick(cruise=False)
    self.assertEqual(0, self._permission())

  def test_normal_long_engagement_and_cancel_does_not_arm(self):
    self._tick()
    self._tick(cruise=True)
    for _ in range(100):  # two seconds of ACC
      self._tick()
    self._tick(cruise=False)
    self.assertEqual(0, self._permission())

  def test_cruise_already_on_at_init_is_not_a_tap(self):
    # the first cruise frame only sets the baseline: on at init, then off quickly must not arm
    self._tick(cruise=True)
    self._tick(100000, cruise=False)
    self.assertEqual(0, self._permission())

  def test_off_without_a_preceding_on_does_not_arm(self):
    self._tick(cruise=False)
    self._tick(cruise=False)
    self.assertEqual(0, self._permission())

  # --- staying armed and disarming ---

  def test_arm_holds_without_cruise_edges(self):
    self._arm()
    for _ in range(500):  # ten seconds
      self._tick()
    self.assertEqual(LATERAL, self._permission())

  def test_brake_and_gas_do_not_disarm(self):
    self._arm()
    address, data, bus = checksummed_lca_2({"BRAKE_PEDAL_PRESSED_B": 1})
    self._raw(address, bus, data)
    self.assertTrue(self.safety.get_brake_pressed_prev())
    self.assertEqual(LATERAL, self._permission())

  def test_next_engage_disarms_and_normal_engagement_takes_over(self):
    self._arm()
    self._tick(cruise=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(LATERAL, self._permission(), "normal engagement still steers")
    self._tick(2000000, cruise=False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(0, self._permission(), "cancel after the disarming engage leaves nothing armed")

  def test_disarm_tap_does_not_rearm(self):
    # armed, then another quick tap: the engage disarms, and its cancel must not re-arm
    self._arm()
    self._tap(100000)
    self.assertEqual(0, self._permission())

  def test_park_disarms(self):
    self._arm()
    self._tick(gear=PARK)
    self.assertEqual(0, self._permission())
    self._tick(gear=DRIVE)
    self.assertEqual(0, self._permission(), "Park ends the arm, Drive does not bring it back")

  def test_reverse_and_neutral_pause_but_keep_the_arm(self):
    self._arm()
    for gear in (REVERSE, NEUTRAL):
      with self.subTest(gear=gear):
        self._tick(gear=gear)
        self.assertEqual(0, self._permission())
        self._tick(gear=DRIVE)
        self.assertEqual(LATERAL, self._permission())

  def test_b_mode_is_drive(self):
    self._arm()
    self._tick(gear=B_MODE)
    self.assertEqual(LATERAL, self._permission())

  def test_stale_gear_withdraws(self):
    self._arm()
    self.safety.set_timer(self.time + 300001)
    self.assertEqual(0, self._permission())

  def test_rx_invalid_disarms(self):
    self._arm()
    # a corrupt LCA_2 marks the RX checks invalid
    address, data, bus = checksummed_lca_2()
    corrupt = bytearray(data)
    corrupt[2] ^= 1
    self.assertFalse(self._raw(address, bus, corrupt))
    self.assertEqual(0, self._permission())
    self._tick()
    self.assertEqual(0, self._permission(), "an RX fault ends the arm")

  def test_lagging_rx_withdraws(self):
    self._arm()
    self.time += 2000000
    self.safety.set_timer(self.time)
    self.assertEqual(0, self._permission())

  # --- host request and axes ---

  def test_host_request_only_narrows(self):
    self._arm()
    self.assertEqual(0, self._permission(request=0))
    self.assertEqual(0, self._permission(request=LONGITUDINAL))
    self.assertEqual(LATERAL, self._permission(request=LATERAL | LONGITUDINAL), "no longitudinal axis on CMA")

  def test_stale_host_request_withdraws(self):
    self._arm()
    self.safety.aol_set_host_request(LATERAL)
    self.safety.set_timer(self.time + 300001)
    self.assertEqual(0, self.safety.aol_get_permission_mask())

  def test_no_heartbeat_no_permission(self):
    self._arm()
    self.safety.set_aol_test_heartbeat(False)
    self.assertEqual(0, self._permission())

  def test_steering_tx_follows_the_arm(self):
    angle = self.mid_packer.make_can_msg_safety("LCA_5", PARTY, {"LCA_5_STEER": 0})
    self._tick()
    self.safety.aol_set_host_request(LATERAL)
    self.assertFalse(self.safety.safety_tx_hook(angle))
    self._tap(200000)
    self.assertEqual(LATERAL, self._permission())
    self.assertTrue(self.safety.safety_tx_hook(angle))

  def test_without_aol_the_tap_does_nothing(self):
    self.safety.set_alternative_experience(0)
    self.assertEqual(0, self.safety.set_safety_hooks(SAFETY_VOLVO, 0))
    self.safety.init_tests()
    self._tick()
    self._tap(200000)
    self.assertEqual(0, self._permission())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_safety_init_disarms(self):
    self._arm()
    self.assertEqual(0, self.safety.set_safety_hooks(SAFETY_VOLVO, 0))
    self.safety.init_tests()
    self._tick()
    self.assertEqual(0, self._permission())


if __name__ == "__main__":
  unittest.main()
