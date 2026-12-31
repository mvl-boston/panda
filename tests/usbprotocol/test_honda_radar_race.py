#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from panda import DLC_TO_LEN
from panda.tests.libpanda import libpanda_py

lpp = libpanda_py.libpanda

ACC_CONTROL = 0x1DF
ACC_CONTROL_ON = 0x1EF
ACC_HUD = 0x30C
LKAS_HUD = 0x33D
RADAR_LEAD = 0xF31AA5C
OTHER = 0x123

BOSCH_LONG = 2
BOSCH_CANFD = 16
RADAR_LONG_RACE = 1024
STEER_BYPASS = 512
STEERING_CONTROL = 0xE4

MS = 1000
DELAY = 5 * MS


def honda_checksum(addr, dat):
  s = 0
  while addr:
    s += addr & 0xF
    addr >>= 4
  for i, b in enumerate(dat):
    s += (b >> 4) + (b & 0xF) if i < len(dat) - 1 else (b >> 4)
  return (8 - s) & 0xF


def honda_msg(addr, counter, payload=0x00, top_bits=0, length=8):
  dat = bytearray([payload] * length)
  dat[-1] = (top_bits << 6) | (counter << 4)
  dat[-1] |= honda_checksum(addr, dat)
  return bytes(dat)


def steer_msg(counter, payload=0x11):
  dat = bytearray([payload] * 5)
  dat[2] = 0x80  # torque active: arm the panda steer-bypass buffer
  dat[4] = counter << 4
  dat[4] |= honda_checksum(STEERING_CONTROL, dat)
  return bytes(dat)


class HondaRadarRaceBase(unittest.TestCase):
  PT_BUS: int
  SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    if cls is HondaRadarRaceBase:
      raise unittest.SkipTest

  def setUp(self):
    # park every slot from the previous test: a frame older than any staleness limit is dropped
    self.now = getattr(HondaRadarRaceBase, "last_now", 0) + 1000 * MS
    lpp.fake_set_time(self.now)
    lpp.set_safety_hooks(CarParams.SafetyModel.hondaBosch, self.SAFETY_PARAM)
    lpp.comms_can_reset()
    libpanda_py.fake_can_enabled.value = True
    libpanda_py.fake_tx_hook_bypass.value = True
    for bus in range(3):
      libpanda_py.fake_tx_mailbox_busy[bus] = False
    lpp.fake_set_controls_allowed(True, True)
    for cnt in range(4):
      for addr in (ACC_CONTROL, ACC_CONTROL_ON, ACC_HUD, LKAS_HUD, RADAR_LEAD):
        self.radar(addr, cnt)
    self.tick(10 * MS)
    self.wire()

  def tearDown(self):
    HondaRadarRaceBase.last_now = self.now
    libpanda_py.fake_can_enabled.value = False
    libpanda_py.fake_tx_hook_bypass.value = False
    lpp.fake_set_controls_allowed(False, False)
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    pkt = libpanda_py.CANPacket()
    for q in (lpp.wire_q, lpp.tx1_q, lpp.tx2_q, lpp.tx3_q, lpp.rx_q):
      while lpp.can_pop(q, pkt):
        pass

  # *** helpers ***

  def tick(self, us):
    """Advance time, with unrelated traffic on the powertrain bus every 500 us like in the car"""
    end = self.now + us
    while self.now < end:
      self.now = min(self.now + 500, end)
      lpp.fake_set_time(self.now)
      lpp.fake_can_rx(libpanda_py.make_CANPacket(OTHER, self.PT_BUS, b"\x00" * 8))

  def radar(self, addr, counter, length=8):
    lpp.fake_can_rx(libpanda_py.make_CANPacket(addr, self.PT_BUS, honda_msg(addr, counter, 0xEE, length=length)))

  def op_send(self, addr, bus=None, **kwargs):
    dat = honda_msg(addr, 0, 0x11, **kwargs)
    lpp.can_send(libpanda_py.make_CANPacket(addr, self.PT_BUS if bus is None else bus, dat), self.PT_BUS if bus is None else bus, False)
    return dat

  def wire(self):
    """Frames the panda transmitted since the last call: [(bus, addr, data), ...]"""
    ret = []
    pkt = libpanda_py.CANPacket()
    while lpp.can_pop(lpp.wire_q, pkt):
      ret.append((pkt.bus, pkt.addr, bytes(pkt.data[:DLC_TO_LEN[pkt.data_len_code]])))
    return ret

  def assert_raced(self, frame, addr, counter, payload=0x11, top_bits=0):
    bus, got_addr, dat = frame
    self.assertEqual((bus, got_addr), (self.PT_BUS, addr))
    self.assertEqual(dat[:-1], bytes([payload] * (len(dat) - 1)))
    self.assertEqual(dat[-1] >> 6, top_bits)
    self.assertEqual((dat[-1] >> 4) & 0x3, counter)
    self.assertEqual(dat[-1] & 0xF, honda_checksum(addr, dat))

  def pt_wire(self):
    return [f for f in self.wire() if f[0] == self.PT_BUS]

  # *** tests ***

  def test_sent_5ms_after_radar_with_next_counter(self):
    self.op_send(ACC_CONTROL)
    self.assertEqual(self.wire(), [], "raced frame must wait for the radar")

    self.radar(ACC_CONTROL, 2)
    self.tick(DELAY - 500)
    self.assertEqual(self.wire(), [], "sent too early")
    self.tick(500)
    frames = self.pt_wire()
    self.assertEqual(len(frames), 1)
    self.assert_raced(frames[0], ACC_CONTROL, 3)

  def test_every_radar_frame_is_raced(self):
    # openpilot and the radar both at 50 Hz, with any phase between them
    for phase in (0, 3 * MS, 7 * MS, 12 * MS, 19 * MS):
      with self.subTest(phase=phase):
        sent = []
        for i in range(40):
          self.radar(ACC_CONTROL, i % 4)
          self.tick(phase)
          self.op_send(ACC_CONTROL)
          self.tick(20 * MS - phase)
          sent += [(i, f) for f in self.pt_wire()]
        # the first cycle may have no fresh frame buffered yet
        self.assertGreaterEqual(len(sent), 39)
        for i, f in sent:
          self.assert_raced(f, ACC_CONTROL, (i + 1) % 4)
        self.assertEqual(len({i for i, _ in sent}), len(sent), "one frame per radar frame")

  def test_counter_wraps(self):
    for cnt in range(4):
      self.op_send(ACC_CONTROL)
      self.radar(ACC_CONTROL, cnt)
      self.tick(DELAY)
      frames = self.pt_wire()
      self.assertEqual(len(frames), 1)
      self.assert_raced(frames[0], ACC_CONTROL, (cnt + 1) % 4)
      self.tick(15 * MS)

  def test_upper_bits_preserved(self):
    # bit 6 of the last ACC_CONTROL byte is BRAKE_LIGHTS
    for top_bits in range(4):
      self.op_send(ACC_CONTROL, top_bits=top_bits)
      self.radar(ACC_CONTROL, top_bits)
      self.tick(DELAY)
      frames = self.pt_wire()
      self.assertEqual(len(frames), 1)
      self.assert_raced(frames[0], ACC_CONTROL, (top_bits + 1) % 4, top_bits=top_bits)
      self.tick(15 * MS)

  def test_acc_control_on_is_raced(self):
    self.op_send(ACC_CONTROL_ON)
    self.assertEqual(self.wire(), [], "ACC_CONTROL_ON must not be sent unsynchronised")
    self.radar(ACC_CONTROL_ON, 1)
    self.tick(DELAY)
    frames = self.pt_wire()
    self.assertEqual(len(frames), 1)
    self.assert_raced(frames[0], ACC_CONTROL_ON, 2)

  def test_slow_messages(self):
    # 10 Hz HUD: the buffered frame can be most of a period old when the radar frame arrives
    cnt = 0
    for _ in range(5):
      self.op_send(ACC_HUD)
      self.tick(90 * MS)
      self.radar(ACC_HUD, cnt)
      self.tick(DELAY)
      frames = self.pt_wire()
      self.assertEqual(len(frames), 1)
      self.assert_raced(frames[0], ACC_HUD, (cnt + 1) % 4)
      self.tick(5 * MS)
      cnt = (cnt + 1) % 4

  def test_repeated_radar_counter_not_raced_twice(self):
    self.op_send(ACC_CONTROL)
    self.radar(ACC_CONTROL, 1)
    self.tick(DELAY)
    self.assertEqual(len(self.pt_wire()), 1)
    self.radar(ACC_CONTROL, 1)
    self.tick(DELAY)
    self.assertEqual(self.pt_wire(), [])

  def test_stale_frame_dropped(self):
    # openpilot stopped sending: the stock frames stand
    self.op_send(ACC_CONTROL)
    self.tick(60 * MS)
    self.radar(ACC_CONTROL, 1)
    self.tick(20 * MS)
    self.radar(ACC_CONTROL, 2)
    self.tick(20 * MS)
    self.assertEqual(self.pt_wire(), [])

  def test_controls_not_allowed(self):
    lpp.fake_set_controls_allowed(False, False)
    for addr in (ACC_CONTROL, ACC_CONTROL_ON, ACC_HUD):
      self.op_send(addr)
      self.radar(addr, 1)
    self.tick(DELAY)
    self.assertEqual(self.pt_wire(), [])

  def test_skipped_when_too_close_to_next_radar_frame(self):
    # mailbox held by another frame (e.g. losing arbitration) until the next stock frame is under 5 ms away
    self.op_send(ACC_CONTROL)
    self.radar(ACC_CONTROL, 1)
    libpanda_py.fake_tx_mailbox_busy[self.PT_BUS] = True
    self.tick(15 * MS + 500)
    libpanda_py.fake_tx_mailbox_busy[self.PT_BUS] = False
    lpp.process_can(self.PT_BUS)
    self.tick(4 * MS)
    self.assertEqual(self.pt_wire(), [])

    # and picked up again on the next cycle
    self.op_send(ACC_CONTROL)
    self.radar(ACC_CONTROL, 2)
    self.tick(DELAY)
    frames = self.pt_wire()
    self.assertEqual(len(frames), 1)
    self.assert_raced(frames[0], ACC_CONTROL, 3)

  def test_sent_late_while_clear_of_next_radar_frame(self):
    self.op_send(ACC_CONTROL)
    self.radar(ACC_CONTROL, 1)
    libpanda_py.fake_tx_mailbox_busy[self.PT_BUS] = True
    self.tick(12 * MS)
    self.assertEqual(self.pt_wire(), [])
    libpanda_py.fake_tx_mailbox_busy[self.PT_BUS] = False
    lpp.process_can(self.PT_BUS)
    frames = self.pt_wire()
    self.assertEqual(len(frames), 1)
    self.assert_raced(frames[0], ACC_CONTROL, 2)

  def test_raced_frame_goes_ahead_of_tx_queue(self):
    self.op_send(ACC_CONTROL)
    self.radar(ACC_CONTROL, 1)
    libpanda_py.fake_tx_mailbox_busy[self.PT_BUS] = True
    for _ in range(10):
      lpp.can_send(libpanda_py.make_CANPacket(OTHER, self.PT_BUS, b"\x00" * 8), self.PT_BUS, True)
    self.tick(DELAY)
    libpanda_py.fake_tx_mailbox_busy[self.PT_BUS] = False
    lpp.process_can(self.PT_BUS)
    frames = self.pt_wire()
    self.assertEqual(len(frames), 11)
    self.assert_raced(frames[0], ACC_CONTROL, 2)

  def test_other_messages_untouched(self):
    dat = b"\x01\x02\x03\x04\x05\x06\x07\x08"
    lpp.can_send(libpanda_py.make_CANPacket(OTHER, self.PT_BUS, dat), self.PT_BUS, False)
    self.assertEqual(self.wire(), [(self.PT_BUS, OTHER, dat)])


class TestHondaRadarRaceBosch(HondaRadarRaceBase):
  PT_BUS = 1
  SAFETY_PARAM = BOSCH_LONG | RADAR_LONG_RACE

  def test_lkas_hud_raced(self):
    for length in (5, 8):
      with self.subTest(length=length):
        self.op_send(LKAS_HUD, length=length)
        self.tick(80 * MS)
        self.assertEqual(self.wire(), [])
        self.radar(LKAS_HUD, 0, length=length)
        self.tick(DELAY)
        frames = self.pt_wire()
        self.assertEqual(len(frames), 1)
        self.assertEqual(len(frames[0][2]), length)
        self.assert_raced(frames[0], LKAS_HUD, 1)
        self.tick(300 * MS)

  def test_nothing_sent_to_camera_bus(self):
    self.op_send(ACC_CONTROL)
    self.radar(ACC_CONTROL, 1)
    self.tick(DELAY)
    self.assertEqual([f[0] for f in self.wire()], [self.PT_BUS])

  def test_steer_bypass_5ms_after_radar_with_race(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hondaBosch, BOSCH_LONG | RADAR_LONG_RACE | STEER_BYPASS)
    lpp.fake_set_controls_allowed(True, True)
    self.tick(10 * MS)
    self.wire()
    pkt = libpanda_py.make_CANPacket(STEERING_CONTROL, self.PT_BUS, steer_msg(0))
    lpp.can_send(pkt, self.PT_BUS, False)
    self.assertEqual(self.wire(), [], "steer must stay buffered until after the radar")
    lpp.fake_can_rx(libpanda_py.make_CANPacket(STEERING_CONTROL, self.PT_BUS, steer_msg(2, 0xEE)))
    self.tick(DELAY - 500)
    self.assertEqual(self.wire(), [], "steer sent on radar RX breaks the 5 ms lead")
    self.tick(500)
    frames = self.pt_wire()
    self.assertEqual(len(frames), 1)
    self.assertEqual(frames[0][1], STEERING_CONTROL)
    self.assertEqual((frames[0][2][4] >> 4) & 0x3, 3)


class TestHondaRadarRaceCanfd(HondaRadarRaceBase):
  PT_BUS = 0
  SAFETY_PARAM = BOSCH_LONG | BOSCH_CANFD | RADAR_LONG_RACE

  def test_radar_lead_raced(self):
    cnt = 0
    for _ in range(4):
      self.op_send(RADAR_LEAD)
      self.tick(190 * MS)
      self.radar(RADAR_LEAD, cnt)
      self.tick(DELAY)
      frames = self.wire()
      self.assertEqual(len(frames), 1, "RADAR_LEAD is not mirrored to the camera")
      self.assert_raced(frames[0], RADAR_LEAD, (cnt + 1) % 4)
      self.tick(5 * MS)
      cnt = (cnt + 1) % 4

  def test_lkas_hud_not_raced(self):
    # the radar does not send LKAS_HUD on the CAN FD powertrain bus, so there is nothing to race
    dat = self.op_send(LKAS_HUD)
    self.assertEqual(self.wire(), [(self.PT_BUS, LKAS_HUD, dat)])

  def test_mirrored_to_camera(self):
    for addr in (ACC_CONTROL, ACC_HUD):
      with self.subTest(addr=hex(addr)):
        self.op_send(addr, bus=2)
        self.op_send(addr)
        self.assertEqual(self.wire(), [], "camera copy must be timed like the powertrain one")
        self.radar(addr, 1)
        self.tick(DELAY)
        frames = self.wire()
        self.assertEqual(sorted(f[0] for f in frames), [0, 2])
        self.assertEqual(frames[0][1:], frames[1][1:])
        self.assert_raced(next(f for f in frames if f[0] == 0), addr, 2)
        self.tick(300 * MS)


if __name__ == "__main__":
  unittest.main()
