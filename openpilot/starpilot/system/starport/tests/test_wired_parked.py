"""Over the cable, StarPort waits at the USB port while parked, so the car finds it as soon as its screen is on."""
import threading
import time
from types import SimpleNamespace

import pytest

from openpilot.starpilot.system.starport import auto_connect, supervisor as supervisor_module, usb_accessory as usb
from openpilot.starpilot.system.starport.auto_connect import AutoConnectPolicy
from openpilot.starpilot.system.starport.tests.fake_head_unit import make_identity
from openpilot.starpilot.system.starport.tests.test_starport import make_supervisor

STOP, LIMIT = auto_connect.STOP_AFTER, auto_connect.PARKED_LIMIT


@pytest.fixture(scope="module")
def identity(tmp_path_factory):
  return make_identity(tmp_path_factory.mktemp("identity"))


def decide(policy, now, onroad=False, car=False, running=False, wait=True):
  return policy.decide(now, enabled=True, onroad=onroad, car_link=car, ready=True, running=running, wait_parked=wait and not onroad)


# -------------------------------------------------------------------- policy

def test_waits_with_no_car_in_sight_only_when_asked_to():
  assert decide(AutoConnectPolicy(), 0) == "start"
  assert decide(AutoConnectPolicy(), 0, wait=False) is None


def test_a_wait_lasts_all_night():
  policy = AutoConnectPolicy()
  assert decide(policy, 0) == "start"
  assert all(decide(policy, now, running=True) is None for now in range(2, 12 * 3600, 60))


def test_ends_once_the_car_has_come_and_gone_then_waits_again():
  policy = AutoConnectPolicy()
  assert decide(policy, 0) == "start"
  assert decide(policy, 100, car=True, running=True) is None
  assert decide(policy, 102, running=True) is None
  assert decide(policy, 101 + STOP, running=True) is None
  assert decide(policy, 102 + STOP, running=True) == "stop"
  assert decide(policy, 104 + STOP) == "start"


def test_runs_on_through_the_start_of_a_drive_and_while_the_parked_car_is_awake():
  policy = AutoConnectPolicy()
  assert decide(policy, 0) == "start"
  assert decide(policy, 10, car=True, running=True) is None
  assert all(decide(policy, now, onroad=True, car=True, running=True) is None for now in range(20, 7200, 10))
  assert all(decide(policy, now, car=True, running=True) is None for now in range(7200, 7200 + int(LIMIT), 10))


def test_a_parked_car_that_never_sleeps_ends_it_until_the_next_drive():
  policy = AutoConnectPolicy()
  assert decide(policy, 0) == "start"
  assert decide(policy, 10, car=True, running=True) is None
  assert decide(policy, 10 + LIMIT - 1, car=True, running=True) is None
  assert decide(policy, 10 + LIMIT, car=True, running=True) == "stop"
  assert decide(policy, 12 + LIMIT) is None and decide(policy, 9000 + LIMIT) is None
  assert decide(policy, 9001 + LIMIT, onroad=True) == "start"


def test_the_parked_limit_counts_one_stop_at_a_time():
  policy = AutoConnectPolicy()
  assert decide(policy, 0) == "start"
  now = 0
  for _ in range(4):  # short errands: 40 min parked awake, then a drive
    assert all(decide(policy, now + t, car=True, running=True) is None for t in range(0, 2400, 10))
    assert decide(policy, now + 2400, onroad=True, car=True, running=True) is None
    now += 2410


def test_a_session_started_by_hand_has_no_parked_limit():
  policy = AutoConnectPolicy()
  policy.manual_start()
  assert all(decide(policy, now, car=True, running=True) is None for now in range(0, 3 * int(LIMIT), 10))


def test_disconnect_holds_until_the_next_drive():
  policy = AutoConnectPolicy()
  assert decide(policy, 0) == "start"
  policy.manual_stop(running=True)
  assert decide(policy, 2) is None and decide(policy, 5000) is None
  assert decide(policy, 5001, onroad=True) == "start"


def test_the_next_wait_is_not_by_hand():
  policy = AutoConnectPolicy()
  policy.manual_start()
  assert decide(policy, 0, car=True, running=True) is None
  assert decide(policy, 2) == "start"            # that session is over
  assert decide(policy, 10, car=True, running=True) is None
  assert decide(policy, 10 + LIMIT, car=True, running=True) == "stop"


def test_a_drive_ends_the_by_hand_exemption():
  policy = AutoConnectPolicy()
  policy.manual_start()
  assert decide(policy, 0, onroad=True, car=True, running=True) is None
  assert decide(policy, 10, car=True, running=True) is None
  assert decide(policy, 10 + LIMIT, car=True, running=True) == "stop"


# ---------------------------------------------------------------- supervisor

class Parked:
  """The real supervisor and its housekeeping, with a stand-in for the session, the car's port and the clock."""

  def __init__(self, identity, tmp_path, monkeypatch, connection="wired"):
    self.onroad, self.awake, self.adb, self.blocked, self.alive = False, False, False, "", False
    self.starts, self.stops = [], 0
    self.now = 1000.0
    self.sup, _ = make_supervisor(identity, tmp_path, monkeypatch, lambda *a, **k: None)
    self.sup.config.update(connection=connection, auto_connect=True)
    self.sup._onroad = lambda: self.onroad
    monkeypatch.setattr(supervisor_module, "wired_blocker", lambda: self.blocked)
    monkeypatch.setattr(usb, "adb_enabled", lambda: self.adb)
    monkeypatch.setattr(usb, "car_connected", lambda: self.awake)
    monkeypatch.setattr(self.sup, "_session_alive", lambda: self.alive)
    monkeypatch.setattr(self.sup, "start", self.start)
    monkeypatch.setattr(self.sup, "stop", self.stop)

  def start(self, trigger="manual"):
    self.starts.append(trigger)
    self.alive = True
    self.sup._set(state="waiting_for_usb", running=True)

  def stop(self, *args, **kwargs):
    self.stops += 1
    self.alive = False
    self.sup._set(state="idle", running=False)

  def run(self, seconds):
    for _ in range(int(seconds / 2)):
      self.now += 2
      self.sup._auto_connect(self.now)


@pytest.fixture
def parked(identity, tmp_path, monkeypatch):
  return lambda **kwargs: Parked(identity, tmp_path, monkeypatch, **kwargs)


def test_a_whole_day(parked):
  day = parked()
  day.run(4)
  assert day.starts == ["parked"] and day.sup.waiting_parked()
  day.run(8 * 3600)
  assert day.starts == ["parked"] and not day.stops, "waits all night"
  day.awake = True                              # he gets in: the car finds it before the drive
  day.sup._set(state="streaming")
  day.run(120)
  assert not day.sup.waiting_parked()
  day.onroad = True
  day.run(1200)
  day.onroad = False                            # parked, the screen still on
  day.run(300)
  assert day.starts == ["parked"] and not day.stops, "one session from getting in to getting out"
  day.awake = False
  day.run(supervisor_module.WIRED_CAR_HOLD + STOP - 10)
  assert not day.stops
  day.run(20)
  assert day.stops == 1 and day.starts == ["parked", "parked"], "ready for the next time"


def test_a_reconnect_does_not_look_like_a_sleeping_car(parked):
  car = parked()
  car.run(4)
  def retry(minutes):
    for _ in range(int(minutes * 60 / 16)):
      car.awake = True
      car.run(12)
      car.awake = False  # the comma drops its side to try again
      car.run(4)
  retry(LIMIT / 60 - 2)
  assert not car.stops
  retry(4)
  assert car.stops == 1, "and the parked limit still counts it as awake"


@pytest.mark.parametrize("adb", [True, None])
def test_adb_keeps_the_port_while_parked(parked, adb):
  car = parked()
  car.adb = adb
  car.run(60)
  assert car.starts == []
  car.onroad = True
  car.run(4)
  assert car.starts == ["onroad"], "a drive starts it as before"


@pytest.mark.parametrize("want", ["adb", "jetlink", "auto off"])
def test_a_wait_gives_the_port_up(parked, want):
  car = parked()
  car.run(4)
  assert car.sup.waiting_parked()
  if want == "adb":
    car.adb = True
  elif want == "jetlink":
    car.blocked = "Turn off JetLink"
  else:
    car.sup.config["auto_connect"] = False
  car.run(60)
  assert car.stops == 1 and car.starts == ["parked"]


@pytest.mark.parametrize("by_hand", [False, True])
def test_nothing_is_taken_from_a_drive_or_a_session_started_by_hand(parked, by_hand):
  car = parked()
  if by_hand:
    car.sup.auto.manual_start()
    car.start()
  else:
    car.onroad = True
    car.run(4)
  car.adb = True
  car.run(60)
  assert not car.sup.waiting_parked() and not car.stops


def test_wireless_does_not_wait_parked(parked):
  car = parked(connection="wireless")
  car.sup.config["receiver_address"] = "AA:BB:CC:DD:EE:01"
  car.sup._phone().connected = False
  car.run(120)
  assert car.starts == []


def test_changing_the_connection_ends_a_wait(parked):
  car = parked()
  car.sup._thread = SimpleNamespace(is_alive=lambda: car.alive)
  car.run(4)
  car.sup.set_connection("wireless")
  assert car.stops == 1 and car.sup.config["connection"] == "wireless"


def test_changing_the_connection_does_not_end_a_live_session(parked):
  car = parked()
  car.sup._thread = SimpleNamespace(is_alive=lambda: car.alive)
  car.run(4)
  car.sup._set(state="streaming")
  with pytest.raises(RuntimeError, match="Stop Android Auto"):
    car.sup.set_connection("wireless")


def test_bluetooth_can_be_turned_off_during_a_wait(parked):
  car = parked()
  car.sup._shared_bluetooth_owner = SimpleNamespace(companion_power=lambda *a: "off", set_power=lambda *a: "off", power=lambda *a: "off")
  car.run(4)
  try:
    car.sup.companion_power(False, ())
  except AttributeError:
    pass  # past the refusal, into the stand-in owner
  car.sup._set(state="streaming")
  from openpilot.starpilot.bluetooth.owner import BluetoothRejected
  with pytest.raises(BluetoothRejected):
    car.sup.companion_power(False, ())


# ------------------------------------------------------- the real session loop

def test_the_real_session_waits_and_answers_when_the_car_wakes(identity, tmp_path, monkeypatch):
  """The real _run, _attempt_usb and policy: no car for a while, then the car's port comes alive."""
  car = {"awake": False}
  ready = threading.Event()

  class Gadget:
    def __init__(self, log): self.accessory = False
    def prepare(self, direct=False, phone=False): pass
    def switch_to_accessory(self): self.accessory = True
    def connection_state(self): return "CONFIGURED" if car["awake"] else "DISCONNECTED"
    def detach(self): pass
    def restore(self): pass

  class Listener:
    def next(self, timeout):
      time.sleep(0.02)
      return {"DEVPATH": "/devices/virtual/misc/usb_accessory", "ACCESSORY": "START"} if car["awake"] else None
    def close(self): pass

  class Bridge:
    def __init__(self, log=None): self.socket = None
    def close(self): pass

  sup, _ = make_supervisor(identity, tmp_path, monkeypatch, lambda *a, **k: None)
  sup.config.update(connection="wired", auto_connect=True)
  sup._onroad = lambda: False
  monkeypatch.setattr(usb, "AccessoryGadget", Gadget)
  monkeypatch.setattr(usb, "UeventListener", Listener)
  monkeypatch.setattr(usb, "AccessoryBridge", Bridge)
  monkeypatch.setattr(usb, "adb_enabled", lambda: False)
  monkeypatch.setattr(usb, "car_connected", lambda: car["awake"])
  monkeypatch.setattr(supervisor_module, "wired_blocker", lambda: "")

  def project(*args, **kwargs):
    sup._stage("streaming")
    ready.set()
    while True:
      sup._wait(0.02)
  monkeypatch.setattr(sup, "_project", project)
  try:
    sup._auto_connect(0.0)
    deadline = time.monotonic() + 5
    while sup.status()["state"] != "waiting_for_usb":
      assert time.monotonic() < deadline, sup.status()
      time.sleep(0.01)
    sup._auto_connect(3600.0)
    assert sup.waiting_parked() and not ready.is_set()
    car["awake"] = True
    assert ready.wait(5)
    sup._auto_connect(3602.0)
    assert sup.status()["running"] and not sup.waiting_parked()
    car["awake"] = False
    sup._auto_connect(3602.0 + supervisor_module.WIRED_CAR_HOLD)
    sup._auto_connect(3602.0 + supervisor_module.WIRED_CAR_HOLD + STOP)
    assert not sup.status()["running"]
  finally:
    sup.stop()


def test_only_a_configured_port_counts_as_the_car(tmp_path, monkeypatch):
  states = {}
  monkeypatch.setattr(usb, "Path", lambda path: tmp_path / str(path).lstrip("/"))
  port = tmp_path / "sys/class/udc/port"
  port.mkdir(parents=True)
  for state in ("configured", "not attached", "attached", "powered", "suspended"):
    (port / "state").write_text(state + "\n")
    states[state] = usb.car_connected("port")
  assert states == {"configured": True, "not attached": False, "attached": False, "powered": False, "suspended": False}
  assert usb.car_connected("missing") is False
