"""Over the cable, a car that takes the connection but says nothing is reconnected soon instead of after the growing backoff."""
import socket
import threading

import pytest

from openpilot.starpilot.system.starport import identity as identity_store, supervisor as supervisor_module
from openpilot.starpilot.system.starport.session import PeerRequestedStop
from openpilot.starpilot.system.starport.tests.fake_head_unit import FakeHeadUnit, make_identity
from openpilot.starpilot.system.starport.tests.test_starport import make_supervisor

STANDARD = 15.0
SHORT = 10.0
BACKOFF = (2.0, 4.0, 8.0, 15.0, 30.0)
PING = bytes((0, 3, 0, 4)) + b"\x00\x0b\x08\x01"  # a control keepalive, before any version request


@pytest.fixture(scope="module")
def identity(tmp_path_factory):
  return make_identity(tmp_path_factory.mktemp("identity"))


class Drive:
  """The supervisor's own retry loop and projection start, with a car that behaves per attempt. Nothing really waits."""

  def __init__(self, identity, tmp_path, monkeypatch, car, attempts, connection="wired"):
    self.waits, self.delays, self.authenticated = [], [], []
    self.car, self.attempts, self.held = car, attempts, []
    drive = self
    self.sup, _ = make_supervisor(identity, tmp_path, monkeypatch, lambda *a, **k: None)
    monkeypatch.setattr(supervisor_module, "BACKOFF_SECONDS", BACKOFF)
    self.sup.config.update(connection=connection, car_type="builtin")

    class Session(supervisor_module.ProjectionSession):
      def authenticate(self):
        drive.waits.append(self.version_wait)
        self.version_wait = 5.0 if drive.car(len(drive.waits)) == "answers" else 0.05
        super().authenticate()
        drive.authenticated.append(len(drive.waits))
        raise PeerRequestedStop("the test ends here")

    monkeypatch.setattr(supervisor_module, "ProjectionSession", Session)
    self.sup._attempt = self.attempt
    self.sup._wait_backoff = self.wait_backoff

  def attempt(self, lease):
    ident = identity_store.load_identity()
    self.sup._project(None, supervisor_module.NoLease(), ident, connect=self.connect)

  def connect(self):
    what = self.car(len(self.waits) + 1)
    if what == "answers":
      head_unit = FakeHeadUnit(self.identity)
      self.held.append(head_unit)
      return socket.create_connection(("127.0.0.1", head_unit.port), timeout=5)
    phone, car = socket.socketpair()
    self.held.append(car)
    if what == "pings":
      car.sendall(PING)
    elif what == "hangs up":
      car.close()
    return phone

  def wait_backoff(self, delay, car_can_wake):
    self.delays.append(delay)
    if len(self.delays) >= self.attempts:
      raise supervisor_module.Cancelled()

  def run(self):
    thread = threading.Thread(target=self.sup._run, args=(self.sup._generation,), daemon=True)
    thread.start()
    thread.join(20)
    assert not thread.is_alive()
    for held in self.held:
      held.close()
    return self


@pytest.fixture
def drive(identity, tmp_path, monkeypatch):
  def make(car, attempts, **kwargs):
    made = Drive(identity, tmp_path, monkeypatch, car, attempts, **kwargs)
    made.identity = identity
    return made
  return make


def test_the_waits_are_the_measured_ones():
  assert supervisor_module.WIRED_FIRST_REPLY_WAIT == SHORT  # answers came within 9 s
  assert supervisor_module.WIRED_SILENT_RETRY == 2.0


def test_a_silent_car_is_reconnected_every_few_seconds(drive):
  done = drive(lambda n: "silent", 6).run()
  assert done.delays == [2.0] * 6
  assert done.waits == [SHORT, SHORT, STANDARD] * 2, "every third try leaves a slow car the full wait"
  assert done.sup.status()["error"] == "Authenticating: timed out", "the reason still reaches Galaxy"


def test_a_car_that_stays_silent_is_never_left_without_a_phone_for_long(drive):
  done = drive(lambda n: "silent", 30).run()  # one evening drive had 31 silent tries in a row
  assert done.delays == [2.0] * 30
  assert done.waits == [SHORT, SHORT, STANDARD] * 10


def test_the_car_answers_a_later_try(drive):
  done = drive(lambda n: "answers" if n == 3 else "silent", 5).run()
  assert done.authenticated == [3]
  assert done.delays == [2.0, 2.0, 15.0, 2.0, 2.0], "a stop the car asked for keeps the standard wait"
  assert done.waits == [SHORT, SHORT, STANDARD, SHORT, SHORT], "the count starts over once the car has answered"


def test_a_car_that_talks_slowly_keeps_the_standard_wait(drive):
  done = drive(lambda n: "pings", 4).run()
  assert done.waits == [SHORT] + [STANDARD] * 3
  assert done.delays == [4.0, 8.0, 15.0, 30.0]


def test_a_car_that_drops_the_cable_keeps_the_standard_backoff(drive):
  done = drive(lambda n: "hangs up", 4).run()
  assert done.delays == [4.0, 8.0, 15.0, 30.0]


@pytest.mark.parametrize("connection", ["wireless", "headunitpad"])
def test_other_connections_are_unchanged(drive, connection):
  done = drive(lambda n: "silent", 4, connection=connection).run()
  assert done.waits == [STANDARD] * 4
  assert done.delays == [4.0, 8.0, 15.0, 30.0]


def test_a_new_drive_starts_over(drive):
  made = drive(lambda n: "silent", 14).run()
  made.waits, made.delays, made.attempts = [], [], 2
  made.sup._slow_talker = True
  made.run()
  assert made.waits == [SHORT, SHORT] and made.delays == [2.0, 2.0]
