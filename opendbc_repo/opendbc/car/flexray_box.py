"""FlexRay box <-> comma CAN-FD link

The FlexRay box sits on a FlexRay bus and talks to the comma over a private
CAN-FD link on one panda bus. Message layouts are also defined in
opendbc/dbc/generator/flexray/_flexray_box.dbc.

A FlexRay car supplies a FlexRayBoxConfig (which frames it reads, which it
injects into) and uses:
  - FlexRayBoxMonitor: heartbeat presence, FlexRay box resets, CMD_ACKs, injected-frame echoes.
  - route_forwarded(): rewrites forwarded FlexRay frames to address = frame ID so
    a CANParser on the car's FlexRay DBC can decode them.
  - FlexRayBoxSession: the comma -> FlexRay box control traffic (host heartbeat,
    SUBSCRIBE, injection channels, injector enable), a one-time frame
    inventory per FlexRay box session, checked against the config (check_inventory),
    and a splice watchdog fed by note_payload().
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

from opendbc.car.carlog import carlog

PROTO_MAJOR = 1
PROTO_MINOR = 3
PROTO_VERSION = (PROTO_MAJOR << 4) | PROTO_MINOR

# 29-bit control block
CANID_HEARTBEAT = 0x1FFFF000
CANID_INVENTORY = 0x1FFFF003
CANID_CMD = 0x1FFFF010
CANID_CMD_ACK = 0x1FFFF011
CANID_HOST_HEARTBEAT = 0x1FFFF012

CMD_GET_STATUS = 0x01
CMD_INJECTOR_ENABLE = 0x02
CMD_CHANNEL_CONFIGURE = 0x03
CMD_CHANNEL_UNCONFIGURE = 0x04
CMD_SUBSCRIBE = 0x05
CMD_SET_DATA_RATE = 0x08
CMD_GET_INVENTORY = 0x0B

ACK_OK = 0
ACK_UNKNOWN_CMD = 3

SUB_MODE_REPLACE = 2
SUB_MODE_APPEND = 3
SUB_MAX_TOTAL = 64  # entries the FlexRay box holds
SUB_MAX_ENTRIES = 14  # per SUBSCRIBE message

CHANNEL_SCHEMA_V2 = 0x20  # adjacency trigger
CHANNEL_SCHEMA_V3 = 0x30  # adds payload_id: its own payload slot, so one frame can have several phase channels

DATA_RATE_2M = 0  # the FlexRay box's boot rate and the panda default
DATA_RATE_5M = 1

# Forwarded FlexRay frames: ID = tag << 19 | source << 17 | frame_id << 6 | cycle
FWD_TAG_SINGLE = 0x001
FWD_TAG_SEGMENTED = 0x002
SRC_VEHICLE = 0  # FR2
SRC_ECU = 1      # FR1
SRC_INJECTED = 2
SRC_BYPASS = 3
GENUINE_SOURCES = (SRC_VEHICLE, SRC_ECU, SRC_BYPASS)  # the FlexRay box forwards only what it receives on each side

# CHANNEL_CONFIGURE fields
SOURCE_MASK_FR1 = 0x08
SOURCE_MASK_FR2 = 0x04
DIRECTION_TO_FR1 = 0  # toward the ECU side

HEARTBEAT_LEN = 8
HOST_HEARTBEAT_LEN = 12  # sendable as CAN-FD with BRS
CMD_LEN = 64
HEARTBEAT_TIMEOUT_NS = 2_500_000_000  # the FlexRay box beats at 1 Hz once it hears the comma; allow two misses

# FlexRayBoxSession timing, in 100 Hz frames
HOST_HEARTBEAT_STEP = 10
CMD_ACK_TIMEOUT = 20
CMD_RETRY_BACKOFF = 100
INVENTORY_DELAY = 500      # after the FlexRay box reports MITM with FlexRay on both sides, so every cycle has been seen
RATE_SETTLE = 50           # no command for 0.5 s after a SET_DATA_RATE ACK while pandad switches the panda
RATE_RETRY_BACKOFF = 3000  # 30 s before asking again after the FlexRay box fell back
RATE_MAX_ATTEMPTS = 3      # per FlexRay box session
INVENTORY_MAX_PAGES = 100
SPLICE_TIMEOUT = 100       # payloads submitted with the injector on and no injected frame echoed back for 1 s
SPLICE_PAYLOAD_GAP = 10    # a longer gap between payloads ends a submission streak

INVENTORY_LEN_CHANGED = 0x01
INVENTORY_SOURCES = (SRC_VEHICLE, SRC_ECU)  # the sides the FlexRay box sees in MITM


def crc8_j1850(data: bytes) -> int:
  """CRC-8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, not reflected. check("123456789") == 0x4B."""
  crc = 0xFF
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


@dataclass(frozen=True)
class Heartbeat:
  proto_major: int
  proto_minor: int
  fw_version: tuple[int, int, int]
  hw_id: int
  mitm: bool
  injector: bool
  fr_vehicle_active: bool
  fr_ecu_active: bool
  unconfirmed_image: bool
  bypass_latched: bool
  forward_all: bool
  comma_alive: bool
  counter: int
  data_rate: int


def parse_heartbeat(data: bytes) -> Heartbeat | None:
  """A heartbeat from a FlexRay box this build can talk to: exact length, valid CRC, same protocol major."""
  if len(data) != HEARTBEAT_LEN or crc8_j1850(data[:7]) != data[7] or (data[0] >> 4) != PROTO_MAJOR:
    return None
  f = data[5]
  return Heartbeat(
    proto_major=data[0] >> 4, proto_minor=data[0] & 0xF, fw_version=(data[1], data[2], data[3]), hw_id=data[4],
    mitm=bool(f & 0x01), injector=bool(f & 0x02), fr_vehicle_active=bool(f & 0x04), fr_ecu_active=bool(f & 0x08),
    unconfirmed_image=bool(f & 0x10), bypass_latched=bool(f & 0x20), forward_all=bool(f & 0x40),
    comma_alive=bool(f & 0x80), counter=data[6] & 0x0F, data_rate=data[6] >> 4,
  )


def build_heartbeat(counter: int = 0, *, mitm: bool = True, injector: bool = False, forward_all: bool = False,
                    comma_alive: bool = True, fw_version: tuple[int, int, int] = (0, 1, 0), hw_id: int = 1,
                    proto_major: int = PROTO_MAJOR, fr_active: bool = True, data_rate: int = 0) -> bytes:
  """FlexRay box-side encoder, for tests and simulators."""
  flags = int(mitm) | (int(injector) << 1) | (0x0C if fr_active else 0) | (int(forward_all) << 6) | (int(comma_alive) << 7)
  d = bytes([(proto_major << 4) | PROTO_MINOR, *fw_version, hw_id, flags, (counter & 0x0F) | ((data_rate & 0x0F) << 4)])
  return d + bytes([crc8_j1850(d)])


@dataclass(frozen=True)
class CmdAck:
  cmd: int
  seq: int
  status: int
  reply: bytes


def parse_cmd_ack(data: bytes) -> CmdAck | None:
  if len(data) < 3:
    return None
  return CmdAck(data[0], data[1], data[2], bytes(data[3:]))


@dataclass(frozen=True)
class InventoryEntry:
  frame_id: int
  len_words: int
  flags: int
  data_cycles: int  # bit n: a data (non-null) frame was seen in cycle n
  null_cycles: int  # bit n: a null frame was seen in cycle n


def parse_inventory(data: bytes) -> tuple[int, list[InventoryEntry]] | None:
  """INVENTORY frame: [source][flags][count] + count x {u16 frame_id, u8 len_words, u8 flags, u64 data, u64 null}."""
  if len(data) < 3 or data[2] > 3 or len(data) < 3 + 20 * data[2]:
    return None
  return data[0], [InventoryEntry(*struct.unpack_from("<HBBQQ", data, 3 + 20 * i)) for i in range(data[2])]


def build_inventory(source: int, entries: list[InventoryEntry], last: bool = True) -> bytes:
  """FlexRay box-side encoder, for tests and simulators."""
  d = bytes([source, int(last), len(entries)])
  for e in entries:
    d += struct.pack("<HBBQQ", e.frame_id, e.len_words, e.flags, e.data_cycles, e.null_cycles)
  return d + bytes(64 - len(d))


def cycle_set(mask: int, base: int) -> int:
  """64-bit set of the cycles where cycle & mask == base."""
  return sum(1 << c for c in range(64) if (c & mask) == base)


def forward_id(source: int, frame_id: int, cycle: int, tag: int = FWD_TAG_SINGLE) -> int:
  return (tag << 19) | ((source & 0x3) << 17) | ((frame_id & 0x7FF) << 6) | (cycle & 0x3F)


def decode_forward_id(address: int) -> tuple[int, int, int, int] | None:
  """(tag, source, frame_id, cycle) for a forwarded FlexRay frame's CAN ID, else None."""
  tag = address >> 19
  if tag not in (FWD_TAG_SINGLE, FWD_TAG_SEGMENTED):
    return None
  return tag, (address >> 17) & 0x3, (address >> 6) & 0x7FF, address & 0x3F


@dataclass(frozen=True)
class FlexRayRoute:
  """A FlexRay frame the car reads. Its cycle filter doubles as the SUBSCRIBE entry.
  source: the side the frame is expected on (SRC_VEHICLE/SRC_ECU), checked against the inventory; None = either."""
  frame_id: int
  cycle_mask: int = 0
  cycle_base: int = 0
  source: int | None = None
  alias_bus: int | None = None  # forwarded frames of this route reach the parser on this bus instead (a separate phase parser)

  def matches(self, cycle: int) -> bool:
    return (cycle & self.cycle_mask) == self.cycle_base


@dataclass(frozen=True)
class InjectionChannel:
  """CHANNEL_CONFIGURE: the FlexRay box sends our mirrored payload as the whole target_id frame, armed at the end of
  trigger_id (the frame in the slot before it, same cycle), in place of the genuine one relayed from source_mask's side."""
  target_id: int
  trigger_id: int
  source_mask: int
  direction: int
  cycle_mask: int
  cycle_base: int
  gate_byte_offset: int | None = None
  gate_mask: int = 0
  gate_expect: int = 0
  payload_id: int = 0  # 11-bit CAN ID this channel takes its payloads on; 0 = target_id (schema v2 behaviour)

  @property
  def tx_id(self) -> int:
    return self.payload_id or self.target_id

  @property
  def source(self) -> int | None:
    if self.source_mask == SOURCE_MASK_FR2:
      return SRC_VEHICLE
    if self.source_mask == SOURCE_MASK_FR1:
      return SRC_ECU
    return None

  def args(self) -> bytes:
    gate = self.gate_byte_offset is not None
    fields = struct.pack("<HHBBBBBBBB", self.target_id, self.trigger_id, self.source_mask, self.direction, self.cycle_mask,
                         self.cycle_base, int(gate), self.gate_byte_offset or 0, self.gate_mask, self.gate_expect)
    if self.payload_id:
      fields += struct.pack("<H", self.payload_id)
      return bytes([CHANNEL_SCHEMA_V3, len(fields)]) + fields
    return bytes([CHANNEL_SCHEMA_V2, len(fields)]) + fields


@dataclass(frozen=True)
class FlexRayBoxConfig:
  bus: int
  routes: tuple[FlexRayRoute, ...]
  channels: tuple[InjectionChannel, ...] = ()
  data_rate: int = DATA_RATE_2M
  record_all: bool = False  # recording build: once the link is fast, also forward every other frame, in groups that take turns if they don't fit together. Never injects.
  route_map: dict[int, FlexRayRoute] = field(init=False, compare=False, hash=False)  # first route of each frame
  routes_by_frame: dict[int, tuple[FlexRayRoute, ...]] = field(init=False, compare=False, hash=False)

  def __post_init__(self):
    if len(self.routes) > SUB_MAX_ENTRIES:
      raise ValueError("SUBSCRIBE append is not implemented; at most 14 routes")
    by_frame: dict[int, list[FlexRayRoute]] = {}
    for r in self.routes:
      by_frame.setdefault(r.frame_id, []).append(r)
    object.__setattr__(self, 'route_map', {fid: rs[0] for fid, rs in by_frame.items()})
    object.__setattr__(self, 'routes_by_frame', {fid: tuple(rs) for fid, rs in by_frame.items()})
    # the FlexRay box refuses overlapping channels on one target and duplicate payload IDs
    for i, a in enumerate(self.channels):
      for b in self.channels[i + 1:]:
        if a.tx_id == b.tx_id:
          raise ValueError(f"channels for frames {a.target_id}/{b.target_id} share payload id {a.tx_id}")
        if a.target_id == b.target_id and cycle_set(a.cycle_mask, a.cycle_base) & cycle_set(b.cycle_mask, b.cycle_base):
          raise ValueError(f"channels for frame {a.target_id} overlap in cycles")

  def subscribe_args(self) -> bytes:
    out = bytes([SUB_MODE_REPLACE, len(self.routes)])
    for r in self.routes:
      out += struct.pack("<HBB", r.frame_id, r.cycle_mask, r.cycle_base)
    return out


@dataclass(frozen=True)
class InventoryCheck:
  problems: tuple[str, ...]
  injection_ok: bool


def check_inventory(config: FlexRayBoxConfig, inventory: dict[int, dict[int, InventoryEntry]]) -> InventoryCheck:
  """Host-side sanity check of the config against what the FlexRay box actually receives (inventory[source][frame_id])"""
  problems = []
  for r in config.routes:
    sources = (r.source,) if r.source is not None else INVENTORY_SOURCES
    wanted = cycle_set(r.cycle_mask, r.cycle_base)
    found = [s for s in sources if r.frame_id in inventory.get(s, {})]
    if not found:
      elsewhere = [s for s in INVENTORY_SOURCES if r.frame_id in inventory.get(s, {})]
      problems.append(f"route {r.frame_id}: not received on source {sources}" + (f" (seen on {elsewhere})" if elsewhere else ""))
    elif not any(inventory[s][r.frame_id].data_cycles & wanted for s in found):
      problems.append(f"route {r.frame_id}: no data in the subscribed cycles (mask {r.cycle_mask:#x} base {r.cycle_base})")
  injection_ok = True
  for ch in config.channels:
    wanted = cycle_set(ch.cycle_mask, ch.cycle_base)
    entry = inventory.get(ch.source, {}).get(ch.target_id) if ch.source is not None else None
    if entry is None:
      problems.append(f"injection target {ch.target_id}: not received on source {ch.source}")
      injection_ok = False
    elif entry.data_cycles & wanted != wanted:
      problems.append(f"injection target {ch.target_id}: no data in cycles {wanted & ~entry.data_cycles:#x}")
      injection_ok = False
    # The trigger must end in every injected cycle (a null frame counts), in an earlier slot, with nothing arriving from
    # the target's side in between: the FlexRay box sends the injected frame in place of the next frame from that side.
    sent = {s: {fid: e.data_cycles | e.null_cycles for fid, e in inventory.get(s, {}).items()} for s in INVENTORY_SOURCES}
    if ch.trigger_id >= ch.target_id:
      problems.append(f"injection target {ch.target_id}: trigger {ch.trigger_id} is not in an earlier slot")
      injection_ok = False
    elif not any(cycles.get(ch.trigger_id, 0) & wanted == wanted for cycles in sent.values()):
      problems.append(f"injection target {ch.target_id}: trigger {ch.trigger_id} not seen in every injected cycle")
      injection_ok = False
    between = sorted(fid for fid, cycles in sent.get(ch.source, {}).items() if ch.trigger_id < fid < ch.target_id and cycles & wanted)
    if between:
      problems.append(f"injection target {ch.target_id}: frames {between} come between trigger {ch.trigger_id} and it")
      injection_ok = False
  return InventoryCheck(tuple(problems), injection_ok)


RECORD_TURN = 100      # 100 Hz frames each group is forwarded for
RECORD_QUEUE = 11      # frames waiting in the FlexRay box at once, it holds 15
FLEXRAY_SLOT = 44e-6   # s from one frame ID to the next, about: 32 bytes at 10 Mbit/s, 113 slots in a 5 ms cycle
RECORD_MAX_LOAD = 0.8  # of the link. Forwarded frames win arbitration over heartbeats and ACKs, so a full link loses the FlexRay box


def link_time(payload_len: int) -> float:
  """Seconds one forwarded frame takes on the link at 5M, stuff bits included"""
  if payload_len > 64:  # sent in segments
    return -(-payload_len // 63) * link_time(64)
  size = next(n for n in (8, 12, 16, 20, 24, 32, 48, 64) if n >= payload_len)
  return (35 * 1.1 + 12) / 500e3 + ((5 + size * 8) * 1.1 + 5 + 21 * 1.25) / 5e6


def most_waiting(sizes: dict[int, int]) -> int:
  """Frames waiting in the FlexRay box at the worst moment, if all of these (frame ID -> bytes) come in every cycle: they arrive faster than they leave"""
  ids, free, most = sorted(sizes), 0., 0
  done: list[float] = []
  for cycle in range(2):
    for f in ids:
      now = cycle * 0.005 + f * FLEXRAY_SLOT
      done = [d for d in done if d > now]
      free = max(free, now) + link_time(sizes[f])
      done.append(free)
      most = max(most, len(done))
  return most


def record_groups(config: FlexRayBoxConfig, inventory: dict[int, dict[int, InventoryEntry]]) -> list[list[bytes]]:
  """Every frame in the inventory, in groups that each fit the link together with the usual routes: a list of SUBSCRIBE args per group.
  One entry per frame ID: right after the relay splits the bus a frame can be listed on both sides, and SUBSCRIBE doesn't tell them apart."""
  usual: dict[int, set[int]] = {}
  for r in config.routes:
    usual.setdefault(r.frame_id, set()).update(c for c in range(64) if r.matches(c))
  frames: dict[int, list[InventoryEntry]] = {}
  for source in GENUINE_SOURCES:  # the vehicle side first
    for e in sorted(inventory.get(source, {}).values(), key=lambda e: e.frame_id):
      if e.data_cycles:
        frames.setdefault(e.frame_id, []).append(e)
  cost = lambda e, cycles: cycles / 64 * 200 * link_time(e.len_words * 2)  # 200 cycles a second
  base = sum(max(cost(e, len(usual[f])) for e in es) for f, es in frames.items() if f in usual)
  first = [struct.pack("<HBB", r.frame_id, r.cycle_mask, r.cycle_base) for r in config.routes]
  sizes = {f: max(e.len_words * 2 for e in es) for f, es in frames.items()}
  always = {f: sizes[f] for f in frames if f in usual}
  groups: list[tuple[float, list[bytes], dict[int, int]]] = []
  for frame_id, es in frames.items():
    more = sum(cost(e, sum(1 for c in range(64) if e.data_cycles >> c & 1 and c not in usual.get(frame_id, ()))) for e in es)
    fits = next((i for i, (load, entries, own) in enumerate(groups) if load + more <= RECORD_MAX_LOAD and len(entries) < SUB_MAX_TOTAL and
                 most_waiting(own | {frame_id: sizes[frame_id]}) <= RECORD_QUEUE), None)
    if fits is None:
      groups.append((base, list(first), dict(always)))
      fits = len(groups) - 1
    load, entries, own = groups[fits]
    groups[fits] = (load + more, entries + [struct.pack("<HBB", frame_id, 0, 0)], own | {frame_id: sizes[frame_id]})
  return [[bytes([SUB_MODE_APPEND if i else SUB_MODE_REPLACE, len(e[i:i + SUB_MAX_ENTRIES])]) + b"".join(e[i:i + SUB_MAX_ENTRIES])
           for i in range(0, len(e), SUB_MAX_ENTRIES)] for _, e, _ in groups]


def route_forwarded(can_packets, config: FlexRayBoxConfig) -> list:
  """Rewrite forwarded FlexRay frames on the FlexRay box bus to (frame_id, payload, bus) for CANParser"""
  out = []
  for nanos, frames in can_packets:
    routed = []
    for frame in frames:
      address, dat, src = frame
      if src == config.bus:
        fwd = decode_forward_id(address)
        if fwd is not None:
          tag, source, frame_id, cycle = fwd
          route = next((r for r in config.routes_by_frame.get(frame_id, ()) if r.matches(cycle)), None)
          if tag == FWD_TAG_SINGLE and source in GENUINE_SOURCES and route is not None:
            routed.append((frame_id, dat, src if route.alias_bus is None else route.alias_bus))
          continue
      routed.append(frame)
    out.append((nanos, routed))
  return out


class FlexRayBoxMonitor:

  def __init__(self, bus: int, timeout_ns: int = HEARTBEAT_TIMEOUT_NS):
    self.bus = bus
    self.timeout_ns = timeout_ns
    self.heartbeat: Heartbeat | None = None
    self.last_heartbeat_nanos = 0
    self.now_nanos = 0
    self.resets = 0  # FlexRay box reboots seen (heartbeat counter discontinuity)
    self.acks: list[CmdAck] = []
    self.inventory_frames: list[tuple[int, list[InventoryEntry]]] = []
    self.injected: dict[int, int] = {}  # frame_id -> injected frames the FlexRay box echoed back (source SRC_INJECTED)
    self.injected_cycles: dict[tuple[int, int], int] = {}  # (frame_id, cycle) -> the same, per cycle (one count per phase)

  @property
  def present(self) -> bool:
    return self.heartbeat is not None and (self.now_nanos - self.last_heartbeat_nanos) <= self.timeout_ns

  def update(self, can_packets) -> None:
    for nanos, frames in can_packets:
      self.now_nanos = max(self.now_nanos, nanos)
      for address, dat, src in frames:
        if src != self.bus:
          continue
        if address == CANID_HEARTBEAT:
          hb = parse_heartbeat(bytes(dat))
          if hb is None:
            continue
          if self.heartbeat is not None and hb.counter != ((self.heartbeat.counter + 1) & 0xF):
            self.resets += 1
          self.heartbeat = hb
          self.last_heartbeat_nanos = nanos
        elif address == CANID_CMD_ACK:
          ack = parse_cmd_ack(bytes(dat))
          if ack is not None:
            self.acks.append(ack)
        elif address == CANID_INVENTORY:
          inv = parse_inventory(bytes(dat))
          if inv is not None:
            self.inventory_frames.append(inv)
        elif (address >> 17) & 0x3 == SRC_INJECTED:
          fwd = decode_forward_id(address)
          if fwd is not None:
            self.injected[fwd[2]] = self.injected.get(fwd[2], 0) + 1
            self.injected_cycles[(fwd[2], fwd[3])] = self.injected_cycles.get((fwd[2], fwd[3]), 0) + 1

  def injected_for(self, channel: InjectionChannel) -> int:
    """Injected frames echoed back in the cycles one channel covers"""
    return sum(n for (fid, cycle), n in self.injected_cycles.items()
               if fid == channel.target_id and (cycle & channel.cycle_mask) == channel.cycle_base)

  def pop_acks(self) -> list[CmdAck]:
    acks, self.acks = self.acks, []
    return acks

  def pop_inventory_frames(self) -> list[tuple[int, list[InventoryEntry]]]:
    frames, self.inventory_frames = self.inventory_frames, []
    return frames


def build_cmd(cmd: int, seq: int, args: bytes = b"") -> bytes:
  if len(args) > CMD_LEN - 4:
    raise ValueError("CMD args are limited to 60 bytes")
  d = bytes([PROTO_VERSION, cmd, seq & 0xFF, len(args)]) + bytes(args)
  return d + bytes(CMD_LEN - len(d))


class FlexRayBoxSession:
  """comma -> FlexRay box control traffic, stepped once per 100 Hz control frame.

  One command is in flight at a time. Desired state is re-asserted after a FlexRay box reset,
  a refused or timed-out command, or a heartbeat that disagrees with it.

  With config.data_rate above the FlexRay box's current rate, the session sends SET_DATA_RATE once the rest is set up;
  pandad (flexray_box_rate.h) switches the panda when it sees the ACK, and the FlexRay box falls back to 2M by itself
  if that fails. Retried after RATE_RETRY_BACKOFF, at most RATE_MAX_ATTEMPTS times per FlexRay box session.

  Once per FlexRay box session (again after a FlexRay box reset), INVENTORY_DELAY frames after the FlexRay box reports MITM with
  FlexRay on both sides, the session pages through GET_INVENTORY for both sides and checks the config against
  it. Problems are logged; a failed injection-target check keeps the injector off. Nothing else depends on it.

  The car reports each mirrored payload it sends with note_payload(). If payloads keep going out for a channel
  whose gate they pass, with the FlexRay box reporting the injector on, but no injected copy of that frame comes
  back for SPLICE_TIMEOUT frames, the session logs an error (once until splices resume) and lists the frame ID in
  splices_stalled. The FlexRay box echoes every frame it splices, so silence means nothing is being spliced.
  """

  def __init__(self, config: FlexRayBoxConfig):
    self.config = config
    self.seq = 0
    self.host_counter = 0
    self.pending: tuple[int, int, int] | None = None  # (cmd, seq, sent frame)
    self.retry_frame = 0
    self.resets_seen = 0
    self.ack_nanos = 0  # heartbeats older than the last ACK predate that command's effect
    self.inventory_rx: list[tuple[int, list[InventoryEntry]]] = [] # inventory can be split across multiple messages
    self.record_failed = False  # the link slowed down or the FlexRay box went quiet while recording: usual frames only from then on
    self.record_pages: list[bytes] | None = None
    self.record_groups: list[list[bytes]] = []
    self.record_turn = 0
    self.record_next = 0
    self._reset_state()

  def _reset_state(self) -> None:
    self.record_failed |= self.record_pages is not None
    self.record_pages = None  # SUBSCRIBE messages still to send; None = not recording
    self.subscribed = False
    self.channels_configured = 0
    self.rate_attempts = 0
    self.rate_retry_frame = 0
    self.inventory_due: int | None = None
    self.inventory_cursor: tuple[int, int] | None = None  # (source index, start_id) of the next page
    self.inventory_pages = 0
    self.inventory_partial: dict[int, dict[int, InventoryEntry]] = {}
    self.inventory: dict[int, dict[int, InventoryEntry]] | None = None
    self.inventory_check: InventoryCheck | None = None
    self.splice_watch: dict[int, tuple[int, int, int]] = {}  # payload id -> (last payload frame, echo count, since frame)
    self.splices_stalled: set[int] = set()

  @property
  def injection_allowed(self) -> bool:
    """False only after the inventory showed the injection target isn't where the channel expects it."""
    return self.inventory_check is None or self.inventory_check.injection_ok

  def _inventory_command(self, frame: int, hb: Heartbeat) -> tuple[int, bytes] | None:
    if self.inventory is not None:
      return None
    if self.inventory_cursor is None:
      if not (hb.mitm and hb.fr_vehicle_active and hb.fr_ecu_active):
        self.inventory_due = None
        return None
      if self.inventory_due is None:
        self.inventory_due = frame + INVENTORY_DELAY
      if frame < self.inventory_due:
        return None
      self.inventory_cursor = (0, 0)
    src_idx, start = self.inventory_cursor
    return CMD_GET_INVENTORY, struct.pack("<BH", INVENTORY_SOURCES[src_idx], start)

  def _inventory_page_done(self, ack: CmdAck, frames: list[tuple[int, list[InventoryEntry]]]) -> None:
    assert self.inventory_cursor is not None
    src_idx, _ = self.inventory_cursor
    source = INVENTORY_SOURCES[src_idx]
    for src, entries in frames:
      if src == source:
        self.inventory_partial.setdefault(source, {}).update({e.frame_id: e for e in entries})
    next_start = struct.unpack_from("<H", ack.reply)[0] if len(ack.reply) >= 2 else 0
    self.inventory_pages += 1
    if next_start != 0 and self.inventory_pages < INVENTORY_MAX_PAGES:
      self.inventory_cursor = (src_idx, next_start)
    elif src_idx + 1 < len(INVENTORY_SOURCES):
      self.inventory_cursor = (src_idx + 1, 0)
    else:
      self._finish_inventory(dict(self.inventory_partial))

  def _finish_inventory(self, inventory: dict[int, dict[int, InventoryEntry]]) -> None:
    self.inventory = inventory
    self.inventory_cursor = None
    self.inventory_check = check_inventory(self.config, inventory)
    counts = {src: len(ids) for src, ids in inventory.items()}
    carlog.warning("FlexRay box inventory: frame IDs per source %s", counts)
    for problem in self.inventory_check.problems:
      carlog.warning("FlexRay box inventory: %s", problem)

  def note_payload(self, frame: int, monitor: FlexRayBoxMonitor, target_id: int, payload: bytes,
                   payload_id: int = 0) -> None:
    """The car sent a mirrored payload for target_id (on payload_id, if the channel has its own) this frame; see the
    class docstring. The splice watch is per channel, keyed by the payload ID."""
    tx_id = payload_id or target_id
    channel = next((ch for ch in self.config.channels if ch.tx_id == tx_id), None)
    hb = monitor.heartbeat
    gated_out = (channel is not None and channel.gate_byte_offset is not None and
                 (channel.gate_byte_offset >= len(payload) or
                  payload[channel.gate_byte_offset] & channel.gate_mask != channel.gate_expect))
    if channel is None or gated_out or hb is None or not hb.injector:
      self.splice_watch.pop(tx_id, None)  # not expected to be spliced
      return
    echoes = monitor.injected_for(channel)
    last = self.splice_watch.get(tx_id)
    if last is None or frame - last[0] > SPLICE_PAYLOAD_GAP or echoes != last[1]:
      if last is not None and echoes != last[1] and tx_id in self.splices_stalled:
        self.splices_stalled.discard(tx_id)
        carlog.warning("FlexRay box: splices of frame %d (payload id %d) resumed", target_id, tx_id)
      self.splice_watch[tx_id] = (frame, echoes, frame)
      return
    since = last[2]
    self.splice_watch[tx_id] = (frame, echoes, since)
    if frame - since >= SPLICE_TIMEOUT and tx_id not in self.splices_stalled:
      self.splices_stalled.add(tx_id)
      carlog.error("FlexRay box: injector on and payloads sent for frame %d (payload id %d), but nothing spliced for %.1f s",
                   target_id, tx_id, (frame - since) / 100)

  def _send(self, frame: int, cmd: int, args: bytes) -> tuple[int, bytes, int]:
    self.inventory_rx = []
    self.seq = (self.seq + 1) & 0xFF
    self.pending = (cmd, self.seq, frame)
    return CANID_CMD, build_cmd(cmd, self.seq, args), self.config.bus

  def _next_command(self, frame: int, monitor: FlexRayBoxMonitor, want_injector: bool) -> tuple[int, bytes] | None:
    hb = monitor.heartbeat
    assert hb is not None
    hb_current = monitor.last_heartbeat_nanos > self.ack_nanos
    want_injector = want_injector and self.injection_allowed and not self.config.record_all
    if self.record_pages is not None and hb_current and hb.data_rate != DATA_RATE_5M:
      self.record_failed, self.record_pages, self.subscribed = True, None, False
    if not self.subscribed or (hb_current and hb.forward_all):
      return CMD_SUBSCRIBE, self.config.subscribe_args()
    if want_injector and self.channels_configured < len(self.config.channels):
      return CMD_CHANNEL_CONFIGURE, self.config.channels[self.channels_configured].args()
    if hb_current and want_injector != hb.injector and (hb.mitm or not want_injector):
      return CMD_INJECTOR_ENABLE, bytes([int(want_injector)])
    if (hb_current and hb.data_rate < self.config.data_rate and self.rate_attempts < RATE_MAX_ATTEMPTS and
        frame >= self.rate_retry_frame):
      return CMD_SET_DATA_RATE, bytes([self.config.data_rate])
    if hb_current:
      inventory = self._inventory_command(frame, hb)
      if inventory is not None:
        return inventory
      if self.config.record_all and self.record_pages is None and self.inventory and not self.record_failed and hb.data_rate == DATA_RATE_5M:
        self.record_groups = record_groups(self.config, self.inventory)
        carlog.warning("FlexRay box: recording every frame, in %d groups", len(self.record_groups))
        self.record_turn, self.record_pages, self.record_next = 0, [], frame
    if self.record_pages == [] and frame >= self.record_next and (self.record_turn == 0 or len(self.record_groups) > 1):
      self.record_pages = list(self.record_groups[self.record_turn % len(self.record_groups)])
      self.record_turn += 1
      self.record_next = frame + RECORD_TURN
    if self.record_pages:  # not held up by the 1 Hz heartbeat, or a turn would mostly be spent switching
      return CMD_SUBSCRIBE, self.record_pages[0]
    return None

  def _handle_ack(self, ack: CmdAck, frame: int, nanos: int) -> None:
    assert self.pending is not None
    cmd, seq, _ = self.pending
    if ack.cmd != cmd or ack.seq != seq:
      return
    self.pending = None
    self.ack_nanos = nanos
    if cmd == CMD_GET_INVENTORY and ack.status == ACK_UNKNOWN_CMD:
      self._finish_inventory({})  # FlexRay box firmware without GET_INVENTORY: don't ask again this session
      self.inventory_check = None
      return
    if ack.status != ACK_OK:
      self.retry_frame = frame + CMD_RETRY_BACKOFF
    elif cmd == CMD_SUBSCRIBE:
      if self.subscribed and self.record_pages:
        self.record_pages.pop(0)
      self.subscribed = True
    elif cmd == CMD_CHANNEL_CONFIGURE:
      self.channels_configured += 1
    elif cmd == CMD_GET_INVENTORY:
      self._inventory_page_done(ack, self.inventory_rx)
    elif cmd == CMD_SET_DATA_RATE:
      self.rate_attempts += 1
      self.rate_retry_frame = frame + RATE_RETRY_BACKOFF
      self.retry_frame = frame + RATE_SETTLE

  def update(self, frame: int, monitor: FlexRayBoxMonitor, want_injector: bool) -> list[tuple[int, bytes, int]]:
    sends = []
    if frame % HOST_HEARTBEAT_STEP == 0:
      self.host_counter = (self.host_counter + 1) & 0xFF
      sends.append((CANID_HOST_HEARTBEAT, bytes([self.host_counter]) + bytes(HOST_HEARTBEAT_LEN - 1), self.config.bus))

    if monitor.resets != self.resets_seen:
      self.resets_seen = monitor.resets
      self._reset_state()
    acks = monitor.pop_acks()
    inventory_frames = monitor.pop_inventory_frames()
    if self.pending is not None and self.pending[0] == CMD_GET_INVENTORY:
      self.inventory_rx += inventory_frames
    if not monitor.present:
      self.pending = None
      self._reset_state()
      return sends

    for ack in acks:
      if self.pending is not None:
        self._handle_ack(ack, frame, monitor.now_nanos)
    if self.pending is not None and frame - self.pending[2] >= CMD_ACK_TIMEOUT:
      self.pending = None
      self.retry_frame = frame + CMD_RETRY_BACKOFF

    if self.pending is None and frame >= self.retry_frame:
      nxt = self._next_command(frame, monitor, want_injector)
      if nxt is not None:
        sends.append(self._send(frame, *nxt))
    return sends
