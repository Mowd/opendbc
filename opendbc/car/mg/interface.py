import time

from opendbc.car import get_safety_config, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.mg.carcontroller import CarController
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.values import CAR, NON_EV_CAR, MgFlags, MgSafetyFlags

# Front radar diagnostic request. HS fingerprint response is 0x73C. Bus 0 is the ADAS CAN at the harness.
RADAR_ADDR = 0x734
RADAR_RESP = 0x73C
RADAR_FRAME = 0x242
POWER_FRAME = 0x16C
# Hyundai and the shared disable helper use normal messages only. Honda Bosch also
# disables network management. The high nibble 0 already means every network
# connected to the radar. Route 169 stopped 0x242 after both commands, while
# 0x16C kept repeating the coast frame.
SILENCE_NORMAL = b"\x28\x83\x01"
SILENCE_NORMAL_AND_NM = b"\x28\x83\x03"
EXTENDED_SESSION = b"\x10\x03"
OBSERVE_S = 0.25
SUBNET_OBSERVE_S = 0.15
SCAN_S = 0.02


def count_bus0_frames(can_recv, duration: float) -> dict[int, int]:
  counts = {RADAR_FRAME: 0, POWER_FRAME: 0}
  deadline = time.monotonic() + duration
  while time.monotonic() < deadline:
    packets = can_recv(wait_for_one=True)
    if not packets:
      time.sleep(0.005)
      continue
    for packet in packets:
      for msg in packet:
        if msg.src == 0 and msg.address in counts:
          counts[msg.address] += 1
  return counts


def observe_silence(can_recv, observe_s: float) -> dict[int, int]:
  # Route 168 counted one leftover 0x242 in the first window and aborted. The radar
  # then resumed about 5 s later. Recount once before treating 0x242 as still alive.
  counts = count_bus0_frames(can_recv, observe_s)
  if counts[RADAR_FRAME] > 0:
    carlog.error(f"MG HS 0x242 count {counts[RADAR_FRAME]}; recounting")
    counts = count_bus0_frames(can_recv, observe_s)
  return counts


def radar_uds(can_recv, can_send, payload: bytes, timeout: float = 0.3) -> bytes | None:
  frame = bytes([len(payload)]) + payload
  can_send([CanData(RADAR_ADDR, frame.ljust(8, b"\x00"), 0)])
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    packets = can_recv(wait_for_one=True)
    if not packets:
      time.sleep(0.005)
      continue
    for packet in packets:
      for msg in packet:
        if msg.src == 0 and msg.address == RADAR_RESP:
          return bytes(msg.dat)
  return None


def uds_accepted(resp: bytes | None, positive: bytes) -> bool:
  return resp is not None and len(resp) > 1 and resp[1:1 + len(positive)] == positive


def scan_diagnostic_responders(can_recv, can_send, scan_s: float) -> list[int]:
  # Read-only tester present. Do not send communication control to these addresses.
  responders: list[int] = []
  for addr in range(0x700, 0x7E0):
    can_send([CanData(addr, b"\x02\x3e\x00\x00\x00\x00\x00\x00", 0)])
    deadline = time.monotonic() + scan_s
    hit = None
    while time.monotonic() < deadline:
      packets = can_recv(wait_for_one=True)
      if not packets:
        time.sleep(0.002)
        continue
      for packet in packets:
        for msg in packet:
          if msg.src != 0 or msg.address != addr + 8 or len(msg.dat) < 2:
            continue
          service = msg.dat[1]
          if service in (0x7E, 0x7F):
            hit = msg.address
    if hit is not None and hit not in responders:
      responders.append(hit)
  carlog.error("MG HS diagnostic responders " + " ".join(hex(addr) for addr in responders))
  return responders


def restore_radar_silence(can_recv, can_send) -> None:
  radar_uds(can_recv, can_send, EXTENDED_SESSION)
  disable_ecu(can_recv, can_send, bus=0, addr=RADAR_ADDR, com_cont_req=SILENCE_NORMAL_AND_NM)


def silence_radar_subnet(can_recv, can_send, subnet: int) -> bytes | None:
  # High nibble 1-14 selects one subnet. Route 16b showed 0x16C still arriving on
  # bus 0 after the all-network commands, so the radar may have applied those
  # commands to only one of its own buses.
  radar_uds(can_recv, can_send, EXTENDED_SESSION)
  communication_type = ((subnet & 0x0F) << 4) | 0x03
  return radar_uds(can_recv, can_send, bytes([0x28, 0x03, communication_type]))


def silence_radar_for_longitudinal(can_recv, can_send, communication_control=None,
                                   observe_s: float = OBSERVE_S) -> dict[int, int]:
  """Silence the MG HS radar, then keep going until 0x16C stops or the radar-side steps are exhausted.

  openpilot may transmit 0x16C only after the stock frame is absent. A remaining stock
  frame is logged and left alone: a second transmitter drove bus 0 off on route 165.
  """
  if communication_control is not None:
    if not disable_ecu(can_recv, can_send, bus=0, addr=RADAR_ADDR, com_cont_req=communication_control):
      carlog.error("MG HS radar disable failed; not starting openpilot longitudinal")
      raise RuntimeError("MG HS radar UDS disable failed")
    return observe_silence(can_recv, observe_s)

  if not disable_ecu(can_recv, can_send, bus=0, addr=RADAR_ADDR, com_cont_req=SILENCE_NORMAL):
    carlog.error("MG HS radar disable failed; not starting openpilot longitudinal")
    raise RuntimeError("MG HS radar UDS disable failed")

  counts = observe_silence(can_recv, observe_s)
  carlog.error(f"MG HS after 0x28 83 01: 0x242 {counts[RADAR_FRAME]} 0x16C {counts[POWER_FRAME]}")
  if counts[RADAR_FRAME] > 0:
    carlog.error("MG HS radar 0x242 still present after silence; not starting openpilot longitudinal")
    raise RuntimeError("MG HS radar 0x242 still present")

  if counts[POWER_FRAME] > 0:
    carlog.error("MG HS 0x16C still present; trying communication type 0x03")
    disable_ecu(can_recv, can_send, bus=0, addr=RADAR_ADDR, com_cont_req=SILENCE_NORMAL_AND_NM)
    counts = observe_silence(can_recv, observe_s)
    carlog.error(f"MG HS after 0x28 83 03: 0x242 {counts[RADAR_FRAME]} 0x16C {counts[POWER_FRAME]}")
    if counts[RADAR_FRAME] > 0:
      carlog.error("MG HS radar 0x242 returned after 0x28 83 03; not starting openpilot longitudinal")
      raise RuntimeError("MG HS radar 0x242 still present")

  if counts[POWER_FRAME] > 0:
    # Route 16b rejected programming session with 7F 10 83, the same engineIsRunning
    # code that rejected reset. Subnet commands stay on the radar and can run while READY.
    carlog.error("MG HS 0x16C still present; trying radar subnet communication control")
    for subnet in range(1, 15):
      resp = silence_radar_subnet(can_recv, can_send, subnet)
      carlog.error(f"MG HS subnet {subnet} response {None if resp is None else resp.hex()}")
      counts = observe_silence(can_recv, min(observe_s, SUBNET_OBSERVE_S))
      carlog.error(f"MG HS after subnet {subnet}: 0x242 {counts[RADAR_FRAME]} 0x16C {counts[POWER_FRAME]}")
      if counts[RADAR_FRAME] > 0:
        carlog.error("MG HS radar 0x242 returned during subnet silence; not starting openpilot longitudinal")
        raise RuntimeError("MG HS radar 0x242 still present")
      if counts[POWER_FRAME] == 0:
        carlog.error("MG HS stock 0x16C stopped; openpilot can send the power request")
        return counts
    carlog.error("MG HS subnet silence did not stop 0x16C; restoring radar silence")
    restore_radar_silence(can_recv, can_send)
    counts = observe_silence(can_recv, observe_s)
    carlog.error(f"MG HS after restoring silence: 0x242 {counts[RADAR_FRAME]} 0x16C {counts[POWER_FRAME]}")
    if counts[RADAR_FRAME] > 0:
      carlog.error("MG HS radar 0x242 returned after subnet silence; not starting openpilot longitudinal")
      raise RuntimeError("MG HS radar 0x242 still present")

  if counts[POWER_FRAME] > 0:
    carlog.error("MG HS stock 0x16C still present; openpilot will not transmit 0x16C")
  else:
    carlog.error("MG HS stock 0x16C stopped; openpilot can send the power request")
  return counts


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  # init() is static and runs before the control loop. The controller reads this
  # through CarState, because a stopped 0x16C will not appear in later updates.
  power_frame_cleared = False

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "mg"
    ret.dashcamOnly = candidate not in NON_EV_CAR

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.mg)]
    if candidate in NON_EV_CAR:
      ret.safetyConfigs[0].safetyParam |= MgSafetyFlags.NON_EV.value
    # MG HS PHEV or 1.5 ICE: only the PHEV has the HCU, whose brake switch frame (0xAF) the ICE doesn't send
    if candidate == CAR.MG_HS and 0xaf in fingerprint[0]:
      ret.flags |= MgFlags.PHEV.value
      ret.safetyConfigs[0].safetyParam |= MgSafetyFlags.PHEV.value

    ret.steerActuatorDelay = 0.3
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.radarUnavailable = True
    # Experimental: MG HS only. Default off, so stock ACC and stock AEB stay in place.
    ret.alphaLongitudinalAvailable = candidate == CAR.MG_HS
    ret.openpilotLongitudinalControl = bool(alpha_long) and ret.alphaLongitudinalAvailable
    if ret.openpilotLongitudinalControl:
      # Stock ACC is gone with the radar, so SET/RES engage openpilot and it can resume from a stop.
      ret.pcmCruise = False
      ret.autoResumeSng = True
      ret.minEnableSpeed = -1.
      ret.safetyConfigs[0].safetyParam |= MgSafetyFlags.LONG.value

    return ret

  @staticmethod
  def init(CP, can_recv, can_send, communication_control=None):
    CarInterface.power_frame_cleared = False
    if CP.carFingerprint == CAR.MG_HS and CP.openpilotLongitudinalControl:
      # WARNING: this disables stock AEB.
      counts = silence_radar_for_longitudinal(can_recv, can_send, communication_control)
      CarInterface.power_frame_cleared = counts[POWER_FRAME] == 0

  def update(self, can_packets):
    # 0x16C is not in the MG DBC. Route 165 kept receiving the stock frame on bus 0
    # after radar silence, and transmitting another 0x16C drove the bus off.
    if self.CP.carFingerprint == CAR.MG_HS and self.CP.openpilotLongitudinalControl:
      self.CS.stock_power_cleared = CarInterface.power_frame_cleared
      for nanos, frames in can_packets:
        for address, _dat, src in frames:
          if address == 0x16C and src == 0:
            self.CS.stock_power_nanos = nanos
    return super().update(can_packets)
