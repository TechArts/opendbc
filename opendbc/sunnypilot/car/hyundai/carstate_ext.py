"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import copy
from enum import StrEnum

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.hyundai.values import HyundaiFlags, CAR
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP


CAMERA_STALE_FRAMES = 30  # 0.3 s of CarState updates: strictly inside the panda's 0.5 s (HYUNDAI_CANFD_HB_LKA_STALE_US / _HOLD_US)


def ccnc_lfa_steering(CP, CP_SP) -> bool:
  """A CCNC car whose camera steers through LFA (no ADAS ECU taking LKAS): the GV70 path of the CCNC messages."""
  return bool(CP_SP.flags & HyundaiFlagsSP.CCNC and not CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)


class CarStateExt:
  cruise_btns_msg_canfd: str

  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.aBasis = 0.0
    self.msg_161 = {}
    self.msg_162 = {}
    self.msg_1b5 = {}  # the camera's lane positions (FR_CMR_03_50ms): the dash's lane lines move with them during a lane change
    self.mdps = {}
    self.cruise_buttons_msg = {}
    self.lfa_alt = {}
    self.cam_lfa_icon = None  # the camera's own LFA_ICON (0x161) and LKA_SysIndReq (0x12A), None unless fresh (CAMERA_HANDBACK lane-keeping window)
    self.cam_lka_ind = None
    self.speed_limiter_request = False  # the engine's speed limiter (EMS_01_10ms ENG_SldSwSta / ENG_SldFuncSta not 0), False while stale
    self.speed_limiter_on = False
    self._camera_seen: dict[str, tuple[int, int]] = {}  # message -> (receive time, updates since it last changed)

  @property
  def ccnc_lfa_steering(self) -> bool:
    return ccnc_lfa_steering(self.CP, self.CP_SP)

  def _fresh(self, name: str, ts_nanos: int, new_only: bool = False, stale_frames: int = CAMERA_STALE_FRAMES) -> bool:
    """True while a message keeps arriving: its receive time moved within the last stale_frames updates (never received: False). For the
    camera's 0x161 / 0x12A the panda lets the lane-keeping window expire after 0.5 s, so ours must be over strictly before. new_only: True only
    in the update where the message arrived (an event, for a signal whose hold LkaWindow counts itself: a cached value must not restart that hold)."""
    last_ts, age = self._camera_seen.get(name, (0, stale_frames + 1))
    age = 0 if ts_nanos != last_ts else min(age + 1, stale_frames + 1)
    self._camera_seen[name] = (ts_nanos, age)
    return ts_nanos != 0 and (age == 0 if new_only else age <= stale_frames)

  def _fresh_msg(self, bus, name: str, ts_sig: str, new_only: bool = False, stale_frames: int = CAMERA_STALE_FRAMES) -> dict | None:
    """bus.vl[name] while the message keeps arriving (_fresh), else None."""
    msg = bus.vl[name]  # first: ts_nanos has no entry until vl registers the message
    return msg if self._fresh(name, bus.ts_nanos[name][ts_sig], new_only, stale_frames) else None

  def update_speed_limiter(self, cp) -> tuple[bool, bool]:
    """The engine's speed limiter (Manual Speed Limit Assist), which a long MAIN starts on the car side (ccnc.py LongMain): (request, on) from
    EMS_01_10ms ENG_SldSwSta / ENG_SldFuncSta not 0; both False while the message is stale or never received."""
    ems = self._fresh_msg(cp, "EMS_01_10ms", "COUNTER")
    return (False, False) if ems is None else (ems["ENG_SldSwSta"] != 0, ems["ENG_SldFuncSta"] != 0)

  def update_speed_limit(self, cp, cp_cam) -> float:
    speed_limit = 0

    if self.CP.flags & HyundaiFlags.CANFD:
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        bus = cp if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else cp_cam
        speed_limit = bus.vl["FR_CMR_02_100ms"]["ISLW_SpdCluMainDis"]
    else:
      nav, cam = 0, 0
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        nav = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]
      if self.CP_SP.flags & HyundaiFlagsSP.HAS_LKAS12:
        cam = cp_cam.vl["LKAS12"]["CF_Lkas_TsrSpeed_Display_Clu"]

      speed_limit = cam if cam not in (0, 255) else nav

    if speed_limit in (0, 255):
      speed_limit = 0

    return speed_limit

  def update_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser], speed_conv: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS13"]["aBasis"]

    if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      cruise_msg = "LABEL11" if self.CP.flags & HyundaiFlags.EV else \
                   "E_CRUISE_CONTROL" if self.CP.flags & HyundaiFlags.HYBRID else \
                   "EMS16"
      cruise_available_sig = "CC_React" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_M"
      cruise_enabled_sig = "CC_ACT" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_S"
      cruise_speed_msg = "E_EMS11" if self.CP.flags & HyundaiFlags.EV else \
                         "ELECT_GEAR" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "EMS_H12" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "LVR12"
      cruise_speed_sig = "Cruise_Limit_Target" if self.CP.flags & HyundaiFlags.EV else \
                         "SLC_SET_SPEED" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "SLD_VS" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "CF_Lvr_CruiseSet"
      ret.cruiseState.available = cp.vl[cruise_msg][cruise_available_sig] != 0
      ret.cruiseState.enabled = cp.vl[cruise_msg][cruise_enabled_sig] != 0
      ret.cruiseState.speed = cp.vl[cruise_speed_msg][cruise_speed_sig] * speed_conv
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False

      if not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_NO_FCA:
        cp_cruise = cp if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_RADAR_FCA else cp_cam

        aeb_src = "FCA11"
        aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
        aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src]["FCA_CmdAct"] != 0
        ret.stockFcw = aeb_warning and not aeb_braking
        ret.stockAeb = aeb_warning and aeb_braking

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_conv

  def update_canfd_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser],
                       speed_factor: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS"]["aBasis"]

    if self.ccnc_lfa_steering:
      self.msg_161 = copy.copy(cp_cam.vl["CCNC_0x161"])
      self.msg_162 = copy.copy(cp_cam.vl["CCNC_0x162"])
      msg_1b5 = self._fresh_msg(cp_cam, "FR_CMR_03_50ms", "FR_CMR_AlvCnt3Val")
      self.msg_1b5 = copy.copy(msg_1b5) if msg_1b5 is not None else {}  # stale or never sent: the dash keeps the camera's positions
      # never copy before the real MDPS has arrived: the copy is re-sent to the camera, which must not get default values
      if cp.ts_nanos["MDPS"]["COUNTER"]:
        self.mdps = copy.copy(cp.vl["MDPS"])
      self.cruise_info = copy.copy(cp_cam.vl["SCC_CONTROL"])
      # reading a message adds it to the parser, and one the car doesn't send is never valid
      if not self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        self.cruise_buttons_msg = copy.copy(cp.vl["CRUISE_BUTTONS"])
      self.speed_limiter_request, self.speed_limiter_on = self.update_speed_limiter(cp)
      if self.CP_SP.flags & HyundaiFlagsSP.CANFD_LFA_ALT_STEER:
        self.lfa_alt = copy.copy(cp_cam.vl["LFA_ALT"])
        if self.CP_SP.safetyParam & HyundaiSafetyFlagsSP.CAMERA_HANDBACK:
          # the camera's lane-keeping signals, also while the panda blocks its 0xCB: LFA_ICON (0x161) and LKA_SysIndReq (0x12A, 3 = lane departure).
          # The parser keeps the last value of a message that stopped: a signal is only passed on while its message is fresh (see _fresh)
          lka = self._fresh_msg(cp_cam, "LFA", "COUNTER", new_only=True)
          self.cam_lka_ind = lka["LKA_SysIndReq"] if lka is not None else None
          self.cam_lfa_icon = self.msg_161["LFA_ICON"] if self._fresh("CCNC_0x161", cp_cam.ts_nanos["CCNC_0x161"]["COUNTER"]) else None

    if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_factor

    # GV70 CCNC: a long MAIN is its own bit, held until the release; a short MAIN is a ~0.11 s ADAPTIVE_CRUISE_MAIN_BTN pulse
    ret_sp.mainCruiseLong = bool(self.cruise_buttons_msg.get("NORMAL_CRUISE_MAIN_BTN", 0))
