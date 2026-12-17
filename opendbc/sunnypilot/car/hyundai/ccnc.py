"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import numpy as np
from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.hyundai.carstate import MAIN_PAIR_FRAMES
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, Buttons
from opendbc.sunnypilot.car.hyundai.carstate_ext import ccnc_lfa_steering
from opendbc.sunnypilot.car.hyundai.lfa_alt import mdps_aci_lv2_for_camera
from opendbc.sunnypilot.car.hyundai.mads import MadsDataSP
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP

cruise_buttons_checksum = mk_crc8_fun(CRC8J1850, init_crc=0x97, xor_out=0x97)  # mk_crc8_fun xors init with xor_out: register starts at 0

CANCEL_BUTTON_DELAY_FRAMES = 10  # 100 ms
MAIN_PRESS_FRAMES = 12  # 120 ms: the short MAIN pulse (not carstate's MAIN_PAIR_FRAMES engage window)
LONG_MAIN_LIMITER_WAIT_FRAMES = 15  # 150 ms: the engine's limiter shows 50 ms after a long MAIN; none by then: no limiter comes
LONG_MAIN_TIMEOUT_FRAMES = MAIN_PAIR_FRAMES - 15  # 350 ms: the camera's main must still rise inside the main-press engage window (carstate, panda)
LONG_MAIN_SHOW_FRAMES = 20  # after the camera's short MAIN starts, the car is shown main on until the camera's own main rises, at most this long
LONG_MAIN_LIMITER_OFF_FRAMES = 2  # 20 ms: a short MAIN 6 ms after the limiter's first off frame was dropped, 10-19 ms after worked
LONG_MAIN_RETRY_FRAMES = 18  # camera's main still off this long after the short MAIN (it answered in 14-43 ms over 35 presses): one more
LONG_MAIN_RETRY_LAST_FRAME = MAIN_PAIR_FRAMES - 10  # no retry starting later: the camera's main must still rise inside the main-press engage window
OVERRIDE_BLINK_FRAMES = 100
OVERRIDE_BLINK_ON_FRAMES = 60
STOP_DISTANCE_BP = [0.0, 5.0]  # m/s
STOP_DISTANCE_V = [3.5, 6.0]  # m
T_FOLLOW = {1: 1.25, 2: 1.45, 3: 1.75}  # s
TARGET_DISTANCE_MAX = 204.6  # m
LEAD_FILTER_RC = 0.5  # s


def create_ccnc_mdps(packer, CAN, mdps, lfa_alt=None):
  values = {k: v for k, v in mdps.items() if k != "COUNTER"}

  values.update({
    "MDPS_LkaToiActvSta": 0,
    "MDPS_LkaToiUnblSta": 1,
  })

  if lfa_alt is not None:
    values.update(mdps_aci_lv2_for_camera(mdps, lfa_alt))

  return packer.make_can_msg("MDPS", CAN.CAM, values)


def create_ccnc_0x161(packer, CAN, frame, msg_161, enabled, lat_active, paused, long_enabled, main_cruise_enabled, gas_override,
                      hud_control, set_speed, v_ego, lead_visible, show_distance_bars):
  values = {k: v for k, v in msg_161.items() if k != "COUNTER"}

  values.update({
    "LKA_ICON": 4 if lat_active else 3,
    "LFA_ICON": 2 if lat_active else 1 if paused else 0,
    "LANELINE_LEFT": 6 if lat_active else 0,
    "LANELINE_RIGHT": 6 if lat_active else 0,
    "CENTERLINE": 1 if lat_active else 0,
    "LCA_LEFT_ICON": 2 if lat_active else 0,
    "LCA_RIGHT_ICON": 2 if lat_active else 0,
    "DAW_ICON": 0,
  })

  # suppress consider taking a break and its chime, which outlasts the alert by ~30 s with ALERTS_2 0
  if values["ALERTS_2"] in (0, 5):
    values.update({
      "ALERTS_2": 0,
      "SOUNDS_2": 0,
    })

  if long_enabled:
    override_blink = gas_override and frame % OVERRIDE_BLINK_FRAMES < OVERRIDE_BLINK_ON_FRAMES
    long_active = enabled and not gas_override
    hud_state = 2 if long_active else (3 if override_blink else 0) if enabled else 1 if main_cruise_enabled else 0
    spacing_state = 1 if long_active or (enabled and override_blink) else 0

    t_follow = T_FOLLOW.get(hud_control.leadDistanceBars, 1.45)
    stop_distance = float(np.interp(v_ego, STOP_DISTANCE_BP, STOP_DISTANCE_V))
    target_distance = min(TARGET_DISTANCE_MAX, max(0.0, t_follow * v_ego + stop_distance))

    if enabled and show_distance_bars and not values["ALERTS_3"]:
      values["ALERTS_3"] = 6 + hud_control.leadDistanceBars

    values.update({
      "SETSPEED": hud_state,
      "SETSPEED_HUD": hud_state,
      "SETSPEED_SPEED": set_speed if main_cruise_enabled else 255,
      "DISTANCE": hud_control.leadDistanceBars if enabled else 4 if main_cruise_enabled else 0,
      "DISTANCE_SPACING": spacing_state,
      "DISTANCE_LEAD": (2 if long_active else 1 if main_cruise_enabled else 0) if lead_visible else 0,
      "DISTANCE_CAR": 2 if enabled else 1 if main_cruise_enabled else 0,
      "HDA_ICON": hud_state,
      "SLA_ICON": 0,
      "NAV_ICON": 0,
      "TARGET": spacing_state,
      "TARGET_DISTANCE": target_distance if enabled else TARGET_DISTANCE_MAX,
    })

  return packer.make_can_msg("CCNC_0x161", CAN.ECAN, values)


def create_ccnc_0x162(packer, CAN, msg_162, enabled, long_enabled, main_cruise_enabled, gas_override, lead_visible, lead_distance):
  values = {k: v for k, v in msg_162.items() if k != "COUNTER"}

  if long_enabled:
    values.update({
      "LEAD": (2 if enabled and not gas_override else 1 if main_cruise_enabled else 0) if lead_visible else 0,
      "LEAD_DISTANCE": min(TARGET_DISTANCE_MAX, max(0.0, lead_distance)) if lead_visible else TARGET_DISTANCE_MAX,
      "LEAD_LATERAL": 0,
    })

  return packer.make_can_msg("CCNC_0x162", CAN.ECAN, values)


def create_ccnc_buttons(packer, CAN, cruise_buttons_msg, main_btn, counter):
  """CRUISE_BUTTONS to the camera with ADAPTIVE_CRUISE_MAIN_BTN = main_btn. The car's long MAIN (NORMAL_CRUISE_MAIN_BTN) never reaches the camera."""
  values = cruise_buttons_msg.copy()

  values.update({
    "COUNTER": counter,
    "ADAPTIVE_CRUISE_MAIN_BTN": 1 if main_btn else 0,
    "NORMAL_CRUISE_MAIN_BTN": 0,
  })

  dat = packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)[1]
  values["_CHECKSUM"] = cruise_buttons_checksum(dat[1:])

  return packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)


def create_ccnc_alt_buttons(packer, CAN, cruise_buttons_msg, cnt, btn):
  values = cruise_buttons_msg.copy()

  values.update({
    "COUNTER": cnt,
    "CRUISE_BUTTONS": btn,
  })

  return packer.make_can_msg("CRUISE_BUTTONS_ALT", CAN.ECAN, values)


class LongMain:
  """The car's long MAIN (NORMAL_CRUISE_MAIN_BTN), which openpilot reads itself (speed-limit follow) and the camera never gets. The engine ECU on
  the car side gets it and starts its speed limiter (Manual Speed Limit Assist: EMS_01_10ms ENG_SldSwSta 2 at 30 ms, ENG_SldFuncSta 1 at 50 ms).
  The camera turns its cruise main off while the limiter is on, and the engine turns the limiter off once the car sees cruise main on (the
  camera's main rose 40 ms into the press, the limiter came on 10 ms later, the camera's main fell 10-30 ms after that, and the limiter went
  off 10-20 ms after openpilot's SCC_CONTROL showed main on; with main off on the car side it stays on).
  - From cruise main off: the camera gets nothing while the limiter comes. Once it is on, the car is shown cruise main on (show_main:
    openpilot's SCC_CONTROL and dash) until the engine has turned it off; then the camera gets a short MAIN and its main rises as for a short
    press. No limiter within LONG_MAIN_LIMITER_WAIT_FRAMES: the short MAIN goes out then. Still on at LONG_MAIN_TIMEOUT_FRAMES: the short MAIN
    goes out anyway (the pre-fix behaviour), so the camera's main comes on and the engine is not left with its limiter on.
    The short MAIN waits LONG_MAIN_LIMITER_OFF_FRAMES after the limiter's first off frame: a press edge the camera gets while it still has the
    limiter on is dropped, holding the button afterwards does not help (seen 6 ms after, and 0-5 ms before).
    Camera's main not on LONG_MAIN_RETRY_FRAMES after the short MAIN started (and never on since): one more short MAIN, at most one, none
    starting after LONG_MAIN_RETRY_LAST_FRAME. The camera's main seen on in the retry's first 10 ms (before the camera could answer the retry
    itself, >= 14 ms) is a late answer to the first short MAIN: the retry stops at once, its frame not yet out if that is an odd frame (CRUISE_BUTTONS
    copies on even frames only), so the camera gets no second press that would turn its main off again.
  - From cruise main on: the camera gets the short MAIN at once and turns its main off, as for a short press (no retry). The engine starts its
    limiter on the long bit all the same (request 30 ms, on 50 ms) and keeps it on while the car sees main off (seen for 4-18 s, until the
    driver's next MAIN, which the camera then drops): while it is on the car is shown cruise main on, as from main off, until the engine has
    turned it off; none seen within LONG_MAIN_LIMITER_WAIT_FRAMES, or still on at LONG_MAIN_TIMEOUT_FRAMES: nothing more."""

  def __init__(self):
    self.frames: int | None = None  # frames since the long MAIN started; None: none in progress
    self.short_main_start: int | None = None  # value of frames when the camera's short MAIN started
    self.retry_start: int | None = None  # value of frames when the one retried short MAIN started
    self.retry_stopped = False  # the camera's main came on in the retry's first 10 ms: the rest of the retry is not sent
    self.limiter_off_frames = -1  # frames since the limiter's first off frame in this press (-1: limiter not seen yet, or on)
    self.camera_main_seen = False  # the camera's main was on at some frame since the short MAIN started
    self.from_off = False
    self.limiter_seen = False  # the limiter's request or on state seen in this press
    self.limiter_on_seen = False
    self.long_main_prev = False
    self.short_main = False  # the camera's CRUISE_BUTTONS copy carries a short MAIN this frame
    self.show_main = False  # openpilot's SCC_CONTROL and dash show cruise main on this frame, also while the camera's main is off

  def update(self, long_main: bool, camera_main: bool, limiter_request: bool, limiter_on: bool) -> None:
    if long_main and not self.long_main_prev:
      self.frames, self.from_off = 0, not camera_main
      self.short_main_start = None if self.from_off else 0
      self.retry_start, self.retry_stopped = None, False
      self.limiter_seen = self.limiter_on_seen = self.camera_main_seen = False
      self.limiter_off_frames = -1
    elif self.frames is not None:
      self.frames += 1
    self.long_main_prev = long_main
    self.short_main = self.show_main = False
    if self.frames is None:
      return

    limiter = limiter_request or limiter_on
    if self.short_main_start is None or not self.from_off:
      self.limiter_seen |= limiter
      self.limiter_on_seen |= limiter_on
    if self.short_main_start is None:
      self.limiter_off_frames = -1 if limiter or not self.limiter_seen else self.limiter_off_frames + 1
      if (self.limiter_off_frames >= LONG_MAIN_LIMITER_OFF_FRAMES or (not self.limiter_seen and self.frames >= LONG_MAIN_LIMITER_WAIT_FRAMES) or
          self.frames >= LONG_MAIN_TIMEOUT_FRAMES):
        self.short_main_start = self.frames
      else:
        self.show_main = self.limiter_on_seen
        return

    since_short_main = self.frames - self.short_main_start
    self.camera_main_seen |= camera_main
    if (self.from_off and self.retry_start is None and since_short_main == LONG_MAIN_RETRY_FRAMES and not self.camera_main_seen and
        self.frames <= LONG_MAIN_RETRY_LAST_FRAME):
      self.retry_start = self.frames
    since_last = self.frames - (self.short_main_start if self.retry_start is None else self.retry_start)
    self.retry_stopped |= self.retry_start is not None and self.camera_main_seen and since_last <= 1
    self.short_main = since_last < MAIN_PRESS_FRAMES and not self.retry_stopped
    clearing = False  # from main on: the limiter may still come, or is up and being cleared
    if self.from_off:
      self.show_main = not camera_main and since_last < LONG_MAIN_SHOW_FRAMES
    else:
      in_time = self.frames < LONG_MAIN_TIMEOUT_FRAMES
      self.show_main = in_time and self.limiter_on_seen and limiter
      clearing = in_time and (limiter or (not self.limiter_seen and self.frames < LONG_MAIN_LIMITER_WAIT_FRAMES))
    if not (self.short_main or self.show_main or clearing):
      self.frames = None


class CcncCarController:
  CP: structs.CarParams
  CAN: CanBus
  packer: CANPacker
  frame: int
  mads: MadsDataSP
  lead_one: structs.LeadData
  lead_distance: float
  lead_visible: bool
  cancel_counter: int

  def __init__(self, CP, CP_SP):
    self.handback = None  # CameraHandback on the GV70 (CAMERA_HANDBACK), set by the car controller
    self.send_lat = True  # openpilot sends the lateral frames (0xCB, MDPS copy) this frame, False while the camera's nudge steers
    self.ccnc_lfa_steering = ccnc_lfa_steering(CP, CP_SP)
    self.lfa_alt_steering = bool(CP_SP.flags & HyundaiFlagsSP.CANFD_LFA_ALT_STEER)
    self.ccnc_lka_alt_buttons = bool(CP_SP.flags & HyundaiFlagsSP.CCNC and CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and
                                     CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS)
    self.lead_distance_filter = FirstOrderFilter(TARGET_DISTANCE_MAX, LEAD_FILTER_RC, 5 * DT_CTRL, initialized=False)
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0
    self.buttons_counter = 0
    self.main_button_engage = bool(CP_SP.safetyParam & HyundaiSafetyFlagsSP.MAIN_BUTTON_ENGAGE)
    self.long_main = LongMain()

  def create_alt_button_msgs(self, CS, CC):
    can_sends = []

    if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
      btn = None
      if CC.cruiseControl.cancel:
        if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
          btn = Buttons.CANCEL
      elif CC.cruiseControl.resume:
        btn = Buttons.RES_ACCEL

      if btn is not None:
        for _ in range(10):
          can_sends.append(create_ccnc_alt_buttons(self.packer, self.CAN, CS.cruise_buttons_msg, CS.buttons_counter + 1, btn))
        self.last_button_frame = self.frame

    return can_sends

  @staticmethod
  def _get_set_speed(v_cruise_cluster, is_metric):
    unit_conv = 1 if is_metric else CV.KPH_TO_MPH
    max_speed = 145 if is_metric else 90
    min_speed = 40 if is_metric else 25
    set_speed = round(v_cruise_cluster * unit_conv)
    return min_speed if set_speed > max_speed else set_speed

  def main_shown(self, CS) -> bool:
    """The cruise main state openpilot shows the car (SCC_CONTROL MainMode_ACC, dash): the camera's, or on during a long MAIN (LongMain)."""
    return bool(CS.main_cruise_enabled or self.long_main.show_main)

  def update_ccnc(self, CS, CC):
    can_sends = []

    if self.ccnc_lka_alt_buttons:
      return self.create_alt_button_msgs(CS, CC)

    if not self.ccnc_lfa_steering:
      return can_sends

    # no MDPS copy until a real MDPS frame has been received; the panda forwards the real one until our first copy
    if CS.mdps and self.send_lat:
      can_sends.append(create_ccnc_mdps(self.packer, self.CAN, CS.mdps, CS.lfa_alt if self.lfa_alt_steering else None))

    if self.CP.openpilotLongitudinalControl:
      if not CC.enabled or CC.hudControl.leadDistanceBars != self.lead_distance_bars_last:
        self.distance_bar_frame = self.frame
      self.lead_distance_bars_last = CC.hudControl.leadDistanceBars

      if self.main_button_engage:
        self.long_main.update(bool(CS.cruise_buttons_msg.get("NORMAL_CRUISE_MAIN_BTN")), CS.main_cruise_enabled, CS.speed_limiter_request,
                              CS.speed_limiter_on)
      if self.frame % 2 == 0 and self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        if self.main_button_engage:
          # the driver's own frame (the physical one is blocked by the panda), with a short MAIN in place of a long one (see LongMain)
          main_btn = bool(CS.cruise_buttons_msg.get("ADAPTIVE_CRUISE_MAIN_BTN")) or self.long_main.short_main
          can_sends.append(create_ccnc_buttons(self.packer, self.CAN, CS.cruise_buttons_msg, main_btn, self.buttons_counter))
        else:
          press_main = CS.cruise_info["MainMode_ACC"] and self.frame % (2 * MAIN_PRESS_FRAMES) < MAIN_PRESS_FRAMES
          can_sends.append(create_ccnc_buttons(self.packer, self.CAN, CS.cruise_buttons_msg, press_main, self.buttons_counter))
        self.buttons_counter = (self.buttons_counter + 1) % 15  # stock counts 0-14

      if self.frame % 5 == 0:
        if not self.lead_visible:
          self.lead_distance_filter.initialized = False
        elif self.lead_one.status:
          self.lead_distance_filter.update(self.lead_distance)

    if self.frame % 5 == 0:
      lat_active = self.mads.lat_active if self.mads.enable_mads else CC.enabled
      paused = self.mads.enable_mads and self.mads.paused
      set_speed = self._get_set_speed(CS.out.vCruiseCluster, CS.is_metric)

      can_sends.append(create_ccnc_0x161(self.packer, self.CAN, self.frame, CS.msg_161, CC.enabled, lat_active, paused,
                                         self.CP.openpilotLongitudinalControl, CS.main_cruise_enabled, CC.cruiseControl.override,
                                         CC.hudControl, set_speed, CS.out.vEgo, self.lead_visible,
                                         self.frame - self.distance_bar_frame < 400))
      can_sends.append(create_ccnc_0x162(self.packer, self.CAN, CS.msg_162, CC.enabled, self.CP.openpilotLongitudinalControl,
                                         CS.main_cruise_enabled, CC.cruiseControl.override, self.lead_visible,
                                         self.lead_distance_filter.x))

    return can_sends
