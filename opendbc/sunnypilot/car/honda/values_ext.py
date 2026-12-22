"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class HondaFlagsSP(IntFlag):
  NIDEC_HYBRID = 2**0
  EPS_MODIFIED = 2**1
  HYBRID_ALT_BRAKEHOLD = 2**2
  CLARITY_ANGLE = 2**3  # angle mode on the angle-capable EPS firmware, see clarity_angle/


class HondaSafetyFlagsSP:
  NIDEC_HYBRID = 2**0
  GAS_INTERCEPTOR = 2**1
  CLARITY_BRAKE = 2**2
  CLARITY_ANGLE = 2**3  


class HondaFlagsRP(IntFlag):
  NIDEC_PEDAL_TUNE = 2**0
  NIDEC_PEDAL_DEADZONE = 2**1
