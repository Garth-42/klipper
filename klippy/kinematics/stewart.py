# Code for handling the kinematics of Stewart platform (hexapod) robots
#
# Copyright (C) 2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, logging
import stepper, mathutil

class StewartKinematics:
    def __init__(self, toolhead, config):
        # Setup steppers for each leg (requires exactly 6)
        self.steppers = []
        self.base_anchors = []
        self.platform_joints = []
        self.effective_anchors = []
        leg_names = [chr(ord('a') + i) for i in range(6)]
        for name in leg_names:
            section = 'stepper_' + name
            stepper_config = config.getsection(section)
            s = stepper.PrinterStepper(stepper_config)
            self.steppers.append(s)
            # Base plate anchor point
            base = tuple([stepper_config.getfloat('base_' + n) for n in 'xyz'])
            self.base_anchors.append(base)
            # Platform joint offset from platform center
            plat = tuple([stepper_config.getfloat('platform_' + n)
                          for n in 'xyz'])
            self.platform_joints.append(plat)
            # Effective anchor = base - platform_joint
            eff = (base[0] - plat[0], base[1] - plat[1], base[2] - plat[2])
            self.effective_anchors.append(eff)
            s.setup_itersolve('stewart_stepper_alloc', *eff)
            s.set_trapq(toolhead.get_trapq())
        # Read velocity limits
        self.max_velocity, self.max_accel = toolhead.get_max_velocity()
        self.max_z_velocity = config.getfloat(
            'max_z_velocity', self.max_velocity,
            above=0., maxval=self.max_velocity)
        self.max_z_accel = config.getfloat('max_z_accel', self.max_accel,
                                           above=0., maxval=self.max_accel)
        # Compute leg length limits from geometry
        self.min_leg_length = config.getfloat('min_leg_length', above=0.)
        self.max_leg_length = config.getfloat('max_leg_length',
                                              above=self.min_leg_length)
        # Setup boundary checks
        self.need_home = True
        max_xy = config.getfloat('max_xy', above=0.)
        min_z = config.getfloat('minimum_z_position', 0.)
        max_z = config.getfloat('maximum_z_position', above=min_z)
        self.axes_min = toolhead.Coord((-max_xy, -max_xy, min_z))
        self.axes_max = toolhead.Coord((max_xy, max_xy, max_z))
        self.home_position = [0., 0.,
                              config.getfloat('home_z_position', max_z / 2.)]
        self.set_position([0., 0., 0.], "")
    def get_steppers(self):
        return list(self.steppers)
    def _leg_length(self, pos, eff_anchor):
        dx = eff_anchor[0] - pos[0]
        dy = eff_anchor[1] - pos[1]
        dz = eff_anchor[2] - pos[2]
        return math.sqrt(dx*dx + dy*dy + dz*dz)
    def calc_position(self, stepper_positions):
        # Use first three legs for trilateration
        spos = [stepper_positions[s.get_name()] for s in self.steppers[:3]]
        pos = mathutil.trilateration(self.effective_anchors[:3],
                                     [sp*sp for sp in spos])
        # Trilateration returns the solution below the anchor plane;
        # Stewart platform is above the base, so negate Z
        pos[2] = -pos[2]
        return pos
    def set_position(self, newpos, homing_axes=""):
        for s in self.steppers:
            s.set_position(newpos)
        if "x" in homing_axes and "y" in homing_axes and "z" in homing_axes:
            self.need_home = False
    def clear_homing_state(self, clear_axes):
        if clear_axes:
            self.need_home = True
    def home(self, homing_state):
        # All axes are homed simultaneously
        homing_state.set_axes([0, 1, 2])
        homing_state.set_homed_position(self.home_position)
        self.need_home = False
    def _check_leg_lengths(self, pos):
        for eff in self.effective_anchors:
            ll = self._leg_length(pos, eff)
            if ll < self.min_leg_length or ll > self.max_leg_length:
                return False
        return True
    def check_move(self, move):
        end_pos = move.end_pos
        if self.need_home:
            raise move.move_error("Must home first")
        # Verify leg lengths are within valid range
        if not self._check_leg_lengths(end_pos):
            raise move.move_error()
        # Limit Z velocity
        if move.axes_d[2]:
            z_ratio = move.move_d / abs(move.axes_d[2])
            move.limit_speed(self.max_z_velocity * z_ratio,
                             self.max_z_accel * z_ratio)
    def get_status(self, eventtime):
        return {
            'homed_axes': '' if self.need_home else 'xyz',
            'axis_minimum': self.axes_min,
            'axis_maximum': self.axes_max,
        }

def load_kinematics(toolhead, config):
    return StewartKinematics(toolhead, config)
