#!/usr/bin/env python3

"""
2D Controller Class to be used for the CARLA waypoint follower demo.
"""

import cutils
import numpy as np
import os

class Controller2D(object):
    def __init__(self, waypoints):
        self.vars                = cutils.CUtils()
        self._current_x          = 0
        self._current_y          = 0
        self._current_yaw        = 0
        self._current_speed      = 0
        self._desired_speed      = 0
        self._current_frame      = 0
        self._current_timestamp  = 0
        self._start_control_loop = False
        self._set_throttle       = 0
        self._set_brake          = 0
        self._set_steer          = 0
        self._waypoints          = waypoints
        self._conv_rad_to_steer  = 180.0 / 70.0 / np.pi
        self._pi                 = np.pi
        self._2pi                = 2.0 * np.pi

    def update_values(self, x, y, yaw, speed, timestamp, frame):
        self._current_x         = x
        self._current_y         = y
        self._current_yaw       = yaw
        self._current_speed     = speed
        self._current_timestamp = timestamp
        self._current_frame     = frame
        if self._current_frame:
            self._start_control_loop = True

    def update_desired_speed(self):
        min_idx       = 0
        min_dist      = float("inf")
        desired_speed = 0
        for i in range(len(self._waypoints)):
            dist = np.linalg.norm(np.array([
                    self._waypoints[i][0] - self._current_x,
                    self._waypoints[i][1] - self._current_y]))
            if dist < min_dist:
                min_dist = dist
                min_idx = i
        if min_idx < len(self._waypoints)-1:
            desired_speed = self._waypoints[min_idx][2]
        else:
            desired_speed = self._waypoints[-1][2]
        self._desired_speed = desired_speed

    def update_waypoints(self, new_waypoints):
        self._waypoints = new_waypoints

    def get_commands(self):
        return self._set_throttle, self._set_steer, self._set_brake

    def set_throttle(self, input_throttle):
        # Clamp the throttle command to valid bounds
        throttle           = np.fmax(np.fmin(input_throttle, 1.0), 0.0)
        self._set_throttle = throttle

    def set_steer(self, input_steer_in_rad):
        # Map steering angle from radians to [-1, 1]
        input_steer = self._conv_rad_to_steer * input_steer_in_rad

        # Clamp the steering command to valid bounds
        steer           = np.fmax(np.fmin(input_steer, 1.0), -1.0)
        self._set_steer = steer

    def set_brake(self, input_brake):
        # Clamp the brake command to valid bounds
        brake           = np.fmax(np.fmin(input_brake, 1.0), 0.0)
        self._set_brake = brake

    def update_controls(self):
        ######################################################
        # RETRIEVE SIMULATOR FEEDBACK
        ######################################################
        x               = self._current_x
        y               = self._current_y
        yaw             = self._current_yaw
        v               = self._current_speed
        self.update_desired_speed()
        v_desired       = self._desired_speed
        t               = self._current_timestamp
        waypoints       = self._waypoints
        throttle_output = 0
        steer_output    = 0
        brake_output    = 0

        ######################################################
        ######################################################
        # MODULE 7: DECLARE USAGE VARIABLES HERE
        ######################################################
        ######################################################
        """
            Use 'self.vars.create_var(<variable name>, <default value>)'
            to create a persistent variable (not destroyed at each iteration).
            This means that the value can be stored for use in the next
            iteration of the control loop.

            Example: Creation of 'v_previous', default value to be 0
            self.vars.create_var('v_previous', 0.0)

            Example: Setting 'v_previous' to be 1.0
            self.vars.v_previous = 1.0

            Example: Accessing the value from 'v_previous' to be used
            throttle_output = 0.5 * self.vars.v_previous
        """
        self.vars.create_var('v_previous', 0.0)

        self.vars.create_var('t_previous', t)
        self.vars.create_var('v_error_previous', 0.0)
        self.vars.create_var('v_error_integral', 0.0)
        self.vars.create_var('log_file', None)

        # Skip the first frame to store previous values properly
        if self._start_control_loop:
            """
                Controller iteration code block.

                Controller Feedback Variables:
                    x               : Current X position (meters)
                    y               : Current Y position (meters)
                    yaw             : Current yaw pose (radians)
                    v               : Current forward speed (meters per second)
                    t               : Current time (seconds)
                    v_desired       : Current desired speed (meters per second)
                                      (Computed as the speed to track at the
                                      closest waypoint to the vehicle.)
                    waypoints       : Current waypoints to track
                                      (Includes speed to track at each x,y
                                      location.)
                                      Format: [[x0, y0, v0],
                                               [x1, y1, v1],
                                               ...
                                               [xn, yn, vn]]
                                      Example:
                                          waypoints[2][1]: 
                                          Returns the 3rd waypoint's y position

                                          waypoints[5]:
                                          Returns [x5, y5, v5] (6th waypoint)
                
                Controller Output Variables:
                    throttle_output : Throttle output (0 to 1)
                    steer_output    : Steer output (-1.22 rad to 1.22 rad)
                    brake_output    : Brake output (0 to 1)
            """

            ######################################################
            ######################################################
            # MODULE 7: IMPLEMENTATION OF LONGITUDINAL CONTROLLER
            ######################################################
            ######################################################
            """
                Implement a longitudinal controller here. Remember that you can
                access the persistent variables declared above here. For
                example, can treat self.vars.v_previous like a "global variable".
            """

            # Discrete longitudinal PID controller (30 Hz, Case 3 parameters)
            kp = 1.50              # s/m
            ki = 0.30              # 1/m
            kd = 0.06              # s^2/m
            integral_limit = 4.0   # m (anti-windup bound: |u_I| <= 1.2)

            v_error = v_desired - v
            dt = t - self.vars.t_previous

            if dt > 1e-4:
                dt_safe = min(dt, 1.0)
                v_error_deriv = (v_error - self.vars.v_error_previous) / dt_safe
                self.vars.v_error_integral = np.clip(
                    self.vars.v_error_integral + v_error * dt_safe,
                    -integral_limit,
                    integral_limit,
                )
            else:
                v_error_deriv = 0.0

            up = kp * v_error
            ui = ki * self.vars.v_error_integral
            ud = kd * v_error_deriv
            u = up + ui + ud

            # Mutually exclusive throttle/brake actuation in [0, 1]
            if u >= 0.0:
                throttle_output = float(np.clip(u, 0.0, 1.0))
                brake_output = 0.0
            else:
                throttle_output = 0.0
                brake_output = float(np.clip(-u, 0.0, 1.0))

            # Relative-path 30 Hz telemetry logger
            if self.vars.log_file is None:
                os.makedirs('controller_output', exist_ok=True)
                self.vars.log_file = open(
                    os.path.join('controller_output', 'pid_log.csv'),
                    'w',
                    buffering=1,
                )
                self.vars.log_file.write('t,v,v_ref,e_v,u_P,u_I,u_D,throttle,brake\n')
            self.vars.log_file.write(
                '%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n'
                % (t, v, v_desired, v_error, up, ui, ud, throttle_output, brake_output)
            )

            ######################################################
            ######################################################
            ######################################################
            ######################################################

            # Fixed auxiliary lateral harness (out of scope for Phase 1; lateral control reserved for Phase 2)
            # Geometric Stanley steering law using CARLA front-axle offset
            L_f = 1.5   # Distance from vehicle center to front axle (m)
            k_e = 1.5   # Crosstrack error gain (1/s)
            k_s = 1.0   # Softening speed constant (m/s)

            x_f = x + L_f * np.cos(yaw)
            y_f = y + L_f * np.sin(yaw)

            wps = np.asarray(waypoints, dtype=float)
            dists = np.hypot(wps[:, 0] - x_f, wps[:, 1] - y_f)
            min_idx = int(np.argmin(dists))

            # Local path tangent around closest waypoint
            idx_start = max(min_idx - 25, 0)
            idx_end = min(min_idx + 25, len(wps) - 1)
            if idx_end > idx_start:
                yaw_path = np.arctan2(
                    wps[idx_end, 1] - wps[idx_start, 1],
                    wps[idx_end, 0] - wps[idx_start, 0],
                )
            else:
                yaw_path = yaw

            # Heading error wrapped to [-pi, pi]
            heading_error = np.arctan2(
                np.sin(yaw_path - yaw),
                np.cos(yaw_path - yaw),
            )

            # Signed crosstrack error in CARLA's (x, y, yaw) frame:
            # positive when waypoint lies in the +yaw (right) direction of the path
            dx_wp = wps[min_idx, 0] - x_f
            dy_wp = wps[min_idx, 1] - y_f
            e_ct = np.cos(yaw_path) * dy_wp - np.sin(yaw_path) * dx_wp

            crosstrack_term = np.arctan(k_e * e_ct / (v + k_s))
            steer_output = float(np.clip(heading_error + crosstrack_term, -1.22, 1.22))

            ######################################################
            # SET CONTROLS OUTPUT
            ######################################################
            self.set_throttle(throttle_output)  # in percent (0 to 1)
            self.set_steer(steer_output)        # in rad (-1.22 to 1.22)
            self.set_brake(brake_output)        # in percent (0 to 1)

        ######################################################
        ######################################################
        # MODULE 7: STORE OLD VALUES HERE (ADD MORE IF NECESSARY)
        ######################################################
        ######################################################

        self.vars.v_previous = v
        self.vars.t_previous = t
        self.vars.v_error_previous = v_desired - v
