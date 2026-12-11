"""Optimal trajectory generation for an accelerating omnidirectional model."""

from rockit import *
from casadi import *

import numpy as np


nx = 6
nu = 3
Nhor = 20

CURVATURE_EPS = 1e-3

# init free time OCP
T0 = 0.0
ocp = Ocp(T=FreeTime(T0))

x = ocp.state()     # x position [m]
y = ocp.state()     # y position [m]
theta = ocp.state() # heading angle [rad]
vx = ocp.state()    # body-frame x velocity [m/s]
vy = ocp.state()    # body-frame y velocity [m/s]
w = ocp.state()     # angular velocity [rad/s]

vx_dot = ocp.control() # body-frame x acceleration [m/s^2]
vy_dot = ocp.control() # body-frame y acceleration [m/s^2]
w_dot = ocp.control()  # angular acceleration [rad/s^2]

X_0 = ocp.parameter(nx)           # initial state vector [x, y, theta, vx, vy, w]
final_x = ocp.parameter()         # final x position [m]
final_y = ocp.parameter()         # final y position [m]
final_angle = ocp.parameter()     # final heading angle [rad]
upper_speed = ocp.parameter()     # upper body-frame velocity bound [m/s]
lower_speed = ocp.parameter()     # lower body-frame velocity bound [m/s]
max_rot_speed = ocp.parameter()   # maximum angular velocity [rad/s]
max_linear_acc = ocp.parameter()  # maximum body-frame acceleration [m/s^2]
max_rot_acc = ocp.parameter()     # maximum angular acceleration [rad/s^2]
kappa_start_min = ocp.parameter() # minimum initial curvature [1/m]
kappa_start_max = ocp.parameter() # maximum initial curvature [1/m]
kappa_end_min = ocp.parameter()   # minimum final curvature [1/m]
kappa_end_max = ocp.parameter()   # maximum final curvature [1/m]

# Regularised geometric curvature of the path [1/m].
speed_squared = vx**2 + vy**2
k = (vx*vy_dot - vy*vx_dot + w*speed_squared) / (speed_squared + CURVATURE_EPS**2)**1.5

ocp.set_der(x, (vx*cos(theta) - vy*sin(theta)))
ocp.set_der(y, (vx*sin(theta) + vy*cos(theta)))
ocp.set_der(theta, w)
ocp.set_der(vx, vx_dot)
ocp.set_der(vy, vy_dot)
ocp.set_der(w, w_dot)

# Box constraints on the states and controls
ocp.subject_to( (-max_linear_acc <= vx_dot) <= max_linear_acc )
ocp.subject_to( (-max_linear_acc <= vy_dot) <= max_linear_acc )
ocp.subject_to( (-max_rot_acc <= w_dot) <= max_rot_acc )
ocp.subject_to( (lower_speed <= vx) <= upper_speed )
ocp.subject_to( (lower_speed <= vy) <= upper_speed )
ocp.subject_to( (-max_rot_speed <= w) <= max_rot_speed )

# Initial condition
ocp.subject_to(ocp.at_t0(x)==X_0[0])
ocp.subject_to(ocp.at_t0(y)==X_0[1])
ocp.subject_to(ocp.at_t0(theta)==X_0[2])
ocp.subject_to((kappa_start_min <= ocp.at_t0(k)) <= kappa_start_max)

# Terminal condition
ocp.subject_to(ocp.at_tf(x)==final_x)
ocp.subject_to(ocp.at_tf(y)==final_y)
ocp.subject_to(ocp.at_tf(theta)==final_angle)
ocp.subject_to((kappa_end_min <= ocp.at_tf(k)) <= kappa_end_max)

ocp.add_objective(ocp.T)

# Pick a solution method
options = {"ipopt": {"print_level": 0}}
options["expand"] = True
options["print_time"] = False
ocp.solver('ipopt',options)

# Make it concrete for this ocp
ocp.method(MultipleShooting(N=Nhor,M=1,intg='rk'))

def return_poses(_xf, _yf, _thetaf, _x0, _max_vel, _min_vel, _max_ang_vel, _max_lin_acc, _max_ang_acc,
                 _kappa_start=None, _kappa_end=None):
    """Solve the omnidirectional trajectory optimization and return poses.

    Parameters
    ----------
    _xf : float
        Terminal x position in meters.
    _yf : float
        Terminal y position in meters.
    _thetaf : float
        Terminal heading angle in radians.
    _x0 : array-like
        Initial state ``[x, y, theta, vx, vy, w]``.
    _max_vel : float
        Upper body-frame velocity limit in meters per second.
    _min_vel : float
        Lower body-frame velocity limit in meters per second.
    _max_ang_vel : float
        Maximum angular velocity in radians per second.
    _max_lin_acc : float
        Maximum body-frame acceleration in meters per second squared.
    _max_ang_acc : float
        Maximum angular acceleration in radians per second squared.
    _kappa_start : float, optional
        Required initial geometric curvature in inverse meters.
    _kappa_end : float, optional
        Required terminal geometric curvature in inverse meters.

    Returns
    -------
    xsol : numpy.ndarray
        Sampled x positions in meters.
    ysol : numpy.ndarray
        Sampled y positions in meters.
    thetasol : numpy.ndarray
        Sampled heading angles in radians.
    ksol : numpy.ndarray
        Sampled geometric curvatures in inverse meters.
    total_d : float
        Total path length in meters.
    """
    ocp.set_value(X_0, _x0)
    ocp.set_value(final_x, _xf)
    ocp.set_value(final_y, _yf)
    ocp.set_value(final_angle, _thetaf)
    ocp.set_value(upper_speed, _max_vel)
    ocp.set_value(lower_speed, _min_vel)
    ocp.set_value(max_rot_speed, _max_ang_vel)
    ocp.set_value(max_linear_acc, _max_lin_acc)
    ocp.set_value(max_rot_acc, _max_ang_acc)

    # Set initial/final curvature if given, otherwise leave curvature free
    max_curvature = abs(_max_ang_vel) / CURVATURE_EPS + np.sqrt(2) * abs(_max_lin_acc) / CURVATURE_EPS**2
    ocp.set_value(kappa_start_min, -max_curvature if _kappa_start is None else _kappa_start)
    ocp.set_value(kappa_start_max, max_curvature if _kappa_start is None else _kappa_start)
    ocp.set_value(kappa_end_min, -max_curvature if _kappa_end is None else _kappa_end)
    ocp.set_value(kappa_end_max, max_curvature if _kappa_end is None else _kappa_end)

    # solve the optimal control problem
    sol = ocp.solve()
    tsol, xsol = sol.sample(x, grid='control')
    _, ysol = sol.sample(y, grid='control')
    _, thetasol = sol.sample(theta, grid='control')
    _, ksol = sol.sample(k, grid='control')
    
    ds = np.hypot(np.diff(xsol), np.diff(ysol))
    total_d = np.sum(ds)

    return xsol, ysol, thetasol, ksol, total_d