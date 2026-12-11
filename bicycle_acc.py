"""Optimal trajectory generation for an accelerating bicycle model."""

from rockit import *
from casadi import *

import numpy as np


nx = 5
nu = 2
Nhor = 20

# Regularisation used inside the geometric-curvature expression k = w / sqrt(v^2 + eps^2)
# to keep it finite (and differentiable) when v ~ 0.
CURVATURE_EPS = 1e-3


# init free time OCP
T0 = 0.0
ocp = Ocp(T=FreeTime(T0))

x = ocp.state()     # x position rear axle [m]
y = ocp.state()     # y position rear axle [m]
theta = ocp.state() # heading angle [rad]
v = ocp.state()     # linear velocity [m/s]
delta = ocp.state() # steering angle [rad]

v_dot = ocp.control()     # linear acceleration [m/s^2]
delta_dot = ocp.control() # steering rate [rad/s]

X_0 = ocp.parameter(nx)             # initial state vector [x, y, theta, v, delta]
final_x = ocp.parameter()           # final x position [m]
final_y = ocp.parameter()           # final y position [m]
final_angle = ocp.parameter()       # final heading angle [rad]
upper_speed = ocp.parameter()       # upper speed limit [m/s]
lower_speed = ocp.parameter()       # lower speed limit [m/s]
max_steer_speed = ocp.parameter()   # maximum steering rate [rad/s]  
max_linear_acc = ocp.parameter()    # maximum linear acceleration [m/s^2]
max_steering_angle = ocp.parameter()# maximum steering angle [rad]
kappa_start_min = ocp.parameter()   # minimum initial curvature [rad/m]
kappa_start_max = ocp.parameter()   # maximum initial curvature [rad/m]
kappa_end_min = ocp.parameter()     # minimum final curvature [rad/m]
kappa_end_max = ocp.parameter()     # maximum final curvature [rad/m]
L = ocp.parameter()                 # wheelbase of the bicycle [m]

# Regularised geometric curvature [rad/m].
k = (v/L)*tan(delta) / sqrt(v**2 + CURVATURE_EPS**2)
# Spatial curvature derivative: [rad/m^2].
curvature_denominator = v**2 + CURVATURE_EPS**2
k_dot = (
    CURVATURE_EPS**2 * v_dot * tan(delta) / (L * v * curvature_denominator**1.5)
    + delta_dot / (L * sqrt(curvature_denominator) * cos(delta)**2)
)

ocp.set_der(x, (v*cos(theta)))
ocp.set_der(y, (v*sin(theta)))
ocp.set_der(theta, (v/L)*tan(delta))
ocp.set_der(v, v_dot)
ocp.set_der(delta, delta_dot)


# Box constraints on the states and controls
ocp.subject_to( (-max_linear_acc <= v_dot) <= max_linear_acc )
ocp.subject_to( (lower_speed <= v) <= upper_speed )
ocp.subject_to( (-max_steering_angle <= delta) <= max_steering_angle )
ocp.subject_to( (-max_steer_speed <= delta_dot) <= max_steer_speed )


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
ocp.add_objective(ocp.integral(delta_dot**2)*1.0)
# ocp.add_objective(ocp.integral(k_dot**2)*10.0)

# Pick a solution method
options = {"ipopt": {"print_level": 0}}
options["expand"] = True
options["print_time"] = False
ocp.solver('ipopt',options)

# Make it concrete for this ocp
ocp.method(MultipleShooting(N=Nhor,M=1,intg='rk'))



def return_poses(_xf, _yf, _thetaf, _x0, _max_vel, _min_vel, _max_lin_acc, _wheelbase, _max_steer_ang, _max_steer_speed,
                 _kappa_start=None, _kappa_end=None):
    """Solve the bicycle trajectory optimization and return the resulting poses.

    Parameters
    ----------
    _xf : float
        Terminal x position in meters.
    _yf : float
        Terminal y position in meters.
    _thetaf : float
        Terminal heading angle in radians.
    _x0 : array-like
        Initial state ``[x, y, theta, v, delta]``.
    _max_vel : float
        Upper longitudinal speed limit in meters per second.
    _min_vel : float
        Lower longitudinal speed limit in meters per second.
    _max_lin_acc : float
        Maximum longitudinal acceleration in meters per second squared.
    _wheelbase : float
        Bicycle wheelbase in meters.
    _max_steer_ang : float
        Maximum steering angle in radians.
    _max_steer_speed : float
        Maximum steering rate in radians per second.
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
    ocp.set_value(max_steer_speed, _max_steer_speed)
    ocp.set_value(max_linear_acc, _max_lin_acc)
    ocp.set_value(L, _wheelbase)
    ocp.set_value(max_steering_angle, _max_steer_ang)
    
    # Set initial/final curvatures if provided, otherwise leave free
    max_curvature = abs(np.tan(_max_steer_ang) / _wheelbase) + 1.0
    ocp.set_value(kappa_start_min, -max_curvature if _kappa_start is None else _kappa_start)
    ocp.set_value(kappa_start_max, max_curvature if _kappa_start is None else _kappa_start)
    ocp.set_value(kappa_end_min, -max_curvature if _kappa_end is None else _kappa_end)
    ocp.set_value(kappa_end_max, max_curvature if _kappa_end is None else _kappa_end)
        
    # Solve the optimal control problem and extract the solution
    sol = ocp.solve()
    tsol, xsol = sol.sample(x, grid='control')
    _, ysol = sol.sample(y, grid='control')
    _, thetasol = sol.sample(theta, grid='control')
    _, vsol = sol.sample(v, grid='control')
    _, delta_sol = sol.sample(delta, grid='control')
    _, delta_dot_sol = sol.sample(delta_dot, grid='control')
    _, ksol = sol.sample(k, grid='control')
    _, k_dot_sol = sol.sample(k_dot, grid='control')

    # Poses along the curve
    ds = np.hypot(np.diff(xsol), np.diff(ysol))
    curve_pos = np.cumsum(ds)   # Cumulative distance along the curve
    curve_pos = np.insert(curve_pos, 0, 0.0)  # Add starting position
    total_d = curve_pos[-1]
    
    return xsol, ysol, thetasol, ksol, total_d