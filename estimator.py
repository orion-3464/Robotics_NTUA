"""Planar EKF with measured forward speed and yaw rate as inputs."""
import numpy as np


def wrap(angle):
    return (angle+np.pi)%(2*np.pi)-np.pi


def step(x, covariance, speed, rate, dt, yaw=None):
    if dt <= 0 or not np.isfinite([speed,rate,dt]).all():
        raise ValueError('Invalid odometry')
    distance = speed*dt
    dx,dy = distance*np.array([np.cos(x[2]),np.sin(x[2])])
    state = x+np.array([dx,dy,rate*dt])
    f = np.eye(3)
    f[:2,2] = [-dy,dx]
    p = f@covariance@f.T+dt*np.diag([.005,.005,.002])
    if yaw is not None and np.isfinite(yaw):
        variance = .002
        k = p[:,2]/(p[2,2]+variance)
        state += k*wrap(yaw-state[2])
        correction = np.eye(3)-np.outer(k,[0,0,1])
        p = correction@p@correction.T+variance*np.outer(k,k)
    state[2] = wrap(state[2])
    return state,p
