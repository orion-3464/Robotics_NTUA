"""Three-axis KUKA position model (cm) and independent sonar control replay."""
import numpy as np

L = np.hypot(14,65)
OFFSET = np.arctan2(65,14)


def inverse(point, branch=1):
    x,y,z = point
    r,h = np.hypot(x,y)-20,z-81
    c = (r*r+h*h-60**2-L**2)/(120*L)
    if abs(c)>1+1e-12 or branch not in [-1,1]:
        raise ValueError('Unreachable position or invalid elbow branch')
    phi = branch*np.arccos(np.clip(c,-1,1))
    q2 = np.arctan2(r,h)-np.arctan2(L*np.sin(phi),60+L*np.cos(phi))
    return np.array([np.arctan2(y,x),q2,phi-OFFSET])


def forward(q):
    yaw,a,b = q
    r = 20+60*np.sin(a)+14*np.sin(a+b)+65*np.cos(a+b)
    z = 81+60*np.cos(a)+14*np.cos(a+b)-65*np.sin(a+b)
    return np.array([r*np.cos(yaw),r*np.sin(yaw),z])


def steering(front, left, limit=2.):
    if not np.all(np.isfinite([front,left])) or min(front,left)<=0:
        return 0.
    return min(limit,.7/front+.4/left)
