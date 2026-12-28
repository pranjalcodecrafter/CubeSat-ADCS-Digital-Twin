"""Scalar-first Hamilton quaternions q=[q0,q1,q2,q3]. q rotates BODY vectors into the INERTIAL frame."""
import numpy as np

def normalize(q):
    q = np.asarray(q, float); n = np.linalg.norm(q)
    if n < 1e-12: raise ValueError("zero quaternion")
    return q / n

def multiply(a, b):
    aw, ax, ay, az = a; bw, bx, by, bz = b
    return np.array([aw*bw-ax*bx-ay*by-az*bz, aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx, aw*bz+ax*by-ay*bx+az*bw])

def conjugate(q): return np.array([q[0], -q[1], -q[2], -q[3]])
def inverse(q): return conjugate(q) / np.dot(q, q)

def to_matrix(q):
    """Body-to-inertial rotation matrix."""
    w, x, y, z = normalize(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])

def from_matrix(R):
    t = np.trace(R)
    K = np.array([t, R[0, 0], R[1, 1], R[2, 2]])
    i = int(np.argmax(K)); q = np.empty(4)
    q[i] = 0.5*np.sqrt(max(0.0, 1 + 2*K[i] - t))
    d = 4*q[i]
    if i == 0: q[1:] = (R[2,1]-R[1,2])/d, (R[0,2]-R[2,0])/d, (R[1,0]-R[0,1])/d
    elif i == 1: q[0], q[2], q[3] = (R[2,1]-R[1,2])/d, (R[0,1]+R[1,0])/d, (R[0,2]+R[2,0])/d
    elif i == 2: q[0], q[1], q[3] = (R[0,2]-R[2,0])/d, (R[0,1]+R[1,0])/d, (R[1,2]+R[2,1])/d
    else: q[0], q[1], q[2] = (R[1,0]-R[0,1])/d, (R[0,2]+R[2,0])/d, (R[1,2]+R[2,1])/d
    return normalize(q)

def from_euler(roll, pitch, yaw):
    """ZYX sequence (yaw, then pitch, then roll), radians."""
    cr, sr, cp, sp, cy, sy = (f(a/2) for a in (roll, pitch, yaw) for f in (np.cos, np.sin))
    return np.array([cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy])

def to_euler(q):
    w, x, y, z = normalize(q)
    return np.array([np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
                     np.arcsin(np.clip(2*(w*y-z*x), -1, 1)),
                     np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))])

def error(target, q):
    """Rotation from target to current, in body axes, shortest way (q0 >= 0)."""
    e = multiply(conjugate(target), q)
    return -e if e[0] < 0 else e

def angle(a, b):
    e = error(a, b); return 2*np.arctan2(np.linalg.norm(e[1:]), e[0])

def integrate(q, w, dt):
    """Exact update for a body rate w held constant over dt."""
    n = np.linalg.norm(w)
    if n*dt < 1e-12: return normalize(q)
    d = np.r_[np.cos(n*dt/2), np.sin(n*dt/2)*np.asarray(w)/n]
    return normalize(multiply(q, d))
