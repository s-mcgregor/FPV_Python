"""Pure numerical reference port of model.js controller; offline study only."""
from dataclasses import dataclass
import math
from typing import Tuple, Sequence

@dataclass(frozen=True)
class Parameters:
    m: float = 2
    L: float = .1524
    Ixx: float = .0078125
    Iyy: float = .0078125
    Izz: float = .015625
    k: float = .0002
    b: float = .0000002
    g: float = 9.81
    Kx: float = .11
    Ky: float = .11
    Kv: float = .5
    Kp: float = 50
    Kd: float = 5
    Kw: float = 5
    kpz: float = .5
    kdz: float = 1
    tilt: float = .4
    gammaMax: float = 49050
    azDown: float = .3
    azUp: float = .5
    alphaRP: float = 40
    alphaYaw: float = .25
    xRef: float = 100
    yRef: float = 100
    zRef: float = 20

@dataclass(frozen=True)
class Result:
    gamma: Tuple[float, ...]
    speed: Tuple[float, ...]
    saturated: bool
    tiltLimited: bool
    azLimited: bool

def _clip(x, low, high):
    return min(high, max(low, x))

def controller(state: Sequence[float], P: Parameters = Parameters()) -> Result:
    """State: x,y,z,vx,vy,vz,roll,pitch,yaw,p,q,r; SI/radians.
    Returns modeled squared speeds and speeds, not an actuator interface.
    """
    if len(state) != 12 or not all(math.isfinite(v) for v in state):
        raise ValueError("Invalid state")
    if not all(math.isfinite(v) for v in vars(P).values()):
        raise ValueError("Invalid parameter")
    if min(P.m,P.L,P.Ixx,P.Iyy,P.Izz,P.k,P.b,P.g,P.gammaMax) <= 0:
        raise ValueError("Physical parameters must be positive")
    if min(P.Kx,P.Ky,P.Kv,P.Kp,P.Kd,P.Kw,P.kpz,P.kdz,P.tilt,P.azDown,P.azUp,P.alphaRP,P.alphaYaw) < 0:
        raise ValueError("Gains and limits must be nonnegative")
    if P.tilt >= 1.2 or P.azDown >= 1:
        raise ValueError("Invalid limits")

    x,y,z,vx,vy,vz,f,t,yaw,p,q,r = state
    cf,sf,ct,st = math.cos(f),math.sin(f),math.cos(t),math.sin(t)
    tilt = cf*ct
    if tilt <= .05:
        raise ValueError("Outside valid tilt envelope")
    if abs(ct) < .05:
        raise ValueError("Euler chart near singularity")
    raw = (-P.Kv*(P.Ky*(P.yRef-y)-vy), P.Kv*(P.Kx*(P.xRef-x)-vx))
    ref = tuple(_clip(v,-P.tilt,P.tilt) for v in raw)
    d = (q*sf+r*cf)/ct
    e = (ref[0]-f,ref[1]-t,math.atan2(math.sin(-yaw),math.cos(-yaw)))
    rates = (p+st*d,q*cf-r*sf,d)
    a,c,h = (P.Kp*v-P.Kd*w for v,w in zip(e,rates))
    wr = (a-st*h,cf*c+ct*sf*h,-sf*c+ct*cf*h)
    gy = ((P.Iyy-P.Izz)*q*r/P.Ixx,(P.Izz-P.Ixx)*p*r/P.Iyy,(P.Ixx-P.Iyy)*p*q/P.Izz)
    limits = (P.alphaRP,P.alphaRP,P.alphaYaw)
    al = tuple(_clip(P.Kw*(v-w)-g,-lim,lim) for v,w,g,lim in zip(wr,(p,q,r),gy,limits))
    azRaw = P.kpz*(P.zRef-z)-P.kdz*vz
    az = _clip(azRaw,-P.azDown*P.g,P.azUp*P.g)
    common = P.m*(P.g+az)/(4*P.k*tilt)
    dx,dy,dz = P.Ixx*al[0]/(2*P.L*P.k),P.Iyy*al[1]/(2*P.L*P.k),P.Izz*al[2]/(4*P.b)
    u = (common+dx+dz,common+dy-dz,common-dx+dz,common-dy-dz)
    if not all(math.isfinite(v) for v in u):
        raise ValueError("Nonfinite modeled output")
    gamma = tuple(_clip(v,0,P.gammaMax) for v in u)
    return Result(gamma,tuple(math.sqrt(v) for v in gamma),u!=gamma,raw!=ref,az!=azRaw)
