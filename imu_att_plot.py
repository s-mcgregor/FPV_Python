# imu_att_plot_custom_axes.py
# Quaternion complementary filter + Thonny plot (Roll_Y, Pitch_X)
# Magnetometer Wiring: Blue=SDA->GP2, Yellow=SCL->GP3, Red=3V3, Black=GND
from machine import Pin, I2C
import utime, math, ujson
from mpu6050 import init_mpu6050, get_mpu6050_data
from micropython_mmc5983 import mmc5983 as MM  # access MMC5983 class + constants

 # -------------  Magnetometer Helper Functions  -------------
def apply_axis(x, y):
    if flip_x: x = -x
    if flip_y: y = -y
    if swap_xy: x, y = y, x
    return x, y

def load_cal():
    try:
        with open(CAL_FILE, "r") as f:
            d = ujson.loads(f.read())
            return d["ox"], d["oy"], d["sx"], d["sy"]
    except:
        return 0.0, 0.0, 1.0, 1.0

def save_cal(ox, oy, sx, sy):
    with open(CAL_FILE, "w") as f:
        f.write(ujson.dumps({"ox": ox, "oy": oy, "sx": sx, "sy": sy}))
    print("Saved cal  ox={:.2f} oy={:.2f}  sx={:.3f} sy={:.3f}".format(ox, oy, sx, sy))

def ensure_ready(sensor):
    # Be explicit about mode and give the device a moment to start outputting
    sensor.operation_mode = MM.CONTINUOUS
    utime.sleep_ms(20)

def read_mag_safe(sensor, retries=5, delay_ms=10):
    """Read (x,y,z) µT with simple retry to avoid transient I2C EIO errors."""
    for attempt in range(retries):
        try:
            return sensor.magnetic
        except OSError:
            # Give sensor a moment, re-assert mode once mid-way
            if attempt == 2:
                try:
                    ensure_ready(sensor)
                except:
                    pass
            utime.sleep_ms(delay_ms)
    # Last resort: bubble up the error
    return sensor.magnetic  # will raise if still failing

def calibrate(sensor, seconds=25):
    print("\n=== Calibrate: keep board level, rotate slowly for ~{} s ===".format(seconds))
    ensure_ready(sensor)
    t0 = utime.ticks_ms()
    xmin = ymin =  1e9
    xmax = ymax = -1e9

    # Warm-up reads so first real read isn't EIO
    for _ in range(5):
        try:
            _ = read_mag_safe(sensor)
        except:
            pass
        utime.sleep_ms(10)

    while utime.ticks_diff(utime.ticks_ms(), t0) < seconds * 1000:
        x, y, z = read_mag_safe(sensor)   # µT
        x, y = apply_axis(x, y)
        if x < xmin: xmin = x
        if x > xmax: xmax = x
        if y < ymin: ymin = y
        if y > ymax: ymax = y
        utime.sleep_ms(50)

    # Hard-iron offsets and simple soft-iron per-axis scale
    ox = 0.5 * (xmax + xmin)
    oy = 0.5 * (ymax + ymin)
    spanx = 0.5 * (xmax - xmin)
    spany = 0.5 * (ymax - ymin)
    base = max(spanx, spany) or 1.0
    sx = base / spanx if spanx else 1.0
    sy = base / spany if spany else 1.0

    save_cal(ox, oy, sx, sy)
    print("=== Calibration complete ===\n")

def heading_deg(x, y, decl=0.0, prev=None, alpha=0.2):
    # h = math.degrees(math.atan2(y, x)) + decl
    # h = (h + 360.0) % 360.0
    h = (90.0 - math.degrees(math.atan2(y, x))) % 360.0
    if prev is None:
        return h
    # wrap-aware smoothing (smallest signed diff)
    diff = ((h - prev + 540.0) % 360.0) - 180.0
    return (prev + alpha * diff) % 360.0

 # ------------- Gyrocompassing Helper Functions -------------
def gyro_body_to_world(gx, gy, gz, q):
    # q is body->world. Rotate a pure-vector quaternion [0, g_b] by q.
    # Equivalent to v_w = R_wb * v_b.
    qw, qx, qy, qz = q
    # R_wb from quaternion (world axes: x=East, y=North, z=Up assumed)
    R11 = 1 - 2*(qy*qy + qz*qz)
    R12 = 2*(qx*qy - qz*qw)
    R13 = 2*(qx*qz + qy*qw)
    R21 = 2*(qx*qy + qz*qw)
    R22 = 1 - 2*(qx*qx + qz*qz)
    R23 = 2*(qy*qz - qx*qw)
    R31 = 2*(qx*qz - qy*qw)
    R32 = 2*(qy*qz + qx*qw)
    R33 = 1 - 2*(qx*qx + qy*qy)
    gxw = R11*gx + R12*gy + R13*gz
    gyw = R21*gx + R22*gy + R23*gz
    gzw = R31*gx + R32*gy + R33*gz
    return gxw, gyw, gzw  # (East, North, Up) if your world is ENU/Z-up

# --- optional: stillness gate (tune thresholds) ---
def is_still(gx, gy, gz, ax, ay, az):
    # gx,gy,gz are rad/s AFTER bias removal
    gyro_norm_dps = math.sqrt(gx*gx + gy*gy + gz*gz) * 180.0/math.pi
    # If your accel is in m/s^2, 1 g ≈ 9.81; if in g's, change 9.81 to 1.0
    g_norm = math.sqrt(ax*ax + ay*ay + az*az)
    return (gyro_norm_dps < 1.0) and (abs(g_norm - 9.81) < 1.0)


# --- Exponential averaging with long time-constant (for Earth-rate) ---
class ExpAvg:
    def __init__(self, tau_s):
        self.tau = max(1e-3, tau_s)
        self.x = 0.0
        self.inited = False
    def update(self, x_new, dt):
        a = dt / (self.tau + dt)
        if not self.inited:
            self.x = x_new
            self.inited = True
        else:
            self.x += a * (x_new - self.x)
        return self.x
    
# ------------- Quaternion helpers -------------
def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw*bw - ax*bx - ay*by - az*bz,
            aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw)

def q_norm(q):
    w,x,y,z = q
    n = math.sqrt(w*w + x*x + y*y + z*z)
    if n == 0: return (1.0,0.0,0.0,0.0)
    inv = 1.0/n
    return (w*inv, x*inv, y*inv, z*inv)

def q_conj(q):
    w,x,y,z = q
    return (w, -x, -y, -z)


# ------------- Complementary Filter (Quaternion) -------------
class CFQuat:
    def __init__(self, alpha=0.98):
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.alpha = alpha

    def update(self, gx, gy, gz, ax, ay, az, dt):
        # Gyro integrate (inputs rad/s)
        omg = math.sqrt(gx*gx + gy*gy + gz*gz)
        if omg > 1e-9:
            th = omg * dt
            s = math.sin(th*0.5) / omg
            qd = (math.cos(th*0.5), gx*s, gy*s, gz*s)
        else:
            qd = (1.0, 0.0, 0.0, 0.0)

        q_gyro = q_norm(q_mul(self.q, qd))

        # Accel correction
        an = math.sqrt(ax*ax + ay*ay + az*az)
        if an > 1e-6:
            ax /= an; ay /= an; az /= an
            qa = (0.0, ax, ay, az)

            # Rotate accel to world frame
            qw = q_mul(q_mul(q_gyro, qa), q_conj(q_gyro))
            vx, vy, vz = qw[1], qw[2], qw[3]

            # ### CHANGED FOR YOUR AXES: world up is Z = [0,0,1]
            # n = v × ẑ = (vy*1 - vz*0, vz*0 - vx*1, vx*0 - vy*0) = (vy, -vx, 0)
            nx, ny, nz = vy, -vx, 0.0
            nm = math.sqrt(nx*nx + ny*ny + nz*nz)

            if nm > 1e-9:
                nx /= nm; ny /= nm; nz /= nm
                # angle between v and up: φ = acos(v·ẑ) = acos(vz)
                vz_c = max(-1.0, min(1.0, vz))
                phi = math.acos(vz_c)

                corr = 1.0 - self.alpha
                half_phi = 0.5 * corr * phi
                s = math.sin(half_phi)
                q_tc = (math.cos(half_phi), nx*s, ny*s, nz*s)

                self.q = q_norm(q_mul(q_tc, q_gyro))
            else:
                self.q = q_gyro
        else:
            self.q = q_gyro

        return self.q

# ------------- Roll_Y & Pitch_X from quaternion -------------
def rp_from_quat(q):
    """
    Compute roll about +Y and pitch about +X given Z-up world.
    Do it via rotated gravity vector (world->body): g_b = R^T * [0,0,1]
    But easier: rotate world-up into body with q_conj on [0,0,1].
    """
    # world up vector as quaternion
    up_w = (0.0, 0.0, 0.0, 1.0)
    g_b = q_mul(q_mul(q_conj(q), up_w), q)  # body components of up
    gx, gy, gz = g_b[1], g_b[2], g_b[3]

    # ### CHANGED FOR YOUR AXES (same formulas as accel-only, replace a->g)
    rollY  = math.atan2(-gx, gz)                       # about Y
    pitchX = math.atan2( gy, math.sqrt(gx*gx + gz*gz)) # about X
    # old : pitchX = math.atan2(-gy, math.sqrt(gx*gx + gz*gz))
    return rollY, pitchX

# Optional simple LPF (disable by default)
def lpf(prev, x, beta):
    return prev + beta*(x - prev)

# -------------------- Main --------------------
# Establish i2c callout for IMU
i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=400000)
init_mpu6050(i2c)

# Generate instance of the Complementary Filter with the Quaternion
filt = CFQuat(alpha=0.5)

# --- Settings ---
LAT_DEG = 41.9
OMEGA_E = 7.292115e-5
tau_avg = 60.0  # seconds; increase to 120–300 s for better stability
avg_N = ExpAvg(tau_avg)
avg_E = ExpAvg(tau_avg)

# Magnetometer Settings
DECLINATION_DEG = -3.0   # Chicago-ish; adjust to your location
SMOOTH_ALPHA    = 0.2    # 0..1; higher=snappier, lower=smoother
CAL_SECONDS     = 25
CAL_FILE        = "mag_cal.json"

# If headings look 90° off or backwards, tweak and recalibrate:
swap_xy = False
flip_x  = False
flip_y  = False

# ---- init sensor on I2C1 (GP2/GP3) ----
i2c_mag = I2C(1, scl=Pin(3), sda=Pin(2), freq=100_000)
mmc = MM.MMC5983(i2c_mag)
ensure_ready(mmc)

# ---- calibration (once) ----
ox, oy, sx, sy = load_cal()
if (ox, oy, sx, sy) == (0.0, 0.0, 1.0, 1.0):
    calibrate(mmc, CAL_SECONDS)
    ox, oy, sx, sy = load_cal()

# Quick Gyro Drift Calibration
SAMPLES = 1000
bx = by = bz = 0.0
for _ in range(SAMPLES):
    d = get_mpu6050_data(i2c)
    bx += d['gyro']['x']
    by += d['gyro']['y']
    bz += d['gyro']['z']
    utime.sleep_ms(2)
bx/=SAMPLES; by/=SAMPLES; bz/=SAMPLES

# Display Calibated Gyro Biasing
print(f"bx: {bx}")
print(f"by: {by}")
print(f"bz: {bz}")
utime.sleep(5)

use_accel_lpf = False
beta_acc = 0.2
ax_f = ay_f = az_f = 0.0

prev_ms = utime.ticks_ms()
print("# RollY_deg  PitchX_deg")  # header for Thonny
prev = None

while True:
    d = get_mpu6050_data(i2c)
    now = utime.ticks_ms()
    dt = utime.ticks_diff(now, prev_ms) / 1000.0
    if dt <= 0: dt = 0.001
    prev_ms = now

    # Gyro: deg/s -> rad/s, minus bias
    gx = (d['gyro']['x'] - bx) * math.pi/180.0
    gy = (d['gyro']['y'] - by) * math.pi/180.0
    gz = (d['gyro']['z'] - bz) * math.pi/180.0

    # Accel
    ax = d['accel']['x']; ay = d['accel']['y']; az = d['accel']['z']
    if use_accel_lpf:
        ax_f = lpf(ax_f, ax, beta_acc)
        ay_f = lpf(ay_f, ay, beta_acc)
        az_f = lpf(az_f, az, beta_acc)
        ax, ay, az = ax_f, ay_f, az_f

    q = filt.update(gx, gy, gz, ax, ay, az, dt)

    rollY, pitchX = rp_from_quat(q)
    
    ## Gyro-Compassing Code
    # Rotate gyro to WORLD (ENU/Z-up): (E,N,U)
    gE, gN, gU = gyro_body_to_world(gx, gy, gz, q)

    # Only average when still
    if is_still(gx, gy, gz, ax, ay, az):
        gN_s = avg_N.update(gN, dt)
        gE_s = avg_E.update(gE, dt)
    else:
        # small leakage update (very long tau so motion doesn't dominate)
        gN_s = avg_N.update(gN, dt*0.05)  # effectively tau = tau_avg/20
        gE_s = avg_E.update(gE, dt*0.05)

    # Gyrocompassing code
    # Heading (true): ψ = atan2(E, N) for ENU
    # psi = math.atan2(gE_s, gN_s)
    
    # Magnetometer Code:
    magx, magy, magz = read_mag_safe(mmc)  # µT
    x, y = apply_axis(magx, magy)
    # hard-iron + soft-iron correction
    x = (x - ox) * sx
    y = (y - oy) * sy
    psi = heading_deg(x, y, DECLINATION_DEG, prev, SMOOTH_ALPHA)
    prev = psi
    

    print("Roll: {:.2f}  Pitch: {:.2f}  Psi: {:.2f}".format(
    rollY * 180 / math.pi,
    pitchX * 180 / math.pi,
    psi * 180 / math.pi ))
    
    utime.sleep_ms(10)
