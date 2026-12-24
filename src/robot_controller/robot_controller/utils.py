import math

def quaternion_to_yaw(q):
    x = q.x
    y = q.y
    z = q.z
    w = q.w

    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return yaw

def normalize_angle(angle):
    while angle > math.pi:
        angle-=2*math.pi
    while angle < -math.pi:
        angle+=2*math.pi
    return angle