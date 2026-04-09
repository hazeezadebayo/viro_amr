import numpy as np
import cv2
from math import *

def EndPoint(pos, bot_param, sensor_data):
    pts_list = []
    inter = (bot_param[2] - bot_param[1]) / (bot_param[0]-1)
    for i in range(bot_param[0]):
        theta = pos[2] + bot_param[1] + i*inter
        pts_list.append(
            [ pos[0]+sensor_data[i]*np.cos(np.deg2rad(theta)),
              pos[1]+sensor_data[i]*np.sin(np.deg2rad(theta))] )
    return pts_list

def gaussian(x, mu, sig):
    return 1./(sqrt(2.*pi)*sig)*np.exp(-np.power((x - mu)/sig, 2.)/2)

def Bresenham(x0, x1, y0, y1):
    """
    Standard Bresenham's line algorithm including endpoints.
    Args: x0, x1, y0, y1 are integer grid coordinates.
    """
    # Standard Bresenham usually takes (x0, y0, x1, y1)
    # But the project uses (x0, x1, y0, y1) convention
    rec = []
    x, y = x0, y0
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1

    if dx > dy:
        err = dx / 2.0
        while x != x1:
            rec.append((x, y))
            err -= dy
            if err < 0:
                y += sy
                err += dx
            x += sx
    else:
        err = dy / 2.0
        while y != y1:
            rec.append((x, y))
            err -= dx
            if err < 0:
                x += sx
                err += dy
            y += sy
    
    # INCLUDE THE ENDPOINT (The hit point)
    rec.append((x1, y1))
    return rec

def Rotation2Deg(R):
    cos = R[0,0]
    sin = R[1,0]
    theta = np.rad2deg(np.arccos(np.clip(np.abs(cos), -1.0, 1.0)))
    if cos>0 and sin>0: return theta
    elif cos<0 and sin>0: return 180-theta
    elif cos<0 and sin<0: return 180+theta
    elif cos>0 and sin<0: return 360-theta
    elif cos==0 and sin>0: return 90.0
    elif cos==0 and sin<0: return 270.0
    elif cos>0 and sin==0: return 0.0
    elif cos<0 and sin==0: return 180.0
    return 0.0