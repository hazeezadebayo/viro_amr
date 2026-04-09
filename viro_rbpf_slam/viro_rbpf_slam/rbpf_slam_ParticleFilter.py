import numpy as np
import random
import math
import copy
import threading
import viro_rbpf_slam.rbpf_slam_utils as utils
from viro_rbpf_slam.rbpf_slam_GridMap import *

class Particle:
    def __init__(self, pos, bot_param, gmap):
        self.pos = pos # [x, y, theta_deg]
        self.bot_param = bot_param
        self.gmap = gmap
        self.weight = 1.0

    def Sampling(self, local_delta, sig=[0.005, 0.005, 0.05]):
        """
        Predict particle pose based on LOCAL odometry delta + noise.
        local_delta = [d_fwd, d_side, d_th_deg]
        """
        df, ds, dth = local_delta
        th_rad = np.deg2rad(self.pos[2])
        
        # 1. Prediction (Rotate local delta to map frame)
        self.pos[0] += df * np.cos(th_rad) - ds * np.sin(th_rad)
        self.pos[1] += df * np.sin(th_rad) + ds * np.cos(th_rad)
        self.pos[2] += dth
        self.pos[2] = self.pos[2] % 360

        # 2. Add Noise (only if moving)
        dist = math.sqrt(df**2 + ds**2)
        rot = abs(dth)
        if dist > 0.001 or rot > 0.01:
            self.pos[0] += random.gauss(0, sig[0])
            self.pos[1] += random.gauss(0, sig[1])
            # Increase angular noise if rotating significantly to help scan matching
            rot_noise = sig[2] * (1.0 + rot/10.0) 
            self.pos[2] += random.gauss(0, rot_noise)
            self.pos[2] = self.pos[2] % 360

    def NearestDistance(self, x, y, wsize, th=0.5):
        min_dist_sq = 9999
        gsize = self.gmap.gsize
        xx, yy = int(round(x/gsize)), int(round(y/gsize))
        
        # Search for the nearest cell with probability > th (Occupied)
        for i in range(xx-wsize, xx+wsize):
            for j in range(yy-wsize, yy+wsize):
                if self.gmap.GetGridProb((i,j)) > th:
                    dist_sq = (i-xx)**2 + (j-yy)**2
                    if dist_sq < min_dist_sq:
                        min_dist_sq = dist_sq

        return math.sqrt(float(min_dist_sq)) * gsize

    def LikelihoodField(self, sensor_data):
        p_hit, p_rand = 0.9, 0.1
        sig_hit = 1.0
        q = 0.0 
        
        plist = utils.EndPoint(self.pos, self.bot_param, sensor_data)
        for i in range(0, len(plist), 4): # Subsample further for speed
            d = sensor_data[i]
            # Ignore rays that are too short or hit the max range (likely noise/sky)
            if d > self.bot_param[3] - 0.5 or d < 0.2:
                continue
            
            dist = self.NearestDistance(plist[i][0], plist[i][1], 3, 0.5)
            prob = p_hit * utils.gaussian(0, dist, sig_hit) + p_rand/self.bot_param[3]
            q += math.log(max(prob, 1e-9))
            
        return math.exp(q) if q > -100 else 0.0

    def Mapping(self, sensor_data):
        inter = (self.bot_param[2] - self.bot_param[1]) / (self.bot_param[0]-1)
        for i in range(self.bot_param[0]):
            d = sensor_data[i]
            # Range filter: Only map if distance is reliable
            if d < 0.1: continue
            
            theta = self.pos[2] + self.bot_param[1] + i*inter
            # If hit max range, only mark as free (no hit point)
            if d > self.bot_param[3] - 0.5:
                # Mark ray as free but don't add the hit point at the end
                # I'll just use a slightly shorter ray for free-space marking
                hit_x = self.pos[0] + (d-0.1) * np.cos(np.deg2rad(theta))
                hit_y = self.pos[1] + (d-0.1) * np.sin(np.deg2rad(theta))
                # Call a modified GridMapLine that only marks free?
                # For now, let's just skip max-range rays to avoid "starbursts" on map
                continue
            
            # Normal hit
            hit_x = self.pos[0] + d * np.cos(np.deg2rad(theta))
            hit_y = self.pos[1] + d * np.sin(np.deg2rad(theta))
            self.gmap.GridMapLine(self.pos[0], hit_x, self.pos[1], hit_y)

class ParticleFilter:
    def __init__(self, pos, bot_param, gmap, size):
        self.size = size
        self.particle_list = [Particle(pos.copy(), bot_param, copy.deepcopy(gmap)) for _ in range(size)]
        self.weights = np.ones(size) / size
    
    def Resampling(self, sensor_data):
        n_eff = 1.0 / np.sum(np.square(self.weights))
        if n_eff > self.size * 0.5:
            # Still update mapping to maintain the current map state
            for p in self.particle_list: p.Mapping(sensor_data)
            return

        re_id = np.random.choice(self.size, self.size, p=list(self.weights))
        new_list = []
        for i in range(self.size):
            new_p = copy.deepcopy(self.particle_list[re_id[i]])
            new_p.Mapping(sensor_data)
            new_list.append(new_p)
        self.particle_list = new_list
        self.weights = np.ones(self.size) / self.size

    def Feed(self, delta_odom, sensor_data):
        field = np.array([p.LikelihoodField(sensor_data) for p in self.particle_list])
        # Apply motion AFTER scoring? NO, predict then score.
        for i, p in enumerate(self.particle_list):
            p.Sampling(delta_odom)
            field[i] = p.LikelihoodField(sensor_data)
        
        if np.sum(field) > 0:
            self.weights = field / np.sum(field)
        else:
            self.weights = np.ones(self.size) / self.size
            
        self.Resampling(sensor_data)

    def get_best_particle(self):
        return self.particle_list[np.argmax(self.weights)]