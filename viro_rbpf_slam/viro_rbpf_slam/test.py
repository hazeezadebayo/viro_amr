import numpy as np
import random
import rbpf_slam_utils as utils
import cv2
import math
from rbpf_slam_GridMap import *
from rbpf_slam_ParticleFilter import *
from rbpf_slam_SingleBotLaser2D import *
import copy

# "Improved Techniques for Grid Mapping With Rao-Blackwellized Particle Filters

def Draw(img_map, scale, bot_pos, sensor_data, bot_param):
    img = img_map.copy()
    img = cv2.resize(img, (round(scale*img.shape[1]), round(scale*img.shape[0])), interpolation=cv2.INTER_LINEAR)
    img = utils.Map2Image(img)
    plist = utils.EndPoint(bot_pos, bot_param, sensor_data)
    for pts in plist:
        cv2.line(
            img, 
            (int(scale*bot_pos[0]), int(scale*bot_pos[1])), 
            (int(scale*pts[0]), int(scale*pts[1])),
            (255,0,0), 1)

    cv2.circle(img,(int(scale*bot_pos[0]), int(scale*bot_pos[1])), int(3*scale), (0,0,255), -1)
    return img

def DrawParticle(img, plist, scale=1.0):
    for p in plist:
        cv2.circle(img,(int(scale*p.pos[0]), int(scale*p.pos[1])), int(2), (0,200,0), -1)
    return img

def SensorMapping(m, bot_pos, bot_param, sensor_data):
    inter = (bot_param[2] - bot_param[1]) / (bot_param[0]-1)
    for i in range(bot_param[0]):
        if sensor_data[i] > bot_param[3]-1 or sensor_data[i] < 1:
            continue
        theta = bot_pos[2] + bot_param[1] + i*inter
        m.GridMapLine(
        int(bot_pos[0]), 
        int(bot_pos[0]+sensor_data[i]*np.cos(np.deg2rad(theta))),
        int(bot_pos[1]),
        int(bot_pos[1]+sensor_data[i]*np.sin(np.deg2rad(theta)))
        )

def AdaptiveGetMap(gmap):
    mimg = gmap.GetMapProb(
        gmap.boundary[0]-20, gmap.boundary[1]+20, 
        gmap.boundary[2]-20, gmap.boundary[3]+20 )
    mimg = (255*mimg).astype(np.uint8)
    mimg = cv2.cvtColor(mimg, cv2.COLOR_GRAY2RGB)
    return mimg



if __name__ == '__main__':
    # Initialize OpenCV Windows
    cv2.namedWindow('view', cv2.WINDOW_AUTOSIZE)
    cv2.namedWindow('map', cv2.WINDOW_AUTOSIZE)

    # Initialize 2D Environment
    # SensorSize, StartAngle, EndAngle, MaxDist, Velocity, Angular
    bot_param = [240, -30.0, 210.0, 150.0, 6.0, 6.0]
    # bot_pos = np.array([150.0, 100.0, 0.0])
    bot_pos = np.array([150.0, 100.0, 0.0])
    env = SingleBotLaser2Dgrid(bot_pos, bot_param, '/home/hazeezadebayo/viro_ws/src/viro_rbpf_slam/config/map_large.png')

    # Initialize GridMap
    # lo_occ, lo_free, lo_max, lo_min
    map_param = [0.4, -0.4, 5.0, -5.0] 
    m = GridMap(map_param, gsize=1.0)
    sensor_data = env.Sensor()
    SensorMapping(m, env.bot_pos, env.bot_param, sensor_data)

    img = Draw(env.img_map, 1, env.bot_pos, sensor_data, env.bot_param)
    mimg = AdaptiveGetMap(m)
    cv2.imshow('view',img)
    cv2.imshow('map',mimg)

    print("- bot bot_pos: ", env.bot_pos)

    # Initialize Particle
    # pf = ParticleFilter(bot_pos.copy(), bot_param, copy.deepcopy(m), 10)
    
    # Scan Matching Test
    # matching_m = GridMap(map_param, gsize=1.0)
    # SensorMapping(matching_m, env.bot_pos, env.bot_param, sensor_data)
    # matching_pos = np.array([150.0, 100.0, 0.0])

    # Main Loop
    while(1):
        # Input Control
        action = -1
        k = cv2.waitKey(1)
        if k==ord('w'):
            action = 1
        if k==ord('s'):
            action = 2
        if k==ord('a'):
            action = 3
        if k==ord('d'): 
            action = 4 
        
        if k==ord('i'):
            action = 5
        if k==ord('j'):
            action = 6
        if k==ord('l'):
            action = 7
        if k==ord('k'):
            action = 8
        
        if action > 0:
            env.BotAction(action)
            sensor_data = env.Sensor()

            print("bot bot_pos: ", env.bot_pos)

            SensorMapping(m, env.bot_pos, env.bot_param, sensor_data)
    
            img = Draw(env.img_map, 1, env.bot_pos, sensor_data, env.bot_param)
            mimg = AdaptiveGetMap(m)
            
            # pf.Feed(action, sensor_data)
            # mid = np.argmax(pf.weights)
            # imgp0 = AdaptiveGetMap(pf.particle_list[mid].gmap)
            
            # img = DrawParticle(img, pf.particle_list)
            cv2.imshow('view',img)
            cv2.imshow('map',mimg)

            # cv2.imshow('particle_map',imgp0)
            # pf.Resampling(sensor_data)

    cv2.destroyAllWindows()




# ----------------------------------
# print("bot bot_pos: ", env.bot_pos)
# print("bot param: ", env.bot_param)
# print("sensor_data: ", sensor_data)
# print("len(sensor_data): ", len(sensor_data))
# ----------------------------------
# bot bot_pos:  [144.18109771 101.24037931  -0.2679806 ]
# bot param:  [240, -30.0, 210.0, 150.0, 6.0, 6.0]
# sensor_data:  [37.21558813185679, 37.589892258425, 36.235341863986875, 36.235341863986875, 35.77708763999664, 35.34119409414458, 36.24913792078372, 35.84689665786984, 35.84689665786984, 35.4682957019364, 35.11409973215888, 34.785054261852174, 34.785054261852174, 34.48187929913333, 34.48187929913333, 34.20526275297414, 33.95585369269929, 33.95585369269929, 33.734255586866, 33.734255586866, 33.54101966249684, 33.37663853655727, 33.37663853655727, 33.24154027718932, 33.24154027718932, 33.13608305156178, 33.06055050963308, 33.06055050963308, 47.042533945356304, 58.008620049092706, 58.0, 58.008620049092706, 58.034472514187634, 58.077534382926416, 58.137767414994535, 58.215118311311535, 58.309518948453004, 58.42088667591412, 58.54912467321779, 58.69412236331676, 58.855755878248644, 59.033888572581766, 59.22837157984339, 59.665735560705194, 59.665735560705194, 60.166435825965294, 60.440052945046304, 60.728905802755904, 61.032778078668514, 61.35144660071187, 61.68468205316454, 62.39390995922599, 62.76941930590086, 63.15853069855251, 63.56099432828282, 63.071388124885914, 64.8459713474939, 65.29931086925804, 65.76473218982953, 66.73080248281148, 67.23094525588644, 67.7421582177598, 67.4166151627327, 67.95586803212802, 70.45565981523414, 71.02816342831905, 72.20110802473879, 72.80109889280519, 27.018512172212592, 27.018512172212592, 26.248809496813376, 26.248809496813376, 26.90724809414742, 79.2464510246358, 67.17886572427373, 62.22539674441618, 53.75872022286245, 53.075418038862395, 51.73973328110612, 44.68780594300866, 41.23105625617661, 37.013511046643494, 39.20459156782532, 38.600518131237564, 38.01315561749642, 35.22782990761707, 34.66987164671943, 35.510561809129406, 34.9857113690718, 34.9857113690718, 36.71511950137164, 35.35533905932738, 34.88552708502482, 29.966648127543394, 29.966648127543394, 29.546573405388315, 29.546573405388315, 29.154759474226502, 27.85677655436824, 26.570660511172846, 26.570660511172846, 26.248809496813376, 26.248809496813376, 25.96150997149434, 25.96150997149434, 25.709920264364882, 25.709920264364882, 25.495097567963924, 25.495097567963924, 24.331050121192877, 24.331050121192877, 24.331050121192877, 33.24154027718932, 33.24154027718932, 34.132096331752024, 34.132096331752024, 34.058772731852805, 36.013886210738214, 36.013886210738214, 44.0, 42.01190307520001, 23.021728866442675, 23.021728866442675, 23.08679276123039, 22.090722034374522, 22.090722034374522, 36.22154055254967, 34.36568055487916, 34.36568055487916, 33.54101966249684, 33.54101966249684, 32.7566787083184, 32.7566787083184, 32.984845004941285, 32.984845004941285, 32.28002478313795, 32.28002478313795, 31.622776601683793, 31.622776601683793, 31.953090617340916, 31.016124838541646, 31.38470965295043, 31.38470965295043, 31.78049716414141, 25.495097567963924, 25.495097567963924, 25.942243542145693, 25.059928172283335, 25.059928172283335, 26.419689627245813, 33.61547262794322, 34.132096331752024, 99.85990186255943, 95.69221493935649, 94.04786015641186, 91.60785992479029, 90.0, 87.6184911990614, 87.45856161634491, 84.50443775329198, 82.21921916437786, 80.72174428244226, 80.65977932030313, 31.827660925679098, 31.11269837220809, 30.4138126514911, 31.144823004794873, 31.144823004794873, 83.6301381082203, 82.3286098510111, 81.05553651663777, 79.81227975693966, 78.60025445251433, 78.00640999302557, 76.84399781375251, 76.27581530209953, 75.16648189186454, 74.62573282722254, 73.57309290766564, 72.56031973468694, 72.069410986909, 76.94153624668537, 78.71467461661771, 81.39410298049853, 87.23531395025755, 87.72684879784524, 147.85127662620977, 147.6279106402309, 146.8945199794737, 145.8389522727039, 144.83784035948617, 143.8923208513922, 144.2497833620557, 140.24621207005913, 140.9432509913121, 141.15594213493105, 140.68759717899798, 110.42191811411355, 107.07940978544848, 97.49358953285082, 96.17692030835673, 97.01546268507923, 95.63472172804185, 95.524865872714, 99.40824915468535, 116.27553482998907, 114.15778554264269, 138.0905500025255, 125.01599897613104, 118.0, 113.01769772916099, 113.07077429645558, 113.1591799192624, 113.28283188550682, 113.44161493913951, 113.63538181394033, 113.86395390991831, 114.12712210513327, 115.41230437002807, 115.7410903698423, 116.10340218959993, 116.49892703368559, 116.92732785794773, 118.6001686339442, 101.39033484509261, 143.68020044529447, 144.2497833620557, 145.15164484083533, 146.10954794263105, 147.12239802287073, 148.7615541731129, 148.92951352905172, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0]
# len(sensor_data):  240
# ----------------------------------
    



# if __name__ == '__main__':
#     # Initialize OpenCV Windows
#     cv2.namedWindow('view', cv2.WINDOW_AUTOSIZE)
#     cv2.namedWindow('map', cv2.WINDOW_AUTOSIZE)

#     # Initialize 2D Environment
#     # SensorSize, StartAngle, EndAngle, MaxDist, Velocity, Angular
#     bot_param = [240,-30.0, 210.0, 150.0, 6.0, 6.0]
#     bot_pos = np.array([150.0, 100.0, 0.0])
#     env = SingleBotLaser2Dgrid(bot_pos, bot_param, '/home/hazeezadebayo/viro_ws/src/viro_rbpf_slam/config/map_large.png')

#     # Initialize GridMap
#     # lo_occ, lo_free, lo_max, lo_min
#     map_param = [0.4, -0.4, 5.0, -5.0] 
#     m = GridMap(map_param, gsize=1.0)
#     sensor_data = env.Sensor()
#     # print("sensor_data: ", sensor_data)
#     # print("len(sensor_data): ", len(sensor_data))
#     SensorMapping(m, env.bot_pos, env.bot_param, sensor_data)

#     img = Draw(env.img_map, 1, env.bot_pos, sensor_data, env.bot_param)
#     mimg = AdaptiveGetMap(m)
#     cv2.imshow('view',img)
#     cv2.imshow('map',mimg)

#     # Initialize Particle
#     pf = ParticleFilter(bot_pos.copy(), bot_param, copy.deepcopy(m), 10)
    
#     # Scan Matching Test
#     matching_m = GridMap(map_param, gsize=1.0)
#     SensorMapping(matching_m, env.bot_pos, env.bot_param, sensor_data)
#     matching_pos = np.array([150.0, 100.0, 0.0])

#     # Main Loop
#     while(1):
#         # Input Control
#         action = -1
#         k = cv2.waitKey(1)
#         if k==ord('w'):
#             action = 1
#         if k==ord('s'):
#             action = 2
#         if k==ord('a'):
#             action = 3
#         if k==ord('d'): 
#             action = 4 
        
#         if k==ord('i'):
#             action = 5
#         if k==ord('j'):
#             action = 6
#         if k==ord('l'):
#             action = 7
#         if k==ord('k'):
#             action = 8
        
#         if action > 0:
#             env.BotAction(action)
#             sensor_data = env.Sensor()
#             SensorMapping(m, env.bot_pos, env.bot_param, sensor_data)
    
#             img = Draw(env.img_map, 1, env.bot_pos, sensor_data, env.bot_param)
#             mimg = AdaptiveGetMap(m)
            
#             pf.Feed(action, sensor_data)
#             mid = np.argmax(pf.weights)
#             imgp0 = AdaptiveGetMap(pf.particle_list[mid].gmap)
            
#             img = DrawParticle(img, pf.particle_list)
#             cv2.imshow('view',img)
#             cv2.imshow('map',mimg)

#             cv2.imshow('particle_map',imgp0)
#             pf.Resampling(sensor_data)

#     cv2.destroyAllWindows()


