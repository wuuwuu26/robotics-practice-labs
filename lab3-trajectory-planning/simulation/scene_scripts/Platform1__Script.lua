import random
import numpy as np

def sysCall_init():
    sim = require('sim')
    
    # do some initialization here
    
    ####################################
    ### Write Your Group Number Here ###
    ####################################
    
    group = 0
    
    
    ##############################################
    ### You Don't Have to Change the Code Here ###
    ##############################################
    
    if group < 0:
        return
    
    blockHandles = []
    for i in range(2):
        blockHandles.append(sim.getObject('/Platform1/Cuboid' + str(i+1)))
    for i in range(2):
        blockHandles.append(sim.getObject('/Platform1/Prism' + str(i+1)))

    random.seed(group)
    num = random.random()
              
    for i in range(2):
        offset = (int(num ** (i + 1) * 202402) % 90 - 45) / 180 * np.pi
        sim.setObjectPose(blockHandles[i], blockHandles[i], [0, 0, 0, 0, 0, np.sin(offset/2), np.cos(offset/2)])
    offset = (int(num ** 3 * 202402) % 120 - 60) / 180 * np.pi
    if offset < 0:
        flag = -1
    else:
        flag = 1
    sim.setObjectPose(blockHandles[2], blockHandles[2], [0, 0, 0, 0, 0, np.sin((offset+flag*np.pi/6)/2), np.cos((offset+flag*np.pi/6)/2)])
    sim.setObjectPose(blockHandles[3], blockHandles[3], [0, 0, 0, 0, 0, np.sin(-(offset/2+flag*np.pi/6)/2), np.cos(-(offset/2+flag*np.pi/6)/2)])
    
    
def sysCall_actuation():
    # put your actuation code here
    pass

def sysCall_sensing():
    # put your sensing code here
    pass

def sysCall_cleanup():
    # do some clean-up here
    pass

