##############################################
### You Don't Have to Change the Code Here ###
##############################################

import numpy as np

def sysCall_init():
    sim = require('sim')
    
    self.suctionHandle = sim.getObject('/Robot/SuctionCup')
    self.suctionEnd = sim.getObject('/Robot/SuctionCup_end')
    self.suctionConnect = sim.getObject('/Robot/SuctionCup_connect')
    
    self.blockHandles = []
    self.pointHandles = []

    for i in range(2):
        self.blockHandles.append(sim.getObject('/Platform1/Cuboid' + str(i+1)))
        self.pointHandles.append(sim.getObject('/Platform1/Cuboid' + str(i+1) + '/SuckPoint'))
    for i in range(2):
        self.blockHandles.append(sim.getObject('/Platform1/Prism' + str(i+1)))
        self.pointHandles.append(sim.getObject('/Platform1/Prism' + str(i+1) + '/SuckPoint'))
    
    self.graphSuction = sim.getObject('/Robot/DataSuction')
    self.dataSuction = sim.addGraphStream(self.graphSuction, 'Suction', 'On/Off', 0, [1, 0, 0])
        
def sysCall_actuation():
    # put your actuation code here
    on = sim.readCustomStringData(self.suctionHandle,'activity')=='on'
    if on:
        if sim.getObjectParent(self.suctionConnect) == self.suctionHandle:
            suctionConnectPosition = sim.getObjectPosition(self.suctionConnect, -1)
            d_min = np.inf
            d_minindex = 0
            for i in range(4):
                d = np.array(sim.getObjectPosition(self.pointHandles[i], self.suctionConnect))
                distance = np.linalg.norm(d)
                if distance < d_min:
                    d_min = distance
                    d_minindex = i
            
            blockPose = np.array(sim.getObjectPose(self.pointHandles[d_minindex], self.suctionConnect))
            axis = blockPose[3:6]
            axis = axis / np.linalg.norm(axis)
            
            if np.linalg.norm(blockPose[0:2]) < 0.02 and blockPose[2] < 0.005 and (abs(axis[2]) > 0.995 or abs(blockPose[6]) > 0.9995):
                sim.setObjectParent(self.suctionConnect, self.blockHandles[d_minindex], True)
                sim.setLinkDummy(self.suctionEnd, self.suctionConnect) 
    else:
        if sim.getObjectParent(self.suctionConnect) != self.suctionHandle:
            sim.setObjectParent(self.suctionConnect, self.suctionHandle, True)
            sim.setLinkDummy(self.suctionConnect, -1)
            sim.setObjectPose(self.suctionConnect, self.suctionEnd, [0, 0, 0, 0, 0, 0, 1])

def sysCall_sensing():
    # put your sensing code here
    on = sim.readCustomStringData(self.suctionHandle,'activity')=='on'
    if on:
        sim.setGraphStreamValue(self.graphSuction, self.dataSuction, 1)
    else:
        sim.setGraphStreamValue(self.graphSuction, self.dataSuction, 0)

def sysCall_cleanup():
    # do some clean-up here
    sim.setObjectParent(self.suctionConnect, self.suctionHandle, True)
    sim.setLinkDummy(self.suctionConnect, -1)
    