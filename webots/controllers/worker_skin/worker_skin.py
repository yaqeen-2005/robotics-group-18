"""Animate the visible skeleton using the gait supplied by the warehouse."""
import math
from controller import Robot

robot = Robot()
skin = robot.getDevice('worker_skin')
legs = {}
for index in range(skin.getBoneCount()):
    name = skin.getBoneName(index)
    if name in ('LeftUpLeg','RightUpLeg'):
        rest = skin.getBoneOrientation(index,False)
        legs[index] = (1 if name.startswith('Left') else -1, tuple(rest[i] for i in range(4)))
    if skin.getBoneName(index) in ('LeftShoulder', 'RightShoulder'):
        orientation = skin.getBoneOrientation(index, False)
        skin.setBoneOrientation(index, [orientation[0], orientation[1], orientation[2], 2.8], False)

previous = None
while robot.step(int(robot.getBasicTimeStep())*4) != -1:
    data = robot.getCustomData()
    if data == previous:
        continue
    previous = data
    angle = float(data or 0.)
    for index,(sign,rest) in legs.items():
        # Compose the rest axis-angle with a local leg swing.
        a,b,c,t = rest
        k = math.sin(t/2)
        x,y,z,w = a*k,b*k,c*k,math.cos(t/2)
        sn,cs = math.sin(sign*angle/2),math.cos(angle/2)
        qx,qy,qz,qw = x*cs+w*sn,y*cs+z*sn,z*cs-y*sn,w*cs-x*sn
        length = math.hypot(qx,qy,qz)
        orientation = [qx/length,qy/length,qz/length,2*math.atan2(length,qw)] if length>1e-9 else [1,0,0,0]
        skin.setBoneOrientation(index,orientation,False)
