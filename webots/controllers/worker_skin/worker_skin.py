"""Set the visual worker's resting pose for camera perception tests."""
from controller import Robot

robot = Robot()
skin = robot.getDevice('worker_skin')
for index in range(skin.getBoneCount()):
    if skin.getBoneName(index) in ('LeftShoulder', 'RightShoulder'):
        orientation = skin.getBoneOrientation(index, False)
        skin.setBoneOrientation(index, [orientation[0], orientation[1], orientation[2], 2.8], False)

while robot.step(int(robot.getBasicTimeStep())) != -1:
    pass
