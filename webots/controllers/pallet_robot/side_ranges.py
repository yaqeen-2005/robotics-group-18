"""Horizontal short-range beams on each side of the transport robot."""
import math


BEAM_COUNT = 25
FIELD_OF_VIEW = math.pi
MAX_RANGE = 3.0


def seam_beams(prefix, count, yaw):
    """Physical rays at the joins of a Webots 180-degree cylindrical depth image."""
    for join in (count//4, 3*count//4):
        for index in (join-1,join):
            bearing = math.pi*(.5-(index+.5)/count)
            yield index, f'{prefix}_seam_{index}', yaw+bearing


def beams(side):
    yaw = math.pi / 2 if side == 'left' else -math.pi / 2
    for index in range(BEAM_COUNT):
        offset = FIELD_OF_VIEW * (0.5 - (index + 0.5) / BEAM_COUNT)
        yield f'{side}_range_{index}', yaw + offset


class SideRangeArray:
    """Present the ordered distance samples to the shared scan mapper."""
    def __init__(self, robot, side, period):
        self.devices = [robot.getDevice(name) for name, _ in beams(side)]
        for device in self.devices:
            device.enable(period)

    def getRangeImage(self):
        return [device.getValue() for device in self.devices]

    def getHorizontalResolution(self):
        return BEAM_COUNT

    def getFov(self):
        return FIELD_OF_VIEW

    def getMinRange(self):
        return 0.0

    def getMaxRange(self):
        return MAX_RANGE
