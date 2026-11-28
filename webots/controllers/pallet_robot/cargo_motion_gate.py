"""Apply motion limits from confirmed load state before allowing movement."""
from motion_controller import MotionController

# Provisional aliases for the additional warehouse cargo types.
LOAD_TO_MOTION = {
    'empty': 'empty',
    'standard': 'standard',
    'wide': 'wide',
    'long': 'wide',
    'heavy': 'fragile',
    'fragile': 'fragile',
}


class CargoMotionGate:
    def __init__(self, motion=None):
        self.motion = motion if motion is not None else MotionController('empty')
        self.active_load = None

    def update(self, requested_v, requested_yaw, dt, *, confirmed_load,
               stationary, lift_moving=False, safety_stop=False):
        """Return limited body velocities. None/unknown cargo blocks motion.

        confirmed_load must come from the actual attachment/release controller,
        not the requested order or a guess based on lift height. The caller must
        supply None during uncertainty, transition, or stale communication.
        stationary must reflect measured wheels stopped, not requested speed.
        """
        if (not isinstance(confirmed_load, str)
                or confirmed_load not in LOAD_TO_MOTION or lift_moving):
            self.active_load = None
            return self.motion.stop()
        target = LOAD_TO_MOTION[confirmed_load]
        if (self.active_load != confirmed_load
                or self.motion.profile_name != target):
            self.active_load = None
            self.motion.stop()
            if stationary:
                self.motion.set_profile(target)
                self.active_load = confirmed_load
            # Always send a zero command on the transition step.
            return self.motion.command
        if safety_stop:
            return self.motion.stop()
        return self.motion.update(requested_v, requested_yaw, dt)
