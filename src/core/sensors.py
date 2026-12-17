# SteerPy author, 2026.

class Sensors:
    """
    LiDAR + convenience distances (meters):
      front, rear, left, right, front_left, front_right
      lidar: list[float], N beams in car frame (N is runtime-configurable),
             index 0 is front and indices increase CCW, -1 means no hit in range
    """

    def __init__(self):
        self.front = -1.0
        self.rear = -1.0
        self.left = -1.0
        self.right = -1.0
        self.front_left = -1.0
        self.front_right = -1.0
        self.lidar = []


class ScannedSensors(Sensors):
    """
    Same fields, measured only when reader code looks at them.

    scan: function returning the beam distances for this frame. A scan costs more than
    most controllers, and most lessons never read the sensors.
    """

    def __init__(self, scan):
        self._scan = scan
        self._beams = None

    def new_frame(self):
        self._beams = None

    @property
    def lidar(self):
        if self._beams is None:
            self._beams = self._scan()
        return self._beams

    def _toward(self, angle_deg):
        beams = self.lidar
        return beams[round(angle_deg / 360.0 * len(beams)) % len(beams)] if beams else -1.0

    front = property(lambda self: self._toward(0))
    front_left = property(lambda self: self._toward(45))
    left = property(lambda self: self._toward(90))
    rear = property(lambda self: self._toward(180))
    right = property(lambda self: self._toward(270))
    front_right = property(lambda self: self._toward(315))
