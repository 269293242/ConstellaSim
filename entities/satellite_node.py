from entities.drone import Drone


class SatelliteNode(Drone):
    """Active satellite participant for the current SatNetSim runtime.

    The implementation still inherits the legacy-named `Drone` compatibility
    base so the repository can preserve stable behavior while the public model
    is satellite-first.
    """

    pass
