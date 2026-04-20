class Static3D:
    """
    Minimal fixed-position mobility model for active ground stations.
    """

    def __init__(self, node):
        self.model_identifier = 'Static3D'
        self.my_drone = node
        self.my_drone.velocity = [0, 0, 0]
