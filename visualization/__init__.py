"""Optional visualization helpers for SatNetSim.

This package is not part of the core runtime path and requires optional
plotting/image dependencies.
"""

from visualization.static_drawing import scatter_plot
from visualization.visualizer import SimulationVisualizer

__all__ = ['SimulationVisualizer', 'scatter_plot']
