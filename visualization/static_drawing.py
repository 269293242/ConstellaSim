"""Static topology snapshot drawing for SatNetSim."""

import matplotlib.pyplot as plt

from visualization.visualizer import (
    SPACE_FIGURE_COLOR,
    backend_supports_interactive,
    build_topology_snapshot,
    render_topology_snapshot,
)


def scatter_plot(simulator, output_path=None, show=None):
    """Render a single topology-aware SatNetSim snapshot."""
    snapshot = build_topology_snapshot(simulator)
    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection='3d')
    render_topology_snapshot(
        ax,
        snapshot,
        title=f'SatNetSim Static Topology at t={snapshot["time_us"] / 1e6:.3f} s',
    )
    fig.patch.set_facecolor(SPACE_FIGURE_COLOR)

    if output_path:
        plt.savefig(output_path, dpi=120, facecolor=fig.get_facecolor())

    should_show = backend_supports_interactive() if show is None else show
    if should_show:
        plt.show()
    else:
        plt.close(fig)
