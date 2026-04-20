"""Dynamic satellite-network visualization for SatNetSim."""

from __future__ import annotations

import io
import os
from dataclasses import dataclass

import matplotlib
import matplotlib.pyplot as plt
import matplotlib.patheffects as path_effects
import numpy as np
from PIL import Image
from matplotlib.lines import Line2D
from matplotlib.widgets import Slider

from mobility.scenario_geometry import describe_active_geometry
from phy.large_scale_fading import is_link_eligible, link_type
from utils import config


SPACE_FIGURE_COLOR = '#050816'
SPACE_AXES_COLOR = '#0b1220'
GRID_COLOR = '#253247'
TEXT_COLOR = '#e5eefb'
ISL_COLOR = '#6ee7ff'
GSL_COLOR = '#ffd166'
DATA_EVENT_COLOR = '#ff7edb'
ACK_EVENT_COLOR = '#7ee787'
CONTROL_EVENT_COLOR = '#f59e0b'
GROUND_STATION_COLOR = '#f8c84a'


@dataclass(frozen=True)
class NodeSnapshot:
    identifier: int
    display_identifier: str
    node_type: str
    coords: tuple[float, float, float]
    plane_index: int | None
    sat_index_in_plane: int | None


def backend_supports_interactive():
    backend = matplotlib.get_backend().lower()
    non_interactive_tokens = ('agg', 'pdf', 'svg', 'ps', 'pgf', 'cairo')
    return not any(token in backend for token in non_interactive_tokens)


def _plane_palette(num_planes):
    if num_planes <= 0:
        return {}

    base = plt.cm.cool(np.linspace(0.15, 0.9, num_planes))
    return {plane_index: base[plane_index] for plane_index in range(num_planes)}


def _build_node_snapshots(simulator):
    snapshots = {}
    for node in simulator.active_nodes:
        snapshots[node.identifier] = NodeSnapshot(
            identifier=node.identifier,
            display_identifier=str(getattr(node, 'display_identifier', node.identifier)),
            node_type=getattr(node, 'node_type', 'satellite'),
            coords=tuple(float(value) for value in node.coords),
            plane_index=getattr(node, 'plane_index', None),
            sat_index_in_plane=getattr(node, 'sat_index_in_plane', None),
        )
    return snapshots


def build_topology_snapshot(simulator, time_us=None):
    """Capture current topology-aware state for plotting."""
    nodes = _build_node_snapshots(simulator)
    isl_links = []
    gsl_links = []
    active_nodes = list(simulator.active_nodes)

    for index, node_a in enumerate(active_nodes):
        for node_b in active_nodes[index + 1:]:
            if not is_link_eligible(node_a, node_b):
                continue

            pair = (node_a.identifier, node_b.identifier)
            if link_type(node_a, node_b) == 'ISL':
                isl_links.append(pair)
            else:
                gsl_links.append(pair)

    return {
        'time_us': int(simulator.env.now if time_us is None else time_us),
        'nodes': nodes,
        'isl_links': isl_links,
        'gsl_links': gsl_links,
        'geometry': describe_active_geometry(len(simulator.nodes)),
    }


def _pair_positions(snapshot, pair):
    src_node = snapshot['nodes'][pair[0]]
    dst_node = snapshot['nodes'][pair[1]]
    return src_node.coords, dst_node.coords


def _set_space_axes_style(fig, ax):
    fig.patch.set_facecolor(SPACE_FIGURE_COLOR)
    ax.set_facecolor(SPACE_AXES_COLOR)
    ax.set_box_aspect([config.MAP_LENGTH, config.MAP_WIDTH, max(config.MAP_HEIGHT, 1)])
    ax.set_xlim(0, config.MAP_LENGTH)
    ax.set_ylim(0, config.MAP_WIDTH)
    ax.set_zlim(0, config.MAP_HEIGHT)
    ax.set_xlabel('X (m)', color=TEXT_COLOR)
    ax.set_ylabel('Y (m)', color=TEXT_COLOR)
    ax.set_zlabel('Z (m)', color=TEXT_COLOR)
    ax.tick_params(colors=TEXT_COLOR)

    for axis in [ax.xaxis, ax.yaxis, ax.zaxis]:
        axis._axinfo['grid']['color'] = GRID_COLOR
        axis._axinfo['grid']['linewidth'] = 0.6
        axis.pane.set_facecolor(SPACE_AXES_COLOR)
        axis.pane.set_edgecolor('#1f2a44')


def _packet_event_color(packet_kind):
    if packet_kind == 'ACK':
        return ACK_EVENT_COLOR
    if packet_kind == 'CTRL':
        return CONTROL_EVENT_COLOR
    return DATA_EVENT_COLOR


def _recent_event_records(packet_events, frame_time_us, window_us):
    recent_records = [
        event for event in packet_events
        if frame_time_us - window_us <= event['time_us'] <= frame_time_us
    ]

    latest_per_pair = {}
    for event in recent_records:
        pair_key = (event['src_id'], event['dst_id'], event['packet_kind'])
        previous = latest_per_pair.get(pair_key)
        if previous is None or event['time_us'] >= previous['time_us']:
            latest_per_pair[pair_key] = event

    return list(latest_per_pair.values())


def render_topology_snapshot(ax, snapshot, packet_events=None, event_window_us=None, title=None):
    """Render a single satellite-network frame."""
    ax.clear()
    _set_space_axes_style(ax.figure, ax)

    packet_events = packet_events or []
    event_window_us = int(event_window_us or 0)

    satellites = [
        node for node in snapshot['nodes'].values()
        if node.node_type == 'satellite'
    ]
    ground_stations = [
        node for node in snapshot['nodes'].values()
        if node.node_type == 'ground_station'
    ]

    plane_palette = _plane_palette(
        max((node.plane_index or 0) for node in satellites) + 1 if satellites else 0
    )

    for node_a_id, node_b_id in snapshot['isl_links']:
        start_pos, end_pos = _pair_positions(snapshot, (node_a_id, node_b_id))
        ax.plot(
            [start_pos[0], end_pos[0]],
            [start_pos[1], end_pos[1]],
            [start_pos[2], end_pos[2]],
            color=ISL_COLOR,
            linewidth=1.0,
            alpha=0.35,
        )

    for node_a_id, node_b_id in snapshot['gsl_links']:
        start_pos, end_pos = _pair_positions(snapshot, (node_a_id, node_b_id))
        ax.plot(
            [start_pos[0], end_pos[0]],
            [start_pos[1], end_pos[1]],
            [start_pos[2], end_pos[2]],
            color=GSL_COLOR,
            linewidth=1.2,
            alpha=0.5,
            linestyle='dashed',
        )

    recent_events = _recent_event_records(packet_events, snapshot['time_us'], event_window_us)
    for event in recent_events:
        if event['src_id'] not in snapshot['nodes'] or event['dst_id'] not in snapshot['nodes']:
            continue

        start_pos, end_pos = _pair_positions(snapshot, (event['src_id'], event['dst_id']))
        color = _packet_event_color(event['packet_kind'])
        linestyle = 'solid' if event['packet_kind'] != 'ACK' else 'dotted'

        ax.plot(
            [start_pos[0], end_pos[0]],
            [start_pos[1], end_pos[1]],
            [start_pos[2], end_pos[2]],
            color=color,
            linewidth=2.6,
            alpha=0.95,
            linestyle=linestyle,
        )

        mid_x = (start_pos[0] + end_pos[0]) / 2
        mid_y = (start_pos[1] + end_pos[1]) / 2
        mid_z = (start_pos[2] + end_pos[2]) / 2
        ax.text(
            mid_x,
            mid_y,
            mid_z,
            str(event['packet_id']),
            color=TEXT_COLOR,
            fontsize=7,
            ha='center',
            va='center',
            bbox=dict(boxstyle='round,pad=0.2', facecolor='#182236', edgecolor=color, alpha=0.9),
            zorder=8,
        )

    for satellite in satellites:
        plane_color = plane_palette.get(satellite.plane_index or 0, '#93c5fd')
        x, y, z = satellite.coords
        ax.scatter(
            x,
            y,
            z,
            s=90,
            color=plane_color,
            edgecolors='#dbeafe',
            linewidths=0.9,
            zorder=10,
        )
        label = f'P{satellite.plane_index}-S{satellite.sat_index_in_plane}'
        ax.text(
            x,
            y,
            z + 4,
            label,
            color=TEXT_COLOR,
            fontsize=7,
            ha='center',
            path_effects=[path_effects.withStroke(linewidth=1.5, foreground='#000000')],
            zorder=11,
        )

    for ground_station in ground_stations:
        x, y, z = ground_station.coords
        ax.scatter(
            x,
            y,
            z,
            s=160,
            marker='^',
            color=GROUND_STATION_COLOR,
            edgecolors='#fff7d6',
            linewidths=1.1,
            zorder=12,
        )
        ax.text(
            x,
            y,
            z + 6,
            ground_station.display_identifier,
            color=TEXT_COLOR,
            fontsize=8,
            ha='center',
            path_effects=[path_effects.withStroke(linewidth=1.8, foreground='#000000')],
            zorder=13,
        )

    display_title = title or f'SatNetSim LEO Topology at t={snapshot["time_us"] / 1e6:.3f} s'
    ax.set_title(display_title, color=TEXT_COLOR, fontsize=14, pad=14)
    geometry = snapshot.get('geometry', {})

    summary_text = (
        f'Preset: {geometry.get("geometry_preset", "default")}\n'
        f'Constellation: {geometry.get("num_planes", 0)}x{geometry.get("sats_per_plane", 0)}\n'
        f'GS layout: {geometry.get("ground_station_layout", "ring")}\n'
        f'Satellites: {len(satellites)}\n'
        f'Ground stations: {len(ground_stations)}\n'
        f'Eligible ISL: {len(snapshot["isl_links"])}\n'
        f'Eligible GSL: {len(snapshot["gsl_links"])}\n'
        f'Recent packet events: {len(recent_events)}'
    )
    ax.text2D(
        0.02,
        0.98,
        summary_text,
        transform=ax.transAxes,
        color=TEXT_COLOR,
        fontsize=9,
        va='top',
        bbox=dict(boxstyle='round,pad=0.4', facecolor='#10192c', edgecolor='#22304a', alpha=0.95),
    )

    legend_handles = [
        Line2D([0], [0], color=ISL_COLOR, linewidth=2, label='Eligible ISL'),
        Line2D([0], [0], color=GSL_COLOR, linewidth=2, linestyle='dashed', label='Eligible GSL'),
        Line2D([0], [0], marker='o', linestyle='None', markersize=8, markerfacecolor='#93c5fd',
               markeredgecolor='#dbeafe', label='Satellite'),
        Line2D([0], [0], marker='^', linestyle='None', markersize=9, markerfacecolor=GROUND_STATION_COLOR,
               markeredgecolor='#fff7d6', label='Ground station'),
        Line2D([0], [0], color=DATA_EVENT_COLOR, linewidth=2.5, label='Recent packet forwarding'),
    ]
    ax.legend(
        handles=legend_handles,
        loc='lower right',
        facecolor='#10192c',
        edgecolor='#22304a',
        labelcolor=TEXT_COLOR,
    )


class SimulationVisualizer:
    """Create animated, topology-aware SatNetSim visual outputs."""

    def __init__(
        self,
        simulator,
        output_dir='vis_results',
        vis_frame_interval=50000,
        enable_interactive=True,
        save_gif=True,
        gif_name='satnetsim_topology.gif',
        snapshot_name='topology_snapshot.png',
    ):
        self.simulator = simulator
        self.output_dir = output_dir
        self.vis_frame_interval = int(vis_frame_interval)
        self.enable_interactive = enable_interactive
        self.save_gif = save_gif
        self.gif_name = gif_name
        self.snapshot_name = snapshot_name

        os.makedirs(self.output_dir, exist_ok=True)

        self.frame_snapshots = []
        self.packet_events = []
        self.frame_times = []

        self._tracking_started = False
        self._wrap_channel_unicast()

    def _wrap_channel_unicast(self):
        original_unicast_put = self.simulator.channel.unicast_put

        if getattr(original_unicast_put, '_satnetsim_visualizer_wrapped', False):
            return

        def tracked_unicast_put(message, dst_id):
            result = original_unicast_put(message, dst_id)
            try:
                packet, _, src_id, _, _ = message
                src_node = self.simulator.get_node(src_id)
                dst_node = self.simulator.get_node(dst_id)
            except Exception:
                return result

            packet_kind = 'DATA'
            if packet.__class__.__name__ == 'AckPacket':
                packet_kind = 'ACK'
            elif packet.__class__.__name__ != 'DataPacket':
                packet_kind = 'CTRL'

            self.packet_events.append({
                'time_us': int(self.simulator.env.now),
                'src_id': src_id,
                'dst_id': dst_id,
                'packet_id': getattr(packet, 'packet_id', -1),
                'packet_kind': packet_kind,
                'link_type': link_type(dst_node, src_node),
            })
            return result

        tracked_unicast_put._satnetsim_visualizer_wrapped = True
        self.simulator.channel.unicast_put = tracked_unicast_put

    def _capture_frame(self):
        snapshot = build_topology_snapshot(self.simulator)
        self.frame_snapshots.append(snapshot)
        self.frame_times.append(snapshot['time_us'])

    def run_visualization(self):
        """Start periodic frame capture during the simulation run."""
        if self._tracking_started:
            return

        self._tracking_started = True

        def tracker():
            while True:
                self._capture_frame()
                yield self.simulator.env.timeout(self.vis_frame_interval)

        self.simulator.env.process(tracker())

    def _ensure_final_snapshot(self):
        if not self.frame_snapshots:
            self._capture_frame()
            return

        current_time = int(self.simulator.env.now)
        if self.frame_snapshots[-1]['time_us'] < current_time:
            self._capture_frame()

    def _create_animation_gif(self):
        if not self.save_gif or not self.frame_snapshots:
            return None

        frame_images = []
        for snapshot in self.frame_snapshots:
            fig = plt.figure(figsize=(11, 8))
            ax = fig.add_subplot(111, projection='3d')
            render_topology_snapshot(
                ax,
                snapshot,
                packet_events=self.packet_events,
                event_window_us=self.vis_frame_interval,
            )

            buffer = io.BytesIO()
            plt.savefig(buffer, format='png', dpi=110, facecolor=fig.get_facecolor())
            plt.close(fig)
            buffer.seek(0)
            frame_images.append(Image.open(buffer).convert('RGB').copy())
            buffer.close()

        if not frame_images:
            return None

        output_path = os.path.join(self.output_dir, self.gif_name)
        frame_images[0].save(
            output_path,
            save_all=True,
            append_images=frame_images[1:],
            duration=120,
            loop=0,
            optimize=True,
        )
        return output_path

    def _create_static_snapshot(self):
        if not self.frame_snapshots:
            return None

        snapshot = self.frame_snapshots[-1]
        fig = plt.figure(figsize=(11, 8))
        ax = fig.add_subplot(111, projection='3d')
        render_topology_snapshot(
            ax,
            snapshot,
            packet_events=self.packet_events,
            event_window_us=self.vis_frame_interval,
            title=f'SatNetSim Topology Snapshot at t={snapshot["time_us"] / 1e6:.3f} s',
        )
        output_path = os.path.join(self.output_dir, self.snapshot_name)
        plt.savefig(output_path, dpi=120, facecolor=fig.get_facecolor())
        plt.close(fig)
        return output_path

    def _create_interactive_view(self):
        if not self.enable_interactive or not backend_supports_interactive() or not self.frame_snapshots:
            return

        fig = plt.figure(figsize=(12, 8))
        ax = fig.add_subplot(111, projection='3d')
        plt.subplots_adjust(bottom=0.16)

        slider_ax = fig.add_axes([0.2, 0.06, 0.6, 0.03], facecolor='#10192c')
        frame_slider = Slider(
            slider_ax,
            'Frame',
            0,
            len(self.frame_snapshots) - 1,
            valinit=0,
            valstep=1,
            color='#60a5fa',
        )

        def update(frame_index):
            snapshot = self.frame_snapshots[int(frame_index)]
            render_topology_snapshot(
                ax,
                snapshot,
                packet_events=self.packet_events,
                event_window_us=self.vis_frame_interval,
            )
            fig.canvas.draw_idle()

        update(0)
        frame_slider.on_changed(update)
        plt.show()

    def finalize(self):
        """Finish capture, save outputs, and optionally open the interactive view."""
        self._ensure_final_snapshot()
        self._create_animation_gif()
        self._create_static_snapshot()
        self._create_interactive_view()
