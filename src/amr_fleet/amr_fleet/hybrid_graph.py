"""
Hybrid Topological-Metric Node Graph engine for room-to-room AMR navigation.

Each map has a semantic node graph:
  - Nodes: rooms, doorways, corridors, kitchen/pickup stations, charging dock.
  - Edges: safe travel lanes (directed or bidirectional) with per-edge max_speed.

When the user taps "Go to Room 2" (or queues a multi-stop delivery mission),
this module computes the optimal graph path from the robot's current pose and
compiles it into a compliant VDA5050 v2.0.0 Order (nodes + edges + actions).
"""

from __future__ import annotations

import heapq
import json
import math
import os
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import uuid

from ament_index_python.packages import get_package_share_directory

from amr_fleet.vda5050 import (
    DEFAULT_MANUFACTURER,
    DEFAULT_SERIAL,
    build_order_from_waypoints,
)

DEFAULT_USER_GRAPH_DIR = Path(
    os.environ.get('AMR_FLEET_GRAPH_DIR', os.path.expanduser('~/.amr_fleet/graphs'))
)


def _builtin_graph_dir() -> Optional[Path]:
    try:
        return Path(get_package_share_directory('amr_fleet')) / 'graphs'
    except Exception:
        local = Path(__file__).resolve().parent.parent / 'graphs'
        return local if local.is_dir() else None


def graph_file_path(map_id: str, user_dir: Optional[Path] = None) -> Path:
    udir = user_dir or DEFAULT_USER_GRAPH_DIR
    return udir / f'{map_id}.json'


def load_graph(map_id: str, user_dir: Optional[Path] = None) -> Dict[str, Any]:
    """Load graph for map_id: user override first, then built-in package default, else empty."""
    ufile = graph_file_path(map_id, user_dir)
    if ufile.is_file():
        with open(ufile, 'r', encoding='utf-8') as f:
            data = json.load(f)
        return normalize_graph(data, map_id)

    bdir = _builtin_graph_dir()
    if bdir is not None:
        bfile = bdir / f'{map_id}.json'
        if bfile.is_file():
            with open(bfile, 'r', encoding='utf-8') as f:
                data = json.load(f)
            return normalize_graph(data, map_id)

    return {'map_id': map_id, 'nodes': [], 'edges': []}


def save_graph(graph: Dict[str, Any], user_dir: Optional[Path] = None) -> Path:
    map_id = str(graph.get('map_id') or 'default')
    normalized = normalize_graph(graph, map_id)
    target = graph_file_path(map_id, user_dir)
    target.parent.mkdir(parents=True, exist_ok=True)
    with open(target, 'w', encoding='utf-8') as f:
        json.dump(normalized, f, indent=2)
    return target


def normalize_graph(graph: Dict[str, Any], map_id: str) -> Dict[str, Any]:
    nodes = []
    seen_ids = set()
    for raw in graph.get('nodes', []):
        nid = str(raw.get('id') or '').strip()
        if not nid or nid in seen_ids:
            continue
        seen_ids.add(nid)
        nodes.append({
            'id': nid,
            'name': str(raw.get('name') or nid),
            'category': str(raw.get('category') or 'room'),
            'x': round(float(raw.get('x', 0.0)), 4),
            'y': round(float(raw.get('y', 0.0)), 4),
            'yaw': round(float(raw.get('yaw', 0.0)), 4),
            'tolerance_xy': float(raw.get('tolerance_xy', 0.25)),
            'wait_s': float(raw.get('wait_s', 0.0)),
            'description': str(raw.get('description') or ''),
        })

    edges = []
    seen_edges = set()
    for raw in graph.get('edges', []):
        src = str(raw.get('source') or '').strip()
        dst = str(raw.get('target') or '').strip()
        if not src or not dst or src == dst:
            continue
        if src not in seen_ids or dst not in seen_ids:
            continue
        eid = str(raw.get('id') or f'{src}__{dst}')
        if eid in seen_edges:
            continue
        seen_edges.add(eid)
        max_spd = raw.get('max_speed')
        edges.append({
            'id': eid,
            'source': src,
            'target': dst,
            'bidirectional': bool(raw.get('bidirectional', True)),
            'max_speed': float(max_spd) if max_spd is not None else 0.25,
            'cost_factor': max(0.1, float(raw.get('cost_factor', 1.0))),
        })

    return {
        'map_id': map_id,
        'nodes': nodes,
        'edges': edges,
    }


def _euclid(a: Dict[str, Any], b: Dict[str, Any]) -> float:
    return math.hypot(a['x'] - b['x'], a['y'] - b['y'])


def resolve_node(graph: Dict[str, Any], identifier: str) -> Optional[Dict[str, Any]]:
    """Find a node by exact id or case-insensitive name match."""
    q = identifier.strip().lower()
    for n in graph.get('nodes', []):
        if n['id'].lower() == q or n['name'].lower() == q:
            return n
    return None


def dijkstra_path(
    graph: Dict[str, Any],
    start_id: str,
    goal_id: str,
) -> Optional[Tuple[List[Dict[str, Any]], List[Dict[str, Any]], float]]:
    """Compute shortest directed path between two nodes in the graph."""
    nodes_by_id = {n['id']: n for n in graph.get('nodes', [])}
    if start_id not in nodes_by_id or goal_id not in nodes_by_id:
        return None
    if start_id == goal_id:
        return [nodes_by_id[start_id]], [], 0.0

    adj: Dict[str, List[Tuple[str, float, Dict[str, Any]]]] = {nid: [] for nid in nodes_by_id}
    for e in graph.get('edges', []):
        u, v = e['source'], e['target']
        if u not in nodes_by_id or v not in nodes_by_id:
            continue
        dist = _euclid(nodes_by_id[u], nodes_by_id[v]) * e.get('cost_factor', 1.0)
        adj[u].append((v, dist, e))
        if e.get('bidirectional', True):
            rev_e = dict(e)
            rev_e['id'] = f"{e['id']}_rev"
            rev_e['source'] = v
            rev_e['target'] = u
            adj[v].append((u, dist, rev_e))

    pq: List[Tuple[float, str]] = [(0.0, start_id)]
    best_cost: Dict[str, float] = {start_id: 0.0}
    prev_node: Dict[str, str] = {}
    prev_edge: Dict[str, Dict[str, Any]] = {}

    while pq:
        cost, u = heapq.heappop(pq)
        if cost > best_cost.get(u, float('inf')):
            continue
        if u == goal_id:
            break
        for v, w, edge in adj.get(u, []):
            nc = cost + w
            if nc < best_cost.get(v, float('inf')):
                best_cost[v] = nc
                prev_node[v] = u
                prev_edge[v] = edge
                heapq.heappush(pq, (nc, v))

    if goal_id not in best_cost:
        return None

    node_seq: List[Dict[str, Any]] = []
    edge_seq: List[Dict[str, Any]] = []
    cur = goal_id
    while cur != start_id:
        node_seq.append(nodes_by_id[cur])
        edge_seq.append(prev_edge[cur])
        cur = prev_node[cur]
    node_seq.append(nodes_by_id[start_id])
    node_seq.reverse()
    edge_seq.reverse()
    return node_seq, edge_seq, best_cost[goal_id]


def plan_hybrid_route(
    graph: Dict[str, Any],
    robot_x: float,
    robot_y: float,
    target_identifier: str,
    entry_threshold_m: float = 0.45,
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]], float]:
    """
    Hybrid topological-metric route planner from robot's current pose (rx, ry) to target node.
    Picks the entry node minimizing (distance(robot, entry) + graph_cost(entry, target)).
    If the robot is already right on top of the entry node (< entry_threshold_m) and
    there are downstream nodes, it still includes the sequence cleanly; if disconnected,
    falls back to direct metric navigation to the target node.
    """
    target = resolve_node(graph, target_identifier)
    if target is None:
        raise KeyError(f'Unknown room/node: {target_identifier}')

    nodes = graph.get('nodes', [])
    # Enter the topological graph near the robot's current position (closest reachable
    # node, with small slack to avoid unnecessary backtracking if sitting between two nodes).
    reachable: List[Tuple[float, float, List[Dict[str, Any]], List[Dict[str, Any]]]] = []
    for candidate in nodes:
        res = dijkstra_path(graph, candidate['id'], target['id'])
        if res is None:
            continue
        n_seq, e_seq, g_cost = res
        d_robot = math.hypot(robot_x - candidate['x'], robot_y - candidate['y'])
        reachable.append((d_robot, g_cost, n_seq, e_seq))

    if not reachable:
        # Fallback: direct navigation to target if graph has no connecting path
        d_direct = math.hypot(robot_x - target['x'], robot_y - target['y'])
        return [target], [], d_direct

    min_d_robot = min(r[0] for r in reachable)
    # Consider entry nodes within 0.6 m of the nearest node, then pick shortest total route
    near_entries = [r for r in reachable if r[0] <= min_d_robot + 0.6]
    d_entry, g_cost, best_nodes, best_edges = min(near_entries, key=lambda r: r[0] + r[1])
    best_total = d_entry + g_cost

    # If robot is already very close to first node and there are more nodes ahead, skip redundant step
    if len(best_nodes) > 1:
        d0 = math.hypot(robot_x - best_nodes[0]['x'], robot_y - best_nodes[0]['y'])
        if d0 <= entry_threshold_m:
            best_nodes = best_nodes[1:]
            best_edges = best_edges[1:]

    return best_nodes, best_edges, best_total


def compile_mission_to_vda5050_order(
    graph: Dict[str, Any],
    robot_x: float,
    robot_y: float,
    stops: List[Dict[str, Any]],
    manufacturer: str = DEFAULT_MANUFACTURER,
    serial_number: str = DEFAULT_SERIAL,
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """
    Compile one or more destination stops into a single VDA5050 v2.0.0 Order.
    Each stop item can be a node id/name string or {'target': 'room_2', 'action': 'confirmDelivery', 'wait_s': 0}.
    Returns (vda5050_order, summary_dict).
    """
    if not stops:
        raise ValueError('Mission stops cannot be empty')

    map_id = str(graph.get('map_id') or 'cabin1')
    cur_x, cur_y = robot_x, robot_y
    combined_nodes: List[Dict[str, Any]] = []
    combined_edges: List[Dict[str, Any]] = []
    total_distance = 0.0

    for idx, stop in enumerate(stops):
        if isinstance(stop, str):
            target_id = stop
            action_type = None
            wait_s = 0.0
        else:
            target_id = str(stop.get('target') or stop.get('id') or '')
            action_type = stop.get('action')
            wait_s = float(stop.get('wait_s', 0.0))

        seg_nodes, seg_edges, seg_dist = plan_hybrid_route(graph, cur_x, cur_y, target_id)
        total_distance += seg_dist

        # Attach stop action on final node of this leg
        seg_waypoints = [dict(n) for n in seg_nodes]
        dest_wp = seg_waypoints[-1]
        dest_actions: List[Dict[str, Any]] = []
        eff_wait = wait_s if wait_s > 0 else float(dest_wp.get('wait_s', 0.0))

        if action_type == 'confirmDelivery':
            dest_actions.append({
                'actionId': f'act-{uuid.uuid4().hex[:8]}',
                'actionType': 'confirmDelivery',
                'blockingType': 'HARD',
                'actionParameters': [
                    {'key': 'roomName', 'value': dest_wp.get('name', dest_wp['id'])},
                    {'key': 'timeoutSec', 'value': max(0.0, eff_wait)},
                ],
            })
        elif action_type == 'wait' or eff_wait > 0.0:
            dest_actions.append({
                'actionId': f'act-{uuid.uuid4().hex[:8]}',
                'actionType': 'wait',
                'blockingType': 'HARD',
                'actionParameters': [{'key': 'durationSec', 'value': eff_wait}],
            })
        elif dest_wp.get('category') == 'dock':
            dest_actions.append({
                'actionId': f'act-{uuid.uuid4().hex[:8]}',
                'actionType': 'dock',
                'blockingType': 'SOFT',
                'actionParameters': [],
            })

        dest_wp['actions'] = dest_actions

        if idx == 0:
            combined_nodes.extend(seg_waypoints)
            combined_edges.extend(seg_edges)
        else:
            # Avoid duplicating the node if seg_waypoints[0] is the same as last combined node
            if combined_nodes and seg_waypoints[0]['id'] == combined_nodes[-1]['id']:
                if len(seg_waypoints) > 1:
                    combined_nodes.extend(seg_waypoints[1:])
                    combined_edges.extend(seg_edges)
            else:
                # Connect across legs cleanly
                prev_node = combined_nodes[-1]
                next_node = seg_waypoints[0]
                combined_edges.append({
                    'id': f"{prev_node['id']}->{next_node['id']}",
                    'source': prev_node['id'],
                    'target': next_node['id'],
                    'max_speed': 0.25,
                })
                combined_nodes.extend(seg_waypoints)
                combined_edges.extend(seg_edges)

        # Ensure unique nodeIds per VDA5050 order if a node is revisited in a multi-stop tour
        cur_x, cur_y = dest_wp['x'], dest_wp['y']

    # Disambiguate repeated nodeIds in round-trip missions (e.g. Dock -> Room2 -> Dock)
    seen_counts: Dict[str, int] = {}
    unique_waypoints: List[Dict[str, Any]] = []
    for wp in combined_nodes:
        base_id = wp['id']
        cnt = seen_counts.get(base_id, 0) + 1
        seen_counts[base_id] = cnt
        wp_copy = dict(wp)
        wp_copy['semantic_id'] = base_id
        wp_copy['id'] = base_id if cnt == 1 else f'{base_id}#{cnt}'
        unique_waypoints.append(wp_copy)

    order = build_order_from_waypoints(
        waypoints=unique_waypoints,
        map_id=map_id,
        edges_meta=combined_edges,
        manufacturer=manufacturer,
        serial_number=serial_number,
    )
    summary = {
        'map_id': map_id,
        'stops': [s if isinstance(s, str) else s.get('target') for s in stops],
        'node_count': len(unique_waypoints),
        'estimated_distance_m': round(total_distance, 2),
        'path': [w.get('name', w['id']) for w in unique_waypoints],
    }
    return order, summary


def to_nav2_route_geojson(graph: Dict[str, Any]) -> Dict[str, Any]:
    """Export hybrid graph to Nav2 route_server compatible GeoJSON FeatureCollection."""
    features: List[Dict[str, Any]] = []
    nodes_by_id = {n['id']: n for n in graph.get('nodes', [])}
    id_to_int = {n['id']: idx + 1 for idx, n in enumerate(graph.get('nodes', []))}

    for n in graph.get('nodes', []):
        features.append({
            'type': 'Feature',
            'geometry': {'type': 'Point', 'coordinates': [n['x'], n['y']]},
            'properties': {
                'id': id_to_int[n['id']],
                'frame': 'map',
                'name': n['name'],
                'semantic_id': n['id'],
                'category': n['category'],
            },
        })

    for idx, e in enumerate(graph.get('edges', [])):
        u = nodes_by_id.get(e['source'])
        v = nodes_by_id.get(e['target'])
        if not u or not v:
            continue
        features.append({
            'type': 'Feature',
            'geometry': {
                'type': 'LineString',
                'coordinates': [[u['x'], u['y']], [v['x'], v['y']]],
            },
            'properties': {
                'id': 1000 + idx,
                'startid': id_to_int[u['id']],
                'endid': id_to_int[v['id']],
                'max_speed': e.get('max_speed', 0.25),
            },
        })
        if e.get('bidirectional', True):
            features.append({
                'type': 'Feature',
                'geometry': {
                    'type': 'LineString',
                    'coordinates': [[v['x'], v['y']], [u['x'], u['y']]],
                },
                'properties': {
                    'id': 2000 + idx,
                    'startid': id_to_int[v['id']],
                    'endid': id_to_int[u['id']],
                    'max_speed': e.get('max_speed', 0.25),
                },
            })

    return {
        'type': 'FeatureCollection',
        'name': graph.get('map_id', 'amr_graph'),
        'features': features,
    }
