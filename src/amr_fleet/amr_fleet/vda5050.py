"""
VDA5050 v2.0.0 protocol helpers, topic builders, validators, and state factories.

Follows VDA5050 v2.0.0 specification:
  MQTT / Broker topic layout:
    uagv/v2/<manufacturer>/<serialNumber>/order
    uagv/v2/<manufacturer>/<serialNumber>/instantActions
    uagv/v2/<manufacturer>/<serialNumber>/state
    uagv/v2/<manufacturer>/<serialNumber>/visualization
    uagv/v2/<manufacturer>/<serialNumber>/connection
    uagv/v2/<manufacturer>/<serialNumber>/factsheet
"""

from __future__ import annotations

from datetime import datetime, timezone
import itertools
from typing import Any, Dict, List, Optional, Tuple
import uuid

VDA5050_VERSION = '2.0.0'
DEFAULT_MANUFACTURER = 'ADAMRobotics'
DEFAULT_SERIAL = 'ADAM-AMR-001'

_header_counter = itertools.count(1)


def utc_timestamp() -> str:
    """Return ISO-8601 UTC timestamp required by VDA5050 headers."""
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def next_header_id() -> int:
    return next(_header_counter)


def make_header(
    manufacturer: str = DEFAULT_MANUFACTURER,
    serial_number: str = DEFAULT_SERIAL,
    version: str = VDA5050_VERSION,
) -> Dict[str, Any]:
    return {
        'headerId': next_header_id(),
        'timestamp': utc_timestamp(),
        'version': version,
        'manufacturer': manufacturer,
        'serialNumber': serial_number,
    }


def vda_topic(
    subtopic: str,
    manufacturer: str = DEFAULT_MANUFACTURER,
    serial_number: str = DEFAULT_SERIAL,
    major_version: str = 'v2',
) -> str:
    return f'uagv/{major_version}/{manufacturer}/{serial_number}/{subtopic}'


def build_connection(
    state: str = 'ONLINE',
    manufacturer: str = DEFAULT_MANUFACTURER,
    serial_number: str = DEFAULT_SERIAL,
) -> Dict[str, Any]:
    if state not in ('ONLINE', 'OFFLINE', 'CONNECTIONBROKEN'):
        raise ValueError(f'Invalid VDA5050 connectionState: {state}')
    msg = make_header(manufacturer, serial_number)
    msg['connectionState'] = state
    return msg


def build_factsheet(
    manufacturer: str = DEFAULT_MANUFACTURER,
    serial_number: str = DEFAULT_SERIAL,
) -> Dict[str, Any]:
    """Build VDA5050 Factsheet describing ADAM Service Robot capabilities."""
    msg = make_header(manufacturer, serial_number)
    msg.update({
        'typeSpecification': {
            'seriesName': 'ADAM-ServiceBot',
            'seriesDescription': 'Differential-drive indoor service & delivery AMR',
            'agvKinematic': 'DIFF',
            'agvClass': 'CARRIER',
            'maxLoadMass': 20.0,
            'localizationTypes': ['SLAM', 'GRID'],
            'navigationTypes': ['VIRTUAL_LINE_GUIDED', 'AUTONOMOUS'],
        },
        'physicalParameters': {
            'speedMin': 0.05,
            'speedMax': 0.45,
            'accelerationMax': 0.75,
            'decelerationMax': 0.75,
            'heightMin': 0.90,
            'heightMax': 1.10,
            'width': 0.59,
            'length': 0.35,
        },
        'protocolLimits': {
            'maxStringLens': {
                'msgLen': 65536,
                'topicSerialLen': 64,
                'topicElemLen': 64,
                'idLen': 64,
                'idNumericalOnly': False,
                'loadIdLen': 64,
            },
            'maxArrayLens': {
                'order.nodes': 100,
                'order.edges': 100,
                'node.actions': 10,
                'edge.actions': 10,
                'actions.actionParameters': 20,
                'instantActions': 10,
            },
            'timing': {
                'minOrderInterval': 0.2,
                'minStateInterval': 0.5,
                'defaultStateInterval': 1.0,
                'visualizationInterval': 0.2,
            },
        },
        'protocolFeatures': {
            'optionalParameters': [
                {'parameter': 'order.nodes.nodePosition.allowedDeviationXy', 'support': 'SUPPORTED'},
                {'parameter': 'order.nodes.nodePosition.allowedDeviationTheta', 'support': 'SUPPORTED'},
                {'parameter': 'order.edges.maxSpeed', 'support': 'SUPPORTED'},
            ],
            'agvActions': [
                {'actionType': 'cancelOrder', 'actionScopes': ['INSTANT'], 'resultDescription': 'Cancels active order'},
                {'actionType': 'startPause', 'actionScopes': ['INSTANT'], 'resultDescription': 'Pauses robot motion'},
                {'actionType': 'stopPause', 'actionScopes': ['INSTANT'], 'resultDescription': 'Resumes robot motion'},
                {'actionType': 'initPosition', 'actionScopes': ['INSTANT'], 'resultDescription': 'Sets AMCL initial pose'},
                {'actionType': 'stateRequest', 'actionScopes': ['INSTANT'], 'resultDescription': 'Requests immediate state publish'},
                {'actionType': 'factsheetRequest', 'actionScopes': ['INSTANT'], 'resultDescription': 'Requests factsheet publish'},
                {'actionType': 'wait', 'actionScopes': ['NODE'], 'resultDescription': 'Waits at node for durationSec'},
                {'actionType': 'confirmDelivery', 'actionScopes': ['NODE'], 'resultDescription': 'Waits for operator/customer confirmation tap'},
                {'actionType': 'dock', 'actionScopes': ['NODE'], 'resultDescription': 'Marks home/docking completion'},
            ],
        },
        'agvGeometry': {
            'wheelDefinitions': [
                {'type': 'DRIVE', 'isActiveDriven': True, 'isActiveSteered': False,
                 'position': {'x': 0.0, 'y': 0.235, 'theta': 0.0}, 'diameter': 0.14, 'width': 0.05},
                {'type': 'DRIVE', 'isActiveDriven': True, 'isActiveSteered': False,
                 'position': {'x': 0.0, 'y': -0.235, 'theta': 0.0}, 'diameter': 0.14, 'width': 0.05},
            ],
            'envelopes2d': [
                {
                    'set': 'default',
                    'polygonPoints': [
                        {'x': 0.183, 'y': 0.295},
                        {'x': 0.183, 'y': -0.295},
                        {'x': -0.167, 'y': -0.295},
                        {'x': -0.167, 'y': 0.295},
                    ],
                }
            ],
        },
    })
    return msg


def validate_order(order: Dict[str, Any]) -> Tuple[bool, str]:
    """Validate minimal VDA5050 v2.0.0 Order structure and sequenceIds."""
    if not isinstance(order, dict):
        return False, 'Order payload must be a JSON object'
    for req in ('orderId', 'orderUpdateId', 'nodes', 'edges'):
        if req not in order:
            return False, f'Missing required Order field: {req}'
    if not isinstance(order['orderId'], str) or not order['orderId']:
        return False, 'orderId must be a non-empty string'
    if not isinstance(order['orderUpdateId'], int) or order['orderUpdateId'] < 0:
        return False, 'orderUpdateId must be a non-negative integer'
    nodes = order['nodes']
    edges = order['edges']
    if not isinstance(nodes, list) or not nodes:
        return False, 'Order must contain at least one node'
    if not isinstance(edges, list):
        return False, 'edges must be a list'

    seen_node_ids = set()
    for idx, node in enumerate(nodes):
        for f in ('nodeId', 'sequenceId', 'released'):
            if f not in node:
                return False, f'Node[{idx}] missing required field: {f}'
        if node['sequenceId'] % 2 != 0:
            return False, f'Node {node["nodeId"]} sequenceId must be even per VDA5050'
        pos = node.get('nodePosition')
        if node.get('released') and pos is None:
            return False, f'Released node {node["nodeId"]} must include nodePosition'
        if pos is not None and ('x' not in pos or 'y' not in pos):
            return False, f'Node {node["nodeId"]} nodePosition must include x and y'
        seen_node_ids.add(node['nodeId'])

    for idx, edge in enumerate(edges):
        for f in ('edgeId', 'sequenceId', 'released', 'startNodeId', 'endNodeId'):
            if f not in edge:
                return False, f'Edge[{idx}] missing required field: {f}'
        if edge['sequenceId'] % 2 != 1:
            return False, f'Edge {edge["edgeId"]} sequenceId must be odd per VDA5050'
        if edge['startNodeId'] not in seen_node_ids or edge['endNodeId'] not in seen_node_ids:
            return False, f'Edge {edge["edgeId"]} references unknown start/end node'

    return True, 'ok'


def validate_instant_actions(payload: Dict[str, Any]) -> Tuple[bool, str]:
    if not isinstance(payload, dict):
        return False, 'InstantActions payload must be a JSON object'
    actions = payload.get('actions')
    if not isinstance(actions, list) or not actions:
        return False, 'InstantActions must contain a non-empty actions list'
    for idx, act in enumerate(actions):
        for f in ('actionId', 'actionType', 'blockingType'):
            if f not in act:
                return False, f'InstantAction[{idx}] missing field: {f}'
    return True, 'ok'


def build_instant_action(
    action_type: str,
    parameters: Optional[Dict[str, Any]] = None,
    blocking_type: str = 'NONE',
    manufacturer: str = DEFAULT_MANUFACTURER,
    serial_number: str = DEFAULT_SERIAL,
) -> Dict[str, Any]:
    action_params = [
        {'key': str(k), 'value': v} for k, v in (parameters or {}).items()
    ]
    msg = make_header(manufacturer, serial_number)
    msg['actions'] = [{
        'actionId': f'ia-{uuid.uuid4().hex[:10]}',
        'actionType': action_type,
        'blockingType': blocking_type,
        'actionParameters': action_params,
    }]
    return msg


def build_order_from_waypoints(
    waypoints: List[Dict[str, Any]],
    map_id: str = 'cabin1',
    order_id: Optional[str] = None,
    order_update_id: int = 0,
    edges_meta: Optional[List[Dict[str, Any]]] = None,
    manufacturer: str = DEFAULT_MANUFACTURER,
    serial_number: str = DEFAULT_SERIAL,
) -> Dict[str, Any]:
    """
    Build a compliant VDA5050 v2.0.0 Order from an ordered list of waypoints.
    Waypoints: [{id, x, y, yaw, tolerance_xy?, actions?}, ...]
    """
    if not waypoints:
        raise ValueError('Cannot build VDA5050 order from empty waypoint list')

    oid = order_id or f'ord-{uuid.uuid4().hex[:10]}'
    nodes: List[Dict[str, Any]] = []
    edges: List[Dict[str, Any]] = []

    for i, wp in enumerate(waypoints):
        seq = i * 2
        node_id = str(wp.get('id') or f'node_{i}')
        nodes.append({
            'nodeId': node_id,
            'sequenceId': seq,
            'released': True,
            'nodeDescription': str(wp.get('name') or node_id),
            'nodePosition': {
                'x': round(float(wp['x']), 4),
                'y': round(float(wp['y']), 4),
                'theta': round(float(wp.get('yaw', 0.0)), 4),
                'allowedDeviationXy': float(wp.get('tolerance_xy', 0.25)),
                'allowedDeviationTheta': float(wp.get('tolerance_yaw', 0.35)),
                'mapId': map_id,
            },
            'actions': list(wp.get('actions', [])),
        })

        if i > 0:
            prev_id = str(waypoints[i - 1].get('id') or f'node_{i - 1}')
            em = edges_meta[i - 1] if edges_meta and i - 1 < len(edges_meta) else {}
            edge_obj: Dict[str, Any] = {
                'edgeId': str(em.get('id') or f'{prev_id}->{node_id}'),
                'sequenceId': seq - 1,
                'released': True,
                'startNodeId': prev_id,
                'endNodeId': node_id,
                'actions': [],
            }
            if 'max_speed' in em and em['max_speed'] is not None:
                edge_obj['maxSpeed'] = float(em['max_speed'])
            edges.append(edge_obj)

    msg = make_header(manufacturer, serial_number)
    msg.update({
        'orderId': oid,
        'orderUpdateId': order_update_id,
        'zoneSetId': map_id,
        'nodes': nodes,
        'edges': edges,
    })
    return msg
