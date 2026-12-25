import json
from pathlib import Path
import tempfile

from amr_fleet.hybrid_graph import (
    compile_mission_to_vda5050_order,
    dijkstra_path,
    load_graph,
    plan_hybrid_route,
    save_graph,
    to_nav2_route_geojson,
)
from amr_fleet.vda5050 import (
    build_connection,
    build_factsheet,
    build_instant_action,
    validate_instant_actions,
    validate_order,
)


def test_vda5050_builders_and_validators():
    conn = build_connection('ONLINE')
    assert conn['connectionState'] == 'ONLINE'
    fact = build_factsheet()
    assert fact['typeSpecification']['agvKinematic'] == 'DIFF'

    ia = build_instant_action('cancelOrder')
    ok, reason = validate_instant_actions(ia)
    assert ok, reason


def test_hybrid_graph_route_and_mission_compilation():
    graph = load_graph('cabin1')
    assert len(graph['nodes']) >= 4

    # Route from near dock (0, 0) to Room 2 should traverse corridor_main -> room_2
    nodes, edges, dist = plan_hybrid_route(graph, 0.05, 0.02, 'room_2')
    ids = [n['id'] for n in nodes]
    assert ids[-1] == 'room_2'
    assert 'corridor_main' in ids
    assert dist > 0.0
    assert len(edges) == len(nodes) - 1

    # Multi-stop round trip: Room 2 (confirmDelivery) -> Home Dock
    order, summary = compile_mission_to_vda5050_order(
        graph,
        0.0,
        0.0,
        [{'target': 'room_2', 'action': 'confirmDelivery'}, {'target': 'dock'}],
    )
    ok, reason = validate_order(order)
    assert ok, reason
    assert summary['stops'] == ['room_2', 'dock']
    # Confirm delivery action attached to Room 2 node
    r2_nodes = [n for n in order['nodes'] if n['nodeId'] == 'room_2']
    assert len(r2_nodes) == 1
    assert r2_nodes[0]['actions'][0]['actionType'] == 'confirmDelivery'


def test_graph_save_reload_and_geojson_export():
    graph = load_graph('roomtest')
    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        save_graph(graph, user_dir=tmp_dir)
        reloaded = load_graph('roomtest', user_dir=tmp_dir)
        assert len(reloaded['nodes']) == len(graph['nodes'])

    res = dijkstra_path(graph, 'dock', 'room_2')
    assert res is not None
    node_seq, edge_seq, _ = res
    assert [n['id'] for n in node_seq] == ['dock', 'hallway', 'room_2']
    assert len(edge_seq) == 2

    geo = to_nav2_route_geojson(graph)
    assert geo['type'] == 'FeatureCollection'
    assert len(geo['features']) > len(graph['nodes'])
