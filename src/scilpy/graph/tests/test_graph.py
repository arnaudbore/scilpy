# -*- coding: utf-8 -*-

import os
import tempfile

import numpy as np
import pytest
from scipy.sparse import csr_array

from scilpy.graph.filter import remove_orphan_nodes
from scilpy.graph.io import load_graph, save_graph
from scilpy.graph.reconst import (_get_neighbors, build_sparse_array,
                                  get_lobe_id)
from scilpy.graph.solve import (_get_path, path_is_valid,
                                solve_dijkstra_multiple_paths)


def test_get_lobe_id():
    # Nodes 2k and 2k + 1 belong to lobe k, "up" then "down".
    assert get_lobe_id(0) == (0, 1)
    assert get_lobe_id(1) == (0, -1)
    assert get_lobe_id(4) == (2, 1)
    assert get_lobe_id(5) == (2, -1)


def test_get_neighbors_98_directions():
    # One node per voxel: the center voxel of a 5x5x5 volume sees the 98
    # unique directions of its 5x5x5 neighborhood.
    voxel_to_node = np.arange(125).reshape((5, 5, 5, 1))
    neighbors, directions = _get_neighbors(np.array([2, 2, 2]),
                                           voxel_to_node)
    assert len(neighbors) == 98
    assert len({tuple(d) for d in directions}) == 98
    # Offsets made only of even values repeat an inner direction.
    assert [2, 0, 0] not in directions
    assert [0, 0, 0] not in directions
    assert [1, 0, 0] in directions
    assert [2, 1, 0] in directions


def test_get_neighbors_border():
    # Neighbors outside the volume and empty slots (-1) are skipped.
    voxel_to_node = np.full((5, 5, 5, 2), -1)
    voxel_to_node[1, 0, 0, 0] = 7
    neighbors, directions = _get_neighbors(np.array([0, 0, 0]),
                                           voxel_to_node)
    assert neighbors == [7]
    assert directions == [[1, 0, 0]]


def test_build_sparse_array_rejects_threshold_zero():
    with pytest.raises(ValueError):
        build_sparse_array(np.ones((3, 3, 3), dtype=bool),
                           np.zeros((3, 3, 3, 15)), 'descoteaux07', True,
                           threshold=0, nufo_max=1, max_turn_deg=20)


def test_remove_orphan_nodes():
    # Edges 0 -> 2 and 2 -> 3. Node 1 has no edge and is removed.
    csr = csr_array((np.array([1., 1.]), (np.array([0, 2]),
                                          np.array([2, 3]))), shape=(4, 4))
    node_to_voxel = np.array([[0, 0, 0, 0], [1, 0, 0, 0],
                              [2, 0, 0, 0], [3, 0, 0, 0],
                              [4, 0, 0, 0]])  # Extra row, truncated.
    voxel_to_node = np.full((5, 1, 1, 1), -1)
    voxel_to_node[:4, 0, 0, 0] = [0, 1, 2, 3]

    new_csr, new_n2v, new_v2n = remove_orphan_nodes(csr, node_to_voxel,
                                                    voxel_to_node)

    assert new_csr.shape == (3, 3)
    assert new_csr.nnz == 2
    np.testing.assert_array_equal(new_n2v[:, 0], [0, 2, 3])
    np.testing.assert_array_equal(new_v2n[:, 0, 0, 0], [0, -1, 1, 2, -1])
    # Edges follow the renumbering: 0 -> 1 and 1 -> 2.
    assert new_csr[0, 1] == 1 and new_csr[1, 2] == 1


def test_save_load_graph_round_trip():
    csr = csr_array(np.array([[0., 0.5], [0., 0.]]))
    node_to_voxel = np.array([[0, 0, 0, 0], [1, 0, 0, 0]])
    voxel_to_node = np.array([0, 1]).reshape((2, 1, 1, 1))
    nodes_mask = np.ones((2, 1, 1), dtype=bool)
    affine = np.diag([2., 2., 2., 1.])
    peak_dirs = np.ones((2, 1, 1, 1, 3))

    with tempfile.TemporaryDirectory() as tmp_dir:
        filename = os.path.join(tmp_dir, 'graph.npz')
        save_graph(filename, csr, node_to_voxel, voxel_to_node,
                   nodes_mask, affine, peak_dirs)
        out = load_graph(filename)

    np.testing.assert_array_equal(out[0].toarray(), csr.toarray())
    for expected, loaded in zip([node_to_voxel, voxel_to_node, nodes_mask,
                                 affine, peak_dirs], out[1:]):
        np.testing.assert_array_equal(loaded, expected)


def _line_graph():
    """
    Voxels 0 to 4 along x, one node each. Voxels 0 to 2 are the graph
    region, 3 and 4 are outside. Edges go forward only; the direct edge
    1 -> 3 is more expensive than going through 2.
    """
    rows = np.array([0, 1, 2, 3, 1])
    cols = np.array([1, 2, 3, 4, 3])
    costs = np.array([0.1, 0.1, 0.1, 0.1, 0.5])
    csr = csr_array((costs, (rows, cols)), shape=(5, 5))
    node_to_voxel = np.array([[i, 0, 0, 0] for i in range(5)])
    voxel_to_node = np.arange(5).reshape((5, 1, 1, 1))
    nodes_mask = np.zeros((5, 1, 1), dtype=bool)
    nodes_mask[:3] = True
    exit_mask = ~nodes_mask
    return csr, node_to_voxel, voxel_to_node, nodes_mask, exit_mask


def test_solve_dijkstra_multiple_paths():
    csr, n2v, v2n, nodes_mask, exit_mask = _line_graph()
    paths = solve_dijkstra_multiple_paths(csr, n2v, v2n, nodes_mask,
                                          start_node=0, exit_mask=exit_mask,
                                          nb_paths=2)
    # Both exits are reachable, through the cheapest path 0-1-2.
    assert [0, 1, 2, 3] in paths
    assert [0, 1, 2, 3, 4] in paths
    assert len(paths) == 2


def test_solve_dijkstra_unreachable():
    csr, n2v, v2n, nodes_mask, exit_mask = _line_graph()
    # From the last node, no exit can be reached (edges go forward only,
    # and the start node itself is excluded from the exits).
    exit_mask[4] = False
    paths = solve_dijkstra_multiple_paths(csr, n2v, v2n, nodes_mask,
                                          start_node=4, exit_mask=exit_mask)
    assert paths == []


def test_get_path_no_path():
    predecessors = np.array([-9999, 0, -9999])
    assert _get_path(predecessors, 0, 1) == [0, 1]
    assert _get_path(predecessors, 0, 2) is None


def test_path_is_valid():
    straight = [np.array([i, 0, 0]) for i in range(4)]
    assert path_is_valid(straight)
    # 90 degree turn.
    corner = [np.array([0, 0, 0]), np.array([1, 0, 0]), np.array([1, 1, 0])]
    assert not path_is_valid(corner, max_angle_deg=60)
    assert path_is_valid(corner, max_angle_deg=95)
