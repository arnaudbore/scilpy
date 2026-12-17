#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import tempfile

import numpy as np

from scilpy import SCILPY_HOME
from scilpy.graph.io import load_graph
from scilpy.io.fetcher import fetch_data, get_testing_files_dict

# If they already exist, this only takes 5 seconds (check md5sum)
fetch_data(get_testing_files_dict(), keys=['fibercup.zip'])
tmp_dir = tempfile.TemporaryDirectory()

in_wm = os.path.join(SCILPY_HOME, 'fibercup', 'wm.nii.gz')
in_fodf = os.path.join(SCILPY_HOME, 'fibercup', 'fODFs.nii.gz')
in_labels = os.path.join(SCILPY_HOME, 'fibercup', 'hotspots.nii.gz')


def test_help_option(script_runner):
    ret = script_runner.run(['scil_graph_build', '-h'])
    assert ret.success


def test_execution_normal(script_runner, monkeypatch):
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    ret = script_runner.run(['scil_graph_build', in_labels, '2', in_fodf,
                             'graph.npz', '--wm_mask', in_wm,
                             '--out_graph_mask', 'graph_mask.nii.gz', '-f'])
    assert ret.success
    assert os.path.exists('graph_mask.nii.gz')

    csr, node_to_voxel, voxel_to_node, nodes_mask, _, peak_dirs = \
        load_graph('graph.npz')
    assert csr.nnz > 0
    # Every node of the graph maps to a voxel, and back to itself.
    assert node_to_voxel.shape == (csr.shape[0], 4)
    x, y, z, d = node_to_voxel.T
    np.testing.assert_array_equal(voxel_to_node[x, y, z, d],
                                  np.arange(csr.shape[0]))
    # Edges are costs, normalized to at most 1.
    assert np.all(csr.data > 0) and csr.data.max() <= 1
    assert peak_dirs.shape[:3] == nodes_mask.shape


def test_execution_threshold_zero(script_runner, monkeypatch):
    # A weight of 0 would give an infinite cost: refused.
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    ret = script_runner.run(['scil_graph_build', in_labels, '2', in_fodf,
                             'graph_t0.npz', '--threshold', '0'])
    assert not ret.success
    assert not os.path.exists('graph_t0.npz')


def test_missing_args(script_runner, monkeypatch):
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    ret = script_runner.run(['scil_graph_build', 'graph_missing.npz'])
    assert not ret.success
    assert not os.path.exists('graph_missing.npz')
