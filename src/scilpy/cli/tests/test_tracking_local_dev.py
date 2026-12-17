#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import tempfile
import json

import nibabel as nib
import numpy as np
from dipy.io.streamline import load_tractogram

from scilpy import SCILPY_HOME
from scilpy.io.fetcher import fetch_data, get_testing_files_dict

# If they already exist, this only takes 5 seconds (check md5sum)
fetch_data(get_testing_files_dict(), keys=['tracking.zip'])
fetch_data(get_testing_files_dict(), keys=['fibercup.zip'])

tmp_dir = tempfile.TemporaryDirectory()


def test_help_option(script_runner):
    ret = script_runner.run(['scil_tracking_local_dev',
                            '--help'])
    assert ret.success


def test_execution_tracking_fodf(script_runner, monkeypatch):
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    in_fodf = os.path.join(SCILPY_HOME, 'tracking',
                           'fodf.nii.gz')
    in_mask = os.path.join(SCILPY_HOME, 'tracking',
                           'seeding_mask.nii.gz')
    ret = script_runner.run(['scil_tracking_local_dev', in_mask, in_mask,
                             '--in_odf', in_fodf, 'local_prob.trk',
                             '--nt', '10',
                             '--compress', '0.1', '--sh_basis', 'descoteaux07',
                             '--min_length', '20', '--max_length', '200',
                             '--save_seeds', '--rng_seed', '0',
                             '--sub_sphere', '2',
                             '--rk_order', '4'])
    assert ret.success


def test_execution_tracking_rap(script_runner, monkeypatch):
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    in_fodf = os.path.join(SCILPY_HOME, 'tracking',
                           'fodf.nii.gz')
    in_mask = os.path.join(SCILPY_HOME, 'tracking',
                           'seeding_mask.nii.gz')

    in_rap_mask = os.path.join(SCILPY_HOME, 'tracking',
                               'seeding_mask.nii.gz')
    ret = script_runner.run(['scil_tracking_local_dev',
                             in_mask, in_mask, 'local_prob_rap.trk',
                             '--in_odf', in_fodf,
                             '--nt', '10',
                             '--compress', '0.1', '--sh_basis', 'descoteaux07',
                             '--min_length', '20', '--max_length', '200',
                             '--save_seeds', '--rng_seed', '0',
                             '--sub_sphere', '2',
                             '--rk_order', '1',
                             '--rap_mask', in_rap_mask,
                             '--rap_method', "continue"])
    assert ret.success


def test_execution_tracking_fodf_custom_seeds(script_runner, monkeypatch):
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    in_fodf = os.path.join(SCILPY_HOME, 'tracking',
                           'fodf.nii.gz')
    in_mask = os.path.join(SCILPY_HOME, 'tracking',
                           'seeding_mask.nii.gz')
    in_custom_seeds = 'custom_seeds.npy'

    custom_seeds = [[1., 1., 1.], [2., 2., 2.], [3., 3., 3.]]
    np.save(in_custom_seeds, custom_seeds)

    ret = script_runner.run(['scil_tracking_local_dev',
                             in_mask, in_mask, 'local_prob2.trk',
                             '--in_odf', in_fodf,
                             '--in_custom_seeds', in_custom_seeds,
                             '--compress', '0.1', '--sh_basis', 'descoteaux07',
                             '--min_length', '20', '--max_length', '200',
                             '--save_seeds', '--rng_seed', '0',
                             '--sub_sphere', '2',
                             '--rk_order', '4'])
    assert ret.success


def test_execution_tracking_global_sf_threshold(script_runner, monkeypatch):
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    in_fodf = os.path.join(SCILPY_HOME, 'tracking', 'fodf.nii.gz')
    in_mask = os.path.join(SCILPY_HOME, 'tracking', 'seeding_mask.nii.gz')

    # Test with relative threshold
    ret = script_runner.run(['scil_tracking_local_dev', in_mask, in_mask,
                             'local_prob_sf.trk', '--in_odf', in_fodf,
                             '--nt', '10', '--global_sf_rel_thr', '0.1',
                             '--sh_basis', 'descoteaux07'])
    assert ret.success


def _write_hybrid_policies(graph_first=False):
    """Write a RAP policy file with an ODF label (1) and a graph label (2)."""
    odf_cfg = {
        "propagator": "odf",
        "filename": os.path.join(SCILPY_HOME, 'fibercup', 'fODFs.nii.gz'),
        "sh_basis": "descoteaux07_legacy",
        "algo": "det",
        "theta": 20,
        "step_size": 0.5
    }
    graph_cfg = {
        "propagator": "graph",
        "filename": os.path.join(SCILPY_HOME, 'fibercup', 'graph.npz')
    }
    methods = {"2": graph_cfg, "1": odf_cfg} if graph_first \
        else {"1": odf_cfg, "2": graph_cfg}

    in_rap_policies = os.path.join(tmp_dir.name, 'rap_policies.json')
    with open(in_rap_policies, "w") as f:
        json.dump({"methods": methods}, f, indent=4)
    return in_rap_policies


def _run_hybrid(script_runner, in_seed_mask, out_name, graph_first=False):
    in_wm_mask = os.path.join(SCILPY_HOME, 'fibercup', 'wm.nii.gz')
    in_rap_labels = os.path.join(SCILPY_HOME, 'fibercup', 'hotspots.nii.gz')
    in_rap_policies = _write_hybrid_policies(graph_first)
    return script_runner.run(['scil_tracking_local_dev', in_seed_mask,
                              in_wm_mask, out_name,
                              '--rap_params', in_rap_policies,
                              '--rap_labels', in_rap_labels,
                              '--rap_method', 'switch', '--nt', '10',
                              '--rng_seed', '0', '-f'])


def test_execution_tracking_hybrid_graph(script_runner, monkeypatch):
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    in_seed_mask = os.path.join(SCILPY_HOME, 'fibercup', 'hybrid_seeds.nii.gz')

    ret = _run_hybrid(script_runner, in_seed_mask, 'hybrid_tracking.trk')
    assert ret.success

    # Loading checks the bounding box: graph paths must stay in the volume.
    sft = load_tractogram('hybrid_tracking.trk', 'same')
    assert len(sft) > 0


def test_execution_tracking_hybrid_graph_label_order(script_runner,
                                                     monkeypatch):
    # The graph label comes first in the JSON: the base propagator must
    # still be the ODF one.
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    in_seed_mask = os.path.join(SCILPY_HOME, 'fibercup', 'hybrid_seeds.nii.gz')

    ret = _run_hybrid(script_runner, in_seed_mask,
                      'hybrid_tracking_graph_first.trk', graph_first=True)
    assert ret.success


def test_execution_tracking_hybrid_seeds_in_graph(script_runner,
                                                  monkeypatch):
    # Seeds inside the graph region start on nodes that are not on its
    # border: their paths are computed on demand.
    monkeypatch.chdir(os.path.expanduser(tmp_dir.name))
    labels = nib.load(os.path.join(SCILPY_HOME, 'fibercup',
                                   'hotspots.nii.gz'))
    seeds = (labels.get_fdata() == 2).astype(np.uint8)
    in_seed_mask = os.path.join(tmp_dir.name, 'seeds_in_graph.nii.gz')
    nib.save(nib.Nifti1Image(seeds, labels.affine), in_seed_mask)

    ret = _run_hybrid(script_runner, in_seed_mask,
                      'hybrid_tracking_seeds_in_graph.trk')
    assert ret.success
    load_tractogram('hybrid_tracking_seeds_in_graph.trk', 'same')
