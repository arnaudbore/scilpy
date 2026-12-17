#! /usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Build a graph of fODF lobes in a region, for graph (hybrid) tracking with
scil_tracking_local_dev.

The region is given as a label in a map (typically a NUFO map or a map of
crossing "hotspots"): every voxel where the map equals in_nufo_label becomes
part of the graph. The label value is also used as the maximum number of
fODF lobes fitted per voxel.

How the graph is built:
    - The fODFs are fitted with Bingham distributions, one per lobe, in the
      region and in a 2-voxel ring around it.
    - Each lobe gives two nodes, one per orientation ("up" and "down"), so
      that the graph is directed and paths cannot turn back.
    - Each node of the region is connected to the nodes of its 5x5x5
      neighborhood (98 unique directions). An edge is kept only if the step
      goes forward for both lobes, if the turning angle between them is
      below --max_turn_angle (allowed to grow with the step length), and if
      its weight is above --threshold. The weight is the fraction of both
      lobes inside a cone around the step, multiplied by the WM probability
      of both voxels if --wm_mask is given.
    - Edges store a cost of 1 / weight, normalized to at most 1: a lower
      cost means a more likely connection, so that shortest paths follow
      plausible fibers. Nodes without any edge are removed.

The output .npz file contains the sparse adjacency matrix (csr_data,
csr_indices, csr_indptr, csr_shape), the mappings between nodes and voxels
(node_to_voxel, voxel_to_node), the region (nodes_mask), its affine and the
peak direction of each lobe (peak_dirs).

To track with the graph, give it as the "filename" of a label using the
"graph" propagator in the --rap_params file of scil_tracking_local_dev, with
--rap_labels on the same grid as in_nufo_map.

Building the graph takes time: it grows with the number of voxels in the
region times the number of lobes squared. Keep the region small.

Example:
>> scil_graph_build nufo.nii.gz 2 fodf.nii.gz graph.npz --wm_mask wm.nii.gz

-------------------------------------------------------------------------------
Reference:
[1] Iturria-Medina et al. Characterizing brain anatomical connections using
    diffusion weighted MRI and graph theory, Neuroimage, 2007.
[2] Sotiropoulos et al. Brain tractography using Q-ball imaging and graph
    theory: Improved connectivities through fibre crossings via a model-based
    approach, Neuroimage, 2009.
-------------------------------------------------------------------------------
"""

import argparse
import logging

import nibabel as nib
import numpy as np

from scilpy.graph.filter import remove_orphan_nodes
from scilpy.graph.io import save_graph
from scilpy.graph.reconst import build_sparse_array
from scilpy.io.image import get_data_as_mask
from scilpy.io.utils import (add_overwrite_arg, add_sh_basis_args,
                             add_verbose_arg, assert_headers_compatible,
                             assert_inputs_exist, assert_outputs_exist,
                             parse_sh_basis_arg)
from scilpy.version import version_string


def _build_arg_parser():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawTextHelpFormatter,
                                epilog=version_string)
    p.add_argument("in_nufo_map",
                   help="Input NUFO or label map (.nii.gz).")
    p.add_argument("in_nufo_label", type=int,
                   help="Label of the graph region in in_nufo_map. Also used "
                        "as the maximum\nnumber of fODF lobes per voxel.")
    p.add_argument("in_fodfs",
                   help="Input fODFs image (.nii.gz).")
    p.add_argument("out_graph",
                   help="Output graph file (.npz).")

    p.add_argument("--max_turn_angle", default=20.0, type=float,
                   help="Maximum angle, in degrees, tolerated between the "
                        "peak directions of\ntwo connected nodes, for a step "
                        "of one voxel. [%(default)s]")
    p.add_argument("--wm_mask",
                   help="White matter mask (.nii.gz). Edges touching a voxel "
                        "outside the mask\nare removed.")
    p.add_argument("--out_graph_mask",
                   help="Output mask of the graph region (.nii.gz).")
    p.add_argument("--threshold", default=1e-6, type=float,
                   help="Remove edges with a weight below this threshold. "
                        "Weights are\nbetween 0 and 1; must be > 0. "
                        "[%(default)s]")

    add_sh_basis_args(p)
    add_verbose_arg(p)
    add_overwrite_arg(p)

    return p


def main():
    parser = _build_arg_parser()
    args = parser.parse_args()
    logging.getLogger().setLevel(logging.getLevelName(args.verbose))

    assert_inputs_exist(parser, [args.in_nufo_map, args.in_fodfs],
                        optional=args.wm_mask)
    assert_outputs_exist(parser, args, args.out_graph,
                         optional=args.out_graph_mask)
    assert_headers_compatible(parser, [args.in_nufo_map, args.in_fodfs],
                              optional=args.wm_mask)

    if args.threshold <= 0:
        parser.error("--threshold must be > 0 (edge costs are 1 / weight).")
    if args.in_nufo_label < 1:
        parser.error("in_nufo_label must be >= 1.")

    sh_basis, is_legacy = parse_sh_basis_arg(args)

    nufo_map = nib.load(args.in_nufo_map)
    sh = nib.load(args.in_fodfs).get_fdata(dtype=np.float32)

    wm_mask = None
    if args.wm_mask:
        wm_mask = get_data_as_mask(nib.load(args.wm_mask))

    nodes_mask = nufo_map.get_fdata() == args.in_nufo_label
    if not np.any(nodes_mask):
        parser.error("No voxel has the label {} in {}."
                     .format(args.in_nufo_label, args.in_nufo_map))
    affine = nufo_map.affine

    logging.info("Building the graph on {} voxels.".format(nodes_mask.sum()))
    csr, node_to_voxel, voxel_to_node, peak_dirs = build_sparse_array(
        nodes_mask, sh, sh_basis=sh_basis, is_legacy=is_legacy,
        threshold=args.threshold, nufo_max=args.in_nufo_label,
        max_turn_deg=args.max_turn_angle, wm_mask=wm_mask)

    csr, node_to_voxel, voxel_to_node = remove_orphan_nodes(
        csr, node_to_voxel, voxel_to_node)
    logging.info("Graph with {} nodes and {} edges."
                 .format(csr.shape[0], csr.nnz))

    save_graph(args.out_graph, csr, node_to_voxel,
               voxel_to_node, nodes_mask, affine, peak_dirs)

    if args.out_graph_mask is not None:
        nib.save(nib.Nifti1Image(nodes_mask.astype(np.uint8), affine),
                 args.out_graph_mask)


if __name__ == "__main__":
    main()
