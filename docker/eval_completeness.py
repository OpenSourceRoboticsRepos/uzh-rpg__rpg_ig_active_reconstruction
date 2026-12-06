#!/usr/bin/env python3
"""Surface-coverage evaluator for the flying_gazebo_stereo_cam bunny example.

Subscribes to /world/occupied_cells_vis_array (published by octomap_world_representation after
every inserted point cloud, i.e. once per view) and, for each update, computes
  coverage_8mm = fraction of ground-truth bunny surface points (mesh vertices, scaled as in world.sdf)
             within 8 mm (the paper's registration distance d_reg) of an occupied voxel centre,
  coverage_tol = same with TOL = 1.5 voxels (15 mm),
  object_voxels = occupied voxels within TOL of the ground-truth surface,
  total_voxels  = all occupied voxels (incl. ground plane / stereo noise in the bounding box).
Writes one CSV row per view to --out.
"""
import argparse, re, sys, time
import numpy as np
from scipy.spatial import cKDTree
import rospy
from visualization_msgs.msg import MarkerArray

ap = argparse.ArgumentParser()
ap.add_argument('--mesh', required=True)
ap.add_argument('--scale', type=float, default=0.735095)  # world.sdf <scale>
ap.add_argument('--res', type=float, default=0.01)        # octomap resolution_m
ap.add_argument('--tol_vox', type=float, default=1.5)
ap.add_argument('--dreg', type=float, default=0.008)  # paper: d_reg = 8 mm
ap.add_argument('--zmin', type=float, default=0.025)      # ignore GT points touching the ground plane
ap.add_argument('--out', required=True)
ap.add_argument('--label', default='')
args, _ = ap.parse_known_args(rospy.myargv()[1:])

s = open(args.mesh).read()
m = re.search(r'<float_array id="shape0-lib-positions-array"[^>]*>([^<]*)<', s)
gt = np.array(m.group(1).split(), float).reshape(-1, 3) * args.scale
gt = np.unique(np.round(gt / (args.res / 4)), axis=0) * (args.res / 4)
gt = gt[gt[:, 2] > args.zmin]
gt_tree = cKDTree(gt)
tol = args.tol_vox * args.res
print('[eval] ground truth: %d surface points, bbox %s .. %s' % (len(gt), gt.min(0).round(3), gt.max(0).round(3)), flush=True)

fout = open(args.out, 'w')
fout.write('view,coverage_8mm,coverage_tol,object_voxels,total_voxels,wall_time\n')
state = {'n': 0, 't0': time.time()}


def expand(marker):
    pts = np.array([[p.x, p.y, p.z] for p in marker.points])
    if len(pts) == 0:
        return pts
    k = int(round(marker.scale.x / args.res))
    if k <= 1:
        return pts
    off = (np.arange(k) - (k - 1) / 2.0) * args.res
    g = np.stack(np.meshgrid(off, off, off, indexing='ij'), -1).reshape(-1, 3)
    return (pts[:, None, :] + g[None]).reshape(-1, 3)


def cb(msg):
    vox = [expand(mk) for mk in msg.markers if mk.action == 0 and mk.points]
    vox = np.concatenate(vox) if vox else np.zeros((0, 3))
    state['n'] += 1
    if len(vox):
        d, _ = cKDTree(vox).query(gt, distance_upper_bound=tol)
        cov = float(np.mean(np.isfinite(d)))
        cov8 = float(np.mean(d <= args.dreg))
        d2, _ = gt_tree.query(vox, distance_upper_bound=tol)
        obj = int(np.sum(np.isfinite(d2)))
    else:
        cov8, cov, obj = 0.0, 0.0, 0
    line = '%d,%.4f,%.4f,%d,%d,%.1f' % (state['n'], cov8, cov, obj, len(vox), time.time() - state['t0'])
    fout.write(line + '\n'); fout.flush()
    print('[eval] %s view %2d: coverage %.1f%% (8 mm) %.1f%% (15 mm)  object voxels %d  total occupied %d' %
          (args.label, state['n'], 100 * cov8, 100 * cov, obj, len(vox)), flush=True)


rospy.init_node('completeness_eval', anonymous=True)
rospy.Subscriber('/world/occupied_cells_vis_array', MarkerArray, cb, queue_size=10)
rospy.spin()
