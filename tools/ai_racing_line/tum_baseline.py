#!/usr/bin/env python3
"""Classical baseline: the TUM minimum-curvature racing line (Heilmeier et al. 2019, "Minimum curvature trajectory
planning and control for an autonomous race car", the method most F1TENTH teams use), via TUM's own published
package `trajectory_planning_helpers` (pip install trajectory-planning-helpers quadprog).

Same corridor rules as the GA: >= 0.45 m from walls (specks removed), <= 0.6 m from the driven lap.
TUM's QP (opt_min_curv) moves every reference point along its normal to minimise the summed squared curvature,
using a LINEARISED curvature. On this track the corners are tight (R ~ 0.8 m) next to a 0.6 m corridor, so one QP
from the driven lap has a large linearisation error (its own result reaches |kappa| 2.7 1/m vs the 1.065 bound).
TUM fixes that by re-linearising (iqp_handler); their iqp_handler drifted outside this asymmetric corridor here
(tried 12 Dec), so the same idea is done explicitly: re-reference on the last solution, rebuild the corridor along
the NEW normals with the ORIGINAL rules (track.track_from_xy, anchor = driven lap), solve again. Undamped, the
iterations oscillated between two lines (lap 9.95-10.2 s in scenario C, 40 iterations); moving HALF way to each
QP solution (DAMP 0.5) converges in ~12 iterations (max move < 1 mm) to one line, used here.
TUM takes one curvature bound: the tighter side (right, 1.065 1/m = 85 % of the 0.315 rad lock, wheelbase 0.26).
"""
import numpy as np

import trajectory_planning_helpers as tph

from track import track_from_xy

STEP = 0.1         # m between QP points (~230 points on 23 m; 0.25 / 0.5 m tried: coarser = worse)
ITERS = 30
DAMP = 0.5


def _qp(tr, kappa_bound, step):
    k = max(1, int(round(step / tr.ds)))
    idx = np.arange(0, tr.n, k)
    ref = tr.ref[idx]
    coeffs_x, coeffs_y, A, normvec = tph.calc_splines.calc_splines(path=np.vstack([ref, ref[:1]]))
    left = float(np.mean(np.sum(normvec * tr.nrm[idx], axis=1))) > 0     # TUM normals point right here
    lo, hi = tr.lo[idx], tr.hi[idx]
    w_right, w_left = (hi, -lo) if left else (-lo, hi)
    reftrack = np.column_stack([ref, np.maximum(w_right, 0), np.maximum(w_left, 0)])
    alpha = tph.opt_min_curv.opt_min_curv(reftrack=reftrack, normvectors=normvec, A=A, kappa_bound=kappa_bound,
                                          w_veh=0.0, closed=True)[0]
    return ref + alpha[:, None] * normvec, float(np.max(np.abs(alpha)))


def tum_min_curv(track, kappa_bound, step=STEP, iters=ITERS, damp=DAMP, log=None):
    """-> (P line points (m, 2), history of max |alpha| per iteration)."""
    anchor = track.ref
    tr = track
    hist = []
    P = None
    for it in range(iters):
        Q, amax = _qp(tr, kappa_bound, step)
        R = tr.ref[np.arange(0, tr.n, max(1, int(round(step / tr.ds))))]
        P = R + damp * (Q - R)
        hist.append(amax)
        if log:
            log(f'  TUM QP iteration {it}: max move {amax:.3f} m')
        tr = track_from_xy(track.gm, P[:, 0], P[:, 1], track.ds, track.clear_m, track.max_dev, anchor=anchor)
        if amax < 0.001:
            break
    return P, hist
