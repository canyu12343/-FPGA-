"""Learn the quantized subpixel residual from visible support in this pair only."""
import numpy as np


def correct_height(disp, valid, rays, interior, n, b, height, fb, dcx):
    # Plane offset b is measured along the unit normal. Estimate the periodic
    # matcher bias versus *sensor* disparity, before the principal point shift.
    pred = (rays @ (-n)) * (fb/b)
    residual = disp-pred
    support = valid & (pred>1) & (np.abs(residual)<.16) & ~interior
    y,x = np.nonzero(support)
    if len(y)<4000:
        return height, {"reason":"sparse_support"}
    step = max(1,len(y)//50000)
    y,x = y[::step],x[::step]
    phase = (pred[y,x]+dcx)%1
    obs = residual[y,x]
    # Estimate from independent spatial cells and require cross-validation.
    half = ((x//32+y//32)%2).astype(bool)
    def basis(p):
        a = 2*np.pi*p
        return np.column_stack([np.sin(a),np.cos(a),np.sin(2*a),np.cos(2*a)])
    mat=basis(phase)
    models=[]
    for train in (half,~half):
        if np.histogram(phase[train],bins=16,range=(0,1))[0].min()<32:
            return height, {"reason":"phase_coverage"}
        A=mat[train]
        z=obs[train]
        beta=np.zeros(4)
        for _ in range(4):
            wt=np.minimum(1.,.03/np.maximum(abs(z-A@beta),1e-6))
            beta=np.linalg.solve((A.T*wt)@A+np.eye(4)*.1, A.T@(wt*z))
        q=obs[~train]
        e=abs(q-mat[~train]@beta)
        if np.mean(np.minimum(e,.08))>=np.mean(np.minimum(abs(q),.08))*.998:
            return height, {"reason":"no_heldout_gain"}
        models.append(beta)
    if np.linalg.norm(models[0]-models[1])>.006:
        return height, {"reason":"unstable_phase"}
    beta=np.mean(models,axis=0)
    # Top bias relative to the fitted desk, sampled on an eroded foreground.
    ref=pred[interior]
    measured=disp[interior]
    if len(ref)<80:
        return height, {"reason":"sparse_top"}
    expected=ref*b/(b-height)
    correction=basis(expected+dcx)@beta
    local=b*(1-ref/np.maximum(measured-correction,.25))
    uncorrected=b*(1-ref/np.maximum(measured,.25))
    # Apply only the paired difference, preserving the original weighted fit.
    delta=float(np.median(local-uncorrected))
    if abs(delta)>.05*height or np.max(abs(correction))>.035:
        return height, {"reason":"excessive_shift"}
    return float(height+delta),dict(reason="cross_validated",delta_mm=delta,beta=beta.tolist())

