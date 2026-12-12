"""Enclose both existing two-sigma ellipsoids without moving the new mean."""
import numpy as np


def contain_shifted(candidate,reference,reference_minus_mean):
    candidate=np.asarray(candidate,dtype=float);reference=np.asarray(reference,dtype=float)
    delta=np.asarray(reference_minus_mean,dtype=float)
    difference=reference-candidate
    eigenvalues,axes=np.linalg.eigh((difference+difference.T)/2)
    result=candidate.copy()
    if eigenvalues[-1]>0:
        result+=(axes*np.maximum(eigenvalues,0.))@axes.T
    if not np.any(delta):return result
    spectrum=np.linalg.eigvalsh((result+result.T)/2)
    if spectrum[0]<=max(0.,spectrum[-1])*1e-12:
        # Singular/ill-conditioned directions must not disappear in a
        # pseudoinverse. A circumscribing ball is conservative in every axis.
        radius=np.sqrt(max(0.,spectrum[-1]))+np.linalg.norm(delta)/2
        return np.eye(len(delta))*radius**2
    whitened_squared=float(delta@np.linalg.solve(result,delta))
    # In the result's whitened coordinates the old two-sigma ellipsoid has
    # radius <=2, shifted by d. Radius 2+d contains every old point as well
    # as every new point. This is a geometric envelope, not an independence
    # assumption or a Gaussian probability claim.
    return result*(1.+.5*np.sqrt(max(0.,whitened_squared)))**2
