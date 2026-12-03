"""Rectify archived track images using only the coplanar floor AprilTags."""

from argparse import ArgumentParser
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter

from physics_study import dump

SCALE = 1000
# Meter coordinates with +Y down the printed board.
SURVEY = np.array([[0,0], [.72,0], [.37,1.0], [.72,1.0]])
RECT = np.array([[0,0], [.72,0], [0,1.0], [.72,1.0]])
ORIGIN_MM = np.array([80,80])
WARP_SIZE = (880,1160)
IDS = (1,2,3,4)


def detect(image):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)
    corners, identities, _ = detector.detectMarkers(image)
    if identities is None:
        return {}
    return {int(i): points.reshape(4,2).astype(float) for i,points in zip(identities[:,0],corners)}


def transform(points, homography):
    xy = np.column_stack((points.reshape(-1,2), np.ones(points.size//2))) @ homography.T
    return (xy[:,:2]/xy[:,2:]).reshape(points.shape)


def measure(corners):
    edges = np.roll(corners,-1,axis=1)-corners
    lengths = np.linalg.norm(edges,axis=2)
    cosine = np.sum(edges*np.roll(edges,-1,axis=1),axis=2)/(lengths*np.roll(lengths,-1,axis=1))
    return lengths, cosine


def fit_floor(image, survey):
    tag = detect(image)
    if any(number not in tag for number in IDS):
        raise ValueError("four floor tags were not detected")
    corners = np.array([tag[number] for number in IDS])
    height,width = image.shape[:2]
    scale = float(max(height,width))
    shift = np.array([width/2,height/2])
    normalized = (corners-shift)/scale
    pixels = normalized.mean(axis=1)
    initial = cv2.getPerspectiveTransform(pixels.astype(np.float32),survey.astype(np.float32))
    initial = (initial/initial[2,2]).ravel()[:8]

    def matrix(params):
        return np.r_[params,1].reshape(3,3)

    def residual(params):
        metric = transform(normalized, matrix(params))
        centers = metric.mean(axis=1)
        lengths, cosines = measure(metric)
        # Tag corners constrain the projective shape. The 72 cm and 100 cm axes set scale.
        # The old approximate position of tag 3 is deliberately excluded from this fit.
        anchor = (centers[[0,1,3]]-survey[[0,1,3]]) / [.010,.015]
        equal = (lengths-lengths.mean())/.0025
        orthogonal = cosines/.05
        return np.r_[anchor.ravel(),equal.ravel(),orthogonal.ravel()]

    fit = least_squares(residual,initial,loss="soft_l1",max_nfev=180)
    if not fit.success:
        raise ValueError("floor geometry fit did not converge")
    result = matrix(fit.x)
    normalizer = np.array([[1/scale,0,-shift[0]/scale],[0,1/scale,-shift[1]/scale],[0,0,1]])
    metric = transform(normalized,result)
    lengths, cosines = measure(metric)
    check = transform(normalized,matrix(initial))
    old_lengths, old_cosines = measure(check)
    return result @ normalizer, {"metre_centers":metric.mean(axis=1).tolist(),
        "tag_sides_mm":(lengths*1000).tolist(),
        "tag_side_cv":float(lengths.std()/lengths.mean()),
        "tag_orthogonality_cos_rms":float(np.sqrt(np.mean(cosines**2))),
        "centers_only_tag_side_cv":float(old_lengths.std()/old_lengths.mean()),
        "centers_only_orthogonality_cos_rms":float(np.sqrt(np.mean(old_cosines**2)))}


def warp(image, matrix):
    px = np.array([[SCALE,0,ORIGIN_MM[0]],[0,SCALE,ORIGIN_MM[1]],[0,0,1]])
    return cv2.warpPerspective(image,px@matrix,WARP_SIZE,borderValue=(255,255,255))


def tape_centerline(gray):
    contrast = cv2.subtract(cv2.GaussianBlur(gray,(0,0),18), gray)
    mask = np.zeros_like(gray)
    mask[180:1040,125:720] = 255*(contrast[180:1040,125:720]>18)
    mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    contours, hierarchy = cv2.findContours(mask,cv2.RETR_CCOMP,cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None:
        raise ValueError("rectified image does not contain a tape contour")
    rings = [(cv2.contourArea(contours[child]),outer,child)
             for outer,(_,_,child,parent) in enumerate(hierarchy[0]) if parent<0 and child>=0]
    if not rings:
        raise ValueError("rectified tape does not contain a large closed loop")
    area,outer,inner = max(rings)
    if area < 50000:
        raise ValueError("rectified tape does not contain a large closed loop")
    inside = np.zeros_like(mask)
    outside = np.zeros_like(mask)
    cv2.drawContours(inside,contours,inner,1,cv2.FILLED)
    cv2.drawContours(outside,contours,outer,1,cv2.FILLED)
    moments = cv2.moments(contours[inner])
    center = np.array([moments["m10"],moments["m01"]])/moments["m00"]
    angles = np.linspace(0,2*np.pi,1440,endpoint=False)
    rays = np.column_stack((np.cos(angles),np.sin(angles)))
    radius = np.arange(0,560,.5)
    pixels = np.rint(center + rays[:,None,:]*radius[None,:,None]).astype(int)
    xx,yy = pixels.transpose(2,0,1)
    xx=np.clip(xx,0,gray.shape[1]-1)
    yy=np.clip(yy,0,gray.shape[0]-1)
    inner_exits=inside[yy,xx]==0
    outer_exits=outside[yy,xx]==0
    if not inner_exits.any(axis=1).all() or not outer_exits.any(axis=1).all():
        raise ValueError("a centerline sampling ray did not cross both tape edges")
    r_inner=radius[np.argmax(inner_exits,axis=1)]
    r_outer=radius[np.argmax(outer_exits,axis=1)]
    curve=center + rays*((r_inner+r_outer)*.5)[:,None]
    curve=savgol_filter(curve,11,2,axis=0,mode="wrap")
    simplified=cv2.approxPolyDP(curve.astype(np.float32),2.0,True).reshape(-1,2)
    forward=np.roll(simplified,-1,axis=0)-simplified
    back=simplified-np.roll(simplified,1,axis=0)
    turn = np.rad2deg(np.arccos(np.clip(np.sum(forward*back,axis=1)/
                              (np.linalg.norm(forward,axis=1)*np.linalg.norm(back,axis=1)),-1,1)))
    corner=simplified[int(np.argmax(turn))]
    cx,cy=corner
    top=curve[(cx-220<curve[:,0])&(curve[:,0]<cx-50)&(abs(curve[:,1]-cy)<35)]
    right=curve[(cy+50<curve[:,1])&(curve[:,1]<cy+260)&(abs(curve[:,0]-cx)<35)]
    if min(len(top),len(right))<5:
        raise ValueError("the two approaches to the sharp corner could not be fitted")
    t_dir,t_anchor=cv2.fitLine(top.astype(np.float32),cv2.DIST_L2,0,.01,.01).ravel().reshape(2,2)
    r_dir,r_anchor=cv2.fitLine(right.astype(np.float32),cv2.DIST_L2,0,.01,.01).ravel().reshape(2,2)
    corner=t_anchor + t_dir*np.linalg.solve(np.column_stack((t_dir,-r_dir)),r_anchor-t_anchor)[0]
    angle=float(np.rad2deg(np.arccos(np.clip(
        np.sign(t_dir[0])*np.sign(r_dir[1])*(t_dir@r_dir),-1,1))))
    # Align the lap gate to the midpoint of the unbroken right-side straight.
    start=np.argmin(np.linalg.norm(curve-[655,552],axis=1))
    curve=np.roll(curve,-start,axis=0)
    clipped=np.flatnonzero(np.linalg.norm(curve-corner,axis=1)<24)
    if len(clipped)==0 or np.any(np.diff(clipped)!=1):
        raise ValueError("the sharp corner neighborhood is not contiguous")
    curve=np.vstack((curve[:clipped[0]],corner,curve[clipped[-1]+1:]))
    full=np.vstack((curve,curve[0]))
    chain=np.r_[0,np.linalg.norm(np.diff(full,axis=0),axis=1).cumsum()]
    curve_index=int(np.argmin(np.linalg.norm(full-corner,axis=1)))
    corner_at=chain[curve_index]
    distances=np.r_[np.linspace(0,corner_at,max(2,round(corner_at/75)+1))[:-1],
                    np.linspace(corner_at,chain[-1],max(2,round((chain[-1]-corner_at)/75)+1))]
    coarse=np.column_stack([np.interp(distances,chain,full[:,i]) for i in (0,1)])
    width=(cv2.contourArea(contours[outer])-area)/chain[-1]
    return {"centerline_xy_m":((coarse-ORIGIN_MM)/SCALE).tolist(),
            "dense_xy_m":((full-ORIGIN_MM)/SCALE).tolist(),
            "lap_length_m":float(chain[-1]/SCALE),
            "sim_polyline_length_m":float(np.linalg.norm(np.diff(coarse,axis=0),axis=1).sum()/SCALE),
            "extent_mm":np.ptp(curve,axis=0).tolist(),
            "corner_xy_m":((corner-ORIGIN_MM)/SCALE).tolist(),
            "corner_turn_deg":angle, "tape_width_mm":float(width)}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--video", required=True, type=Path)
    parser.add_argument("--photo", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    clip = cv2.VideoCapture(str(args.video))
    duration = clip.get(cv2.CAP_PROP_FRAME_COUNT)/clip.get(cv2.CAP_PROP_FPS)
    recovered = []
    stats = []
    for second in np.linspace(3,duration-2,15):
        clip.set(cv2.CAP_PROP_POS_MSEC,float(second)*1000)
        ok, image = clip.read()
        if not ok:
            continue
        try:
            matrix, data = fit_floor(image,SURVEY)
        except ValueError:
            continue
        stats.append({"time_s":float(second),"homography":matrix.tolist(),**data})
        recovered.append(cv2.cvtColor(warp(image,matrix),cv2.COLOR_BGR2GRAY))
    clip.release()
    if len(recovered)<5:
        raise ValueError("fewer than five ground-calibrated frames")
    composite=np.median(recovered,axis=0).astype(np.uint8)
    cv2.imwrite(str(args.output/"video-rectified.png"),composite)
    dump(args.output/"track.json",tape_centerline(composite))
    photo = cv2.imdecode(np.frombuffer(args.photo.read_bytes(),np.uint8),cv2.IMREAD_COLOR)
    matrix, check = fit_floor(photo,RECT)
    check["homography"]=matrix.tolist()
    cv2.imwrite(str(args.output/"photo-rectified.png"),warp(photo,matrix))
    dump(args.output/"floor-fit.json",{"video_frames":stats,"photo_check":check})


if __name__=="__main__":
    main()
