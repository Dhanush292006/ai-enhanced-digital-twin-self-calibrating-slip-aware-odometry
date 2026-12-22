#!/usr/bin/env python3
"""Deterministic metric-PnP and camera/base transform checks."""
import math
import cv2
import numpy as np

from research_estimation.visual_odometry_core import (
    VisualOdometryCore, base_camera_transform, estimate_pnp)


def main():
    rng=np.random.default_rng(23)
    camera=np.array([[520.0,0.0,320.0],[0.0,520.0,240.0],[0.0,0.0,1.0]])
    points=np.column_stack((rng.uniform(-1.0,1.0,80),
                            rng.uniform(-0.7,0.7,80),
                            rng.uniform(3.0,6.0,80))).astype(np.float64)
    rvec=np.array([0.004,-0.012,0.006],dtype=float)
    tvec=np.array([-0.04,0.005,0.01],dtype=float)
    projected0,_=cv2.projectPoints(points,np.zeros(3),np.zeros(3),camera,None)
    projected1,_=cv2.projectPoints(points,rvec,tvec,camera,None)
    depth=np.zeros((480,640),dtype=np.float32)
    for point,pixel in zip(points,projected0.reshape(-1,2)):
        u,v=np.rint(pixel).astype(int)
        if 0<=u<640 and 0<=v<480: depth[v,u]=point[2]
    result=estimate_pnp(projected0.reshape(-1,2),projected1.reshape(-1,2),depth,camera)
    assert result is not None and result['inliers']>=70,result
    assert np.linalg.norm(result['translation_prev_to_current_m']-tvec)<0.02,result
    assert result['reprojection_rmse_px']<0.5,result

    tbc=base_camera_transform()
    assert np.allclose(tbc@np.linalg.inv(tbc),np.eye(4),atol=1e-10)
    core=VisualOdometryCore()
    motion={'rotation_prev_to_current':np.eye(3),
            'translation_prev_to_current_m':np.array([0.0,0.0,-0.1])}
    pose=core.update(motion,1.0)
    assert abs(pose['x']-0.1)<1e-9 and abs(pose['y'])<1e-9,pose
    print('RGB-D VO core checks passed: metric PnP, reprojection, camera extrinsics, forward pose integration')


if __name__=='__main__':
    main()
