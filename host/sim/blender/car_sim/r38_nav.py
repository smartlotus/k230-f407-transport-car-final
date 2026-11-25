"""Full-round navigator using R37 landmark corrections and a Yahboom/F407 sensor loop."""

from dataclasses import asdict
import math

import bpy

from build_scene import shoot
from mission_nav import TICK_S
from r35_nav import SensorNavigator
from route_control import BodyPose, angle_delta

CAMERA_PERIOD = 5
POSITION_CORRECTION_M = .0016
HEADING_CORRECTION_RAD = .0020
MAX_WHEEL_UNCERTAINTY_M = .035


def rotated(x,y,angle):
    c,s=math.cos(angle),math.sin(angle)
    return c*x-s*y,s*x+c*y


def bound(a,b,radius):
    scale=min(1.,radius/max(1e-9,math.hypot(a,b)))
    return a*scale,b*scale


class FullFusionNavigator(SensorNavigator):
    def __init__(self, cell, case, fixtures, obstacle, request):
        super().__init__(cell,case,fixtures,obstacle,request,"fused")
        self.navigation_control="FIELD_KEYPOINT_WHEEL_IMU_AND_RADAR"
        self.fault=case.get("fusion_fault")
        self.bridge_tick=-1
        self.last_velocity=(0.,0.)
        self.state=None
        self.distance_since_fix=0.
        self.uncertainty_m=0.
        self.high_uncertainty_m=0.
        self.imu_samples=[]
        self.imu_motion_ticks=0
        self.xy_folder=cell.out/"camera-keypoints"
        self.xy_request({"op":"startup","origin":list(self.origin),"wheel":self.fault!="no-wheel"})

    def read_encoder(self, plant):
        if self.bridge_tick==self.tick:
            return self.encoder
        last=self.last_plant
        self.last_plant=plant
        self.bridge_tick=self.tick
        dx,dy=plant.x_m-last.x_m,plant.y_m-last.y_m
        turn=angle_delta(plant.yaw_rad,last.yaw_rad)
        vx,vy=dx/TICK_S,dy/TICK_S
        # Twelve equal substeps use the beginning attitude of each interval.
        # Wheel increments are simulated from realized movement plus declared bias.
        phase=last.yaw_rad+turn*(11/24)
        bx,by=rotated(vx,vy,-phase)
        sinc=1. if abs(turn)<1e-7 else math.sin(turn/2)/(12*math.sin(turn/24))
        if dx or dy or turn:
            wheel=(1.0004*bx/sinc+self.rng.gauss(0.,.000025),
                   .9996*by/sinc+self.rng.gauss(0.,.000025),turn*1.00006/TICK_S)
        else:
            wheel=(0.,0.,0.)
        ax,ay=rotated((vx-self.last_velocity[0])/TICK_S,(vy-self.last_velocity[1])/TICK_S,-phase)
        self.last_velocity=(vx,vy)
        imu=(ax+.011+self.rng.gauss(0.,.0085),ay-.007+self.rng.gauss(0.,.0085),
             turn/TICK_S+.004+self.rng.gauss(0.,.0009))
        old_fixes=0 if self.state is None else self.state["fixes"]
        self.state=self.xy_request({"op":"step","now":self.tick*120,"wheel_twist":wheel,
                                    "imu":imu,"present":self.fault!="imu-gap" or self.tick<12})
        self.encoder=BodyPose(*self.state["wheel"])
        if self.state["fixes"]>old_fixes:
            self.distance_since_fix=0.
            self.uncertainty_m=.002
        self.distance_since_fix+=math.hypot(dx,dy)
        self.uncertainty_m+=.006*math.hypot(dx,dy)+.000008
        self.high_uncertainty_m=max(self.high_uncertainty_m,self.uncertainty_m)
        self.imu_samples.append({"tick":self.tick,"imu_groups":self.state["imu_groups"],
                                 "imu_fresh":self.state["imu_fresh"],"fixes":self.state["fixes"],
                                 "delivered":self.state["delivered"],"last_fix_ms":self.state["last_fix_ms"],
                                 "wheel_uncertainty_mm":1000*self.uncertainty_m,
                                 "bridge_distance_m":self.distance_since_fix})
        return self.encoder

    def baseline_control_pose(self, encoder):
        if self.fault=="no-wheel":
            return BodyPose(*self.state["baseline"])
        x,y,yaw=self.state["baseline"]
        tx,ty=bound(x-encoder.x_m,y-encoder.y_m,.0008)
        gain=max(-.0016,min(.0016,angle_delta(yaw,encoder.yaw_rad)))
        return BodyPose(encoder.x_m+tx,encoder.y_m+ty,angle_delta(encoder.yaw_rad+gain,0))

    def estimated(self, encoder):
        reference=self.baseline_control_pose(encoder)
        x,y,a=self.state["fused"]
        bx,by,ba=self.state["baseline"]
        if self.fault=="no-wheel":
            self.correction=(x-bx,y-by)
            return BodyPose(x,y,a)
        vx,vy=bound(x-bx,y-by,POSITION_CORRECTION_M)
        da=max(-HEADING_CORRECTION_RAD,min(HEADING_CORRECTION_RAD,angle_delta(a,ba)))
        self.correction=vx,vy
        return BodyPose(reference.x_m+vx,reference.y_m+vy,angle_delta(reference.yaw_rad+da,0))

    def control_stop_reason(self):
        if not self.state["imu_fresh"]:
            return "IMU_DATA_STALE"
        if self.fault=="no-wheel" and not self.state["visual_imu_valid"]:
            return "VISION_IMU_UNAVAILABLE"
        if self.uncertainty_m>MAX_WHEEL_UNCERTAINTY_M:
            return "WHEEL_ONLY_UNCERTAINTY"
        return None

    def capture_xy(self, encoder, plant):
        if self.tick-self.last_image_tick<CAMERA_PERIOD:
            return False
        self.last_image_tick=self.tick
        cam=self.cell.rig["camera"]
        body_from_cam=self.cell.base.matrix_world.inverted()@cam.matrix_world
        mount=(*list(body_from_cam.translation),math.atan2(body_from_cam[1][0],body_from_cam[0][0]))
        scene=self.cell.scene
        width,height=320,180
        f=width*cam.data.lens/cam.data.sensor_width
        optics=dict(width=width,height=height,cx=159.5,cy=89.5,fx=f,fy=f)
        path=self.xy_folder/f"kp-{self.tick:05d}.png"
        settings=(scene.render.resolution_x,scene.render.resolution_y,scene.cycles.samples,
                  scene.cycles.use_denoising)
        try:
            scene.render.resolution_x,scene.render.resolution_y=width,height
            scene.cycles.samples=4
            scene.cycles.use_denoising=True
            shoot(scene,cam,path)
        finally:
            (scene.render.resolution_x,scene.render.resolution_y,scene.cycles.samples,
             scene.cycles.use_denoising)=settings
        status=self.xy_request({"op":"observe","image":str(path),"mount":mount,"optics":optics,
                                "skip":self.fault=="camera-blackout" and self.tick>=15})
        self.xy_frames.append({"tick":self.tick,"image":str(path),"mount_body_m_rad":mount,
                               "wheel":list(asdict(encoder).values()),
                               "actual_body_for_scoring":list(asdict(plant).values()),**status})
        return True

    def count_imu_effect(self, follower, encoder):
        baseline=self.baseline_control_pose(encoder)
        if baseline==encoder:
            return
        index,within=follower.index,follower.within
        from_wheels=follower.update(encoder,TICK_S)
        follower.index,follower.within=index,within
        from_both=follower.update(baseline,TICK_S)
        follower.index,follower.within=index,within
        self.imu_motion_ticks+=from_both!=from_wheels

    def sensor_report(self):
        return {**super().sensor_report(),"policy":"WHEEL_IMU_FIELD_KEYPOINT",
                "imu":self.imu_samples,"imu_motion_ticks":self.imu_motion_ticks,
                "localization_status":self.state,"maximum_wheel_uncertainty_mm":1000*self.high_uncertainty_m}
