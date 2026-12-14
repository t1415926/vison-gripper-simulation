"""Standalone suspended-scene renderer/step smoke, no policy or training required."""
import argparse,json,time,hashlib,sys,xml.etree.ElementTree as ET,shutil
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation
from vision_arm.data_generation.config import config_from_dict
from vision_arm.data_generation.scene import GraspScene
from vision_arm.data_generation.suspension_evaluator import SuspensionEvaluator
from vision_arm.act_sam.waypoint_acceptance import HoldOnlyAcceptance
ROOT=Path(__file__).resolve().parents[1]

def write(path,value):path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')

def portable_xml(scene,out):
    tree=ET.fromstring(scene.sim._env.env.model.get_xml())
    compiler=tree.find('compiler')
    if compiler is not None:
        compiler.set('meshdir','.')
        compiler.set('texturedir','.')
        compiler.attrib.pop('assetdir',None)
    assets=out/'assets';assets.mkdir()
    mapping=[]
    for node in tree.iter():
        source=node.get('file')
        if source is None:continue
        path=Path(source)
        if not path.is_absolute() or not path.is_file():raise ValueError('Unresolved model asset: '+source)
        digest=hashlib.sha256(path.read_bytes()).hexdigest()
        filename=digest[:16]+'-'+path.name
        target=assets/filename
        if not target.exists():shutil.copy2(path,target)
        node.set('file','assets/'+filename)
        mapping.append({'source':str(path),'file':'assets/'+filename,'sha256':digest})
    ET.ElementTree(tree).write(out/'model-portable.xml',encoding='unicode')
    write(out/'asset-manifest.json',mapping)
    import mujoco
    model=mujoco.MjModel.from_xml_path(str(out/'model-portable.xml'))
    return {'assets':len(mapping),'nq':model.nq,'nv':model.nv,'ngeom':model.ngeom}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default=str(ROOT/'examples/suspended-grasp.json'))
    p.add_argument('--view',default='V0')
    p.add_argument('--steps',type=int,default=40)
    p.add_argument('--output',help='New directory strictly below this bundle outputs/')
    p.add_argument('--no-video',action='store_true')
    a=p.parse_args()
    if not 1<=a.steps<=320:raise ValueError('steps must be 1..320')
    out=Path(a.output).resolve() if a.output else ROOT/'outputs'/('scene-'+time.strftime('%Y%m%d-%H%M%S'))
    out.mkdir(parents=True,exist_ok=False)
    config=json.loads(Path(a.config).read_text());config['output_dir']=str(out)
    config=config_from_dict(config)
    views=json.loads((ROOT/'examples/views-18.json').read_text())
    view=next(v for v in views['candidates'] if v['id']==a.view)
    calibration=views['calibration_by_view'][a.view]
    write(out/'scene-config.json',json.loads(Path(a.config).read_text())|{'output_dir':str(out)})
    writer=None
    if not a.no_video:
        import imageio.v2 as imageio
        writer=imageio.get_writer(out/'preview.mp4',fps=config.control_hz,codec='libx264',macro_block_size=1)
    try:
      with GraspScene(config) as scene:
        obs=scene.reset()
        env=scene.sim._env.env;m=env.sim.model;d=env.sim.data
        cid=m.camera_name2id('robot0_eye_in_hand')
        quat=m.cam_quat[cid].copy();local=Rotation.from_quat([quat[1],quat[2],quat[3],quat[0]])
        m.cam_pos[cid]+=local.apply(view['offset_camera_local_m'])
        q=(local*Rotation.from_euler('xy',[-view['pitch_down_deg'],view['yaw_deg']],degrees=True)).as_quat()
        m.cam_quat[cid]=[q[3],q[0],q[1],q[2]];env.sim.forward()
        names=['gripper0_right_finger1_visual','gripper0_right_finger2_visual']
        finger_ids=[m.geom_name2id(n) for n in names]
        (out/'model.xml').write_text(env.model.get_xml())
        np.save(out/'initial-state.npy',env.sim.get_state().flatten())
        evaluator=SuspensionEvaluator(config,scene);evaluator.reset(scene.target)
        acceptance=HoldOnlyAcceptance();rows=[]
        for step in range(a.steps+1):
          before=scene.sim.sim_time
          rgb=env.sim.render(camera_name='robot0_eye_in_hand',height=config.image_size,width=config.image_size)[::-1].copy()
          seg=env.sim.render(camera_name='robot0_eye_in_hand',height=config.image_size,width=config.image_size,segmentation=True)[::-1]
          tm=((seg[...,0]==5)&np.isin(seg[...,1],scene.target.visual_geom_ids)).astype(np.uint8)
          gm=((seg[...,0]==5)&np.isin(seg[...,1],finger_ids)).astype(np.uint8)
          assert scene.sim.sim_time==before
          from vision_arm.data_generation.experts.base import read_truth
          evaluation=acceptance.update(evaluator.update(obs,read_truth(scene)),before)
          row={'step':step,'sim_time':before,'target_area':int(tm.sum()),'gripper_area':int(gm.sum()),
               'qpos':obs.proprioception['gripper_qpos'].tolist(),'success':bool(evaluation['custom_success']),
               'driver_record':scene.sim.motion_driver.record}
          # Driver records may contain NumPy arrays; store their JSON-safe form separately.
          row.pop('driver_record');rows.append(row)
          overlay=rgb.copy()
          for mask,color in [(tm,[255,140,0]),(gm,[0,220,255])]:
            ix=mask.astype(bool);overlay[ix]=(.6*rgb[ix]+.4*np.array(color)).astype(np.uint8)
          canvas=np.concatenate((obs.rgb,rgb,overlay),axis=1)
          if writer:writer.append_data(canvas)
          if step==0:
            Image.fromarray(canvas).save(out/'first-frame.png')
            np.savez_compressed(out/'first-observation.npz',rgb=rgb,target_mask=tm,gripper_mask=gm,K=calibration['K'],T_CG=calibration['T_CG'])
          Image.fromarray(canvas).save(out/'last-frame.png')
          if step==a.steps:break
          action=np.array([0,0,0,0,0,0,-1.],np.float32)
          moved=scene.step(action);obs=moved.observation
          if moved.done:break
        export=portable_xml(scene,out)
        import libero,robosuite,mujoco
        assert Path(libero.__file__).resolve().is_relative_to(ROOT)
        assert Path(robosuite.__file__).resolve().is_relative_to(ROOT)
        summary={'state':'passed','steps':len(rows)-1,'view':a.view,'frames':len(rows),'rgb_shape':list(rgb.shape),
                 'target_mask_area_first':rows[0]['target_area'],'gripper_mask_area_first':rows[0]['gripper_area'],
                 'finger_geoms':dict(zip(names,finger_ids)),'physics_timestep':float(m.opt.timestep),'control_hz':config.control_hz,
                 'scene_root':str(ROOT),'libero_path':str(libero.__file__),'robosuite_path':str(robosuite.__file__),
                 'mujoco_version':mujoco.__version__,'portable_xml_compilation':export,
                 'mode':'open-gripper idle simulation; verifies startup/render/step, not grasp success'}
        write(out/'frames.json',rows);write(out/'summary.json',summary)
        print(json.dumps(summary,indent=2),flush=True)
    finally:
      if writer:writer.close()
if __name__=='__main__':main()
