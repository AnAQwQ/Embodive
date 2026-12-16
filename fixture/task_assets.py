'''Stage helper for the official Genie Sim G1 cup task. No simulation service imports.'''
import json, re
from pathlib import Path

BASE=Path(__file__).resolve().parent
ASSETS=BASE/'GenieSimAssets'
LIB=BASE/'genie_sim/source/geniesim_benchmark/src/geniesim_benchmark'
BENCH=LIB/'benchmark/config'
TASK=BENCH/'llm_task/hang_cups_on_cup_tree_g1'
CFG=BENCH/'eval_tasks/table_task_g1_op.json'
BG=json.loads(CFG.read_text())['scene']['scene_usd'].lstrip('/')
ROOTS=sorted({Path(p).parent.as_posix() for scene in TASK.glob('*/scene.usda')
             for p in re.findall(r'@/geniesim_assets/(.*?)@',scene.read_text())})
ROOTS.append(str(Path(BG).parent))
CATALOG=BASE/'task_assets_catalog.json'
MANIFEST=BASE/'task_assets_manifest.json'

def _node(src, key):
    import ast
    return next(node.value for node in ast.parse(src.read_text()).body if
                isinstance(node,ast.Assign) and getattr(node.targets[0],'id',None)==key)

def _field(mapping, key):
    return next(value for name,value in zip(mapping.keys,mapping.values) if getattr(name,'value',None)==key)

def initial_state():
    '''Return the exact fixed-base and named active-joint targets from the benchmark.
    The G1 policy interface flips gripper signs; these are positive internal simulation angles.
    '''
    import ast
    cfg=json.loads(CFG.read_text())
    workspace=cfg['scene']['scene_id'].split('/')[-1]
    pose=cfg['robot']['robot_init_pose'][workspace]
    assert cfg['robot']['robot_cfg']=='G1_omnipicker.json'
    states=BENCH/'robot_init_states.py'
    names=LIB/'utils/name_utils.py'
    task=_field(_node(states,'TASK_INFO_DICT'),TASK.name)
    state=ast.literal_eval(_node(states,_field(task,'G1_omnipicker').id))
    robot=_field(_node(names,'ROBOT_CONFIGS'),'G1_omnipicker')
    joints={}
    for label,values in [
        ('G1_LEFT_ARM_JOINT_NAMES',state['init_arm'][:7]),
        ('G1_RIGHT_ARM_JOINT_NAMES',state['init_arm'][7:]),
        ('G1_HEAD_JOINT_NAMES',state['body_state'][:2]),
        ('G1_WAIST_JOINT_NAMES',state['body_state'][2:]),
        ('OMNIPICKER_AJ_NAMES',ast.literal_eval(_field(robot,'init_gripper_open'))),
    ]:
        keys=ast.literal_eval(_node(names,label))
        assert len(keys)==len(values)
        joints.update(zip(keys,values))
    assert len(joints)==20
    return dict(position=pose['position'],quaternion=pose['quaternion'],joints=joints)

def scene_paths(index=0):
    if type(index) is not int or not 0<=index<=9:
        raise ValueError('index must be 0..9')
    directory=TASK/str(index)
    key=json.loads((directory/'instructions.json').read_text())['instructions'][0]['target']
    names=json.loads((directory/'scene_info.json').read_text())['layout']
    table,=[name for name in names if name.startswith('table_')]
    assert {key['id1'],key['id2'],table}==set(names)
    return {k:'/Workspace/Objects/'+name for k,name in
            [('cup',key['id1']),('rack',key['id2']),('table',table)]}

def load_scene(stage,index=0,background=True):
    '''Add the official task geometry to a new stage. Caller adds /G1 and physics.
    No Isaac imports here. In Omniverse use this function after SimulationApp startup.
    '''
    from pxr import Sdf,UsdGeom
    paths=scene_paths(index)
    if stage.GetPrimAtPath('/Workspace'):
        raise RuntimeError('Use a fresh stage without /Workspace')
    src=TASK/str(index)/'scene.usda'
    # Substitute absolute container asset paths in memory only. Preserve all prim specs.
    layer=Sdf.Layer.CreateAnonymous('task.usda')
    text=src.read_text().replace('@/geniesim_assets/', '@'+str(ASSETS)+'/')
    if not layer.ImportFromString(text):
        raise ValueError(src)
    unresolved=[ref for ref in layer.GetExternalReferences() if not Path(ref).is_file()]
    if unresolved:
        raise FileNotFoundError(str(unresolved))
    root=stage.GetRootLayer()
    UsdGeom.SetStageMetersPerUnit(stage,1.0)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    if not Sdf.CopySpec(layer,Sdf.Path('/World'),root,Sdf.Path('/Workspace')):
        raise RuntimeError('Unable to compose official foreground')
    stage.Load('/Workspace')
    if background:
        if not (ASSETS/BG).is_file(): raise FileNotFoundError(BG)
        world=stage.DefinePrim('/World','Xform')
        if not world.GetReferences().AddReference(str(ASSETS/BG)):
            raise RuntimeError('Unable to reference home background')
        stage.Load('/World')
    for name in paths.values():
        if not stage.GetPrimAtPath(name+'/entity'):
            raise RuntimeError('Missing payload: '+name)
    errors = [e for e in stage.GetCompositionErrors() if '/Workspace/' in str(e) or (background and '/World/' in str(e))]
    if errors: raise ValueError('Incomplete task USD: '+str(errors[0]))
    return {**paths,**initial_state()}

