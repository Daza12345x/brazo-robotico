# Juntas rigidas as-built: G25_ou<->G1M, G25_in<->cuerno. Sin geometria.
import math, json
root = component
def occ1(nm):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return cs[0] if cs else None
def occ_near(nm,c):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    if not cs: return None
    def d(o):
        t=o.transform.translation
        return abs(t.x-c[0])+abs(t.y-c[1])+abs(t.z-c[2])
    return min(cs,key=d)
c1=(-27.40095,-3.08975,-0.5955)
rep={}
for tag in ('Jab_rig_ou','Jab_rig_in'):
    for j in [x for x in root.asBuiltJoints]:
        try:
            if j.name==tag: j.deleteMe(); rep.setdefault('limpieza',[]).append(tag)
        except Exception: pass
o_ou, o_in = occ1('G25_ou'), occ1('G25_in')
o_drum = occ1('G1M')
o_horn = occ_near('mg996_arm_round', c1)
rep['portadoras']={'drum': o_drum is not None, 'horn': o_horn is not None}
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
c_in0, c_ou0 = center_of(o_in), center_of(o_ou)
def mkab_rigid(tag,oG,oC):
    try:
        if oG is None or oC is None: return tag+':FAIL falta-ocurrencia'
        inp=root.asBuiltJoints.createInput(oG,oC,None)
        inp.setAsRigidJointMotion()
        j=root.asBuiltJoints.add(inp)
        try: j.name=tag
        except Exception: pass
        return tag+':OK'
    except Exception as e:
        return tag+':FAIL '+str(e).splitlines()[0][:110]
rep['J_ou']=mkab_rigid('Jab_rig_ou',o_ou,o_drum)
rep['J_in']=mkab_rigid('Jab_rig_in',o_in,o_horn)
c_in1, c_ou1 = center_of(o_in), center_of(o_ou)
mov=[round(math.dist(c_in0,c_in1)*10,3),round(math.dist(c_ou0,c_ou1)*10,3)]
rep['desplaz_mm']=mov
if max(mov)>0.2:
    rep['ok']=False
    for tag in ('Jab_rig_ou','Jab_rig_in'):
        for j in [x for x in root.asBuiltJoints]:
            try:
                if j.name==tag: j.deleteMe()
            except Exception: pass
    rep['rollback']='juntas borradas; recolocar con fix_place80'
else:
    rep['ok']=True
rep['asbuilt']=[]
for j in root.asBuiltJoints:
    try: rep['asbuilt'].append(j.name)
    except Exception: pass
if rep['ok']:
    try:
        doc=app.activeDocument
        try: doc.save('muse: engranajes solidarios a cuerno y tambor')
        except Exception: doc.save()
        rep['saved']=True
    except Exception as e:
        rep['saved']='ERR '+str(e).splitlines()[0][:60]
print('RIGID80 '+json.dumps(rep))
