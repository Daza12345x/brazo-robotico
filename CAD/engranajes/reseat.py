# Reasienta solo con traslacion (cero riesgo de fase) y verifica.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
a=(0.110158,-0.993914,0.0)
n=math.sqrt(vdot(a,a)); a=(a[0]/n,a[1]/n,a[2]/n)
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
def occ_near(comp_name,c):
    return min([o for o in root.allOccurrences if o.component.name==comp_name],key=lambda o: abs(o.transform.translation.x-c[0])+abs(o.transform.translation.y-c[1])+abs(o.transform.translation.z-c[2]))
def move_to(occ,c):
    mt=occ.transform
    mt.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    occ.transform=mt
o_in=occ_near('GEAR_40T_M05',c1); o_ou=None
cands=[o for o in root.allOccurrences if o.component.name=='GEAR_40T_M05' and o!=o_in]
o_ou=cands[0]
o_pa=[o for o in root.allOccurrences if o.component.name=='G40_pinza_A'][0]
o_pb=[o for o in root.allOccurrences if o.component.name=='G40_pinza_B'][0]
o_id=[o for o in root.allOccurrences if o.component.name=='G34_idler'][0]
move_to(o_in,c1); move_to(o_ou,c2); move_to(o_pa,(1.0,0.0,0.0)); move_to(o_pb,(-1.0,0.0,0.0))
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
cc1=center_of(o_in); cm=center_of(o_id); cc2=center_of(o_ou); ca=center_of(o_pa); cb=center_of(o_pb)
def pair_interf(oA,oB):
    try:
        boc=adsk.core.ObjectCollection.create()
        for o in (oA,oB):
            for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
        res=design.analyzeInterference(design.createInterferenceInput(boc))
        if res is None: return 'n=0'
        return 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
    except Exception as e:
        return 'ERR '+str(e).splitlines()[0][:60]
rep={'c_in':[round(v,3) for v in cc1],'c_id':[round(v,3) for v in cm],'c_ou':[round(v,3) for v in cc2],
'c_A':[round(v,3) for v in ca],'c_B':[round(v,3) for v in cb],
'd_in_id_mm':round(math.dist(cc1,cm)*10,3),'d_id_ou_mm':round(math.dist(cm,cc2)*10,3),'d_AB_mm':round(math.dist(ca,cb)*10,3),
'if_in_id':pair_interf(o_in,o_id),'if_id_ou':pair_interf(o_id,o_ou),'if_AB':pair_interf(o_pa,o_pb)}
print('RESEAT_OK '+json.dumps(rep))
