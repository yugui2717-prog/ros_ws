#!/usr/bin/env python3
"""Move only the M2006-driven inner feed rotor, leaving the outer shell fixed."""
from pathlib import Path
import base64, json, re
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
STATIC=PKG/'urdf/sentry.urdf'; URDF=PKG/'urdf/sentry_movable.urdf'
REPORT=PKG/'reference/m2006_inner_rotor.json'
FEED='sentry_feed_link'; MOTOR='sentry_motor_M2006_1_frame'; JOINT='sentry_motor_M2006_1_frame_joint'
# 0058_61 (index 21) is the stationary outer/bottom shell and is deliberately
# excluded.  00_28 is the central rotor hub; the seven radial screw shafts,
# bearings and spacers are cantilevered from it above the fixed shell.
GROUPS={
 'central_rotor_hub':{18},
 'output_coupling_and_key':{20,22,92},
 'seven_station_bearings':{17,23,25,28,29,31,39,40,41,45,55,58,64,68,69,70,71,80,81,89,91},
 'seven_station_pom_spacers':{26,30,32,34,35,36,37,38,42,43,49,50,51,52,56,57,61,74,75,77,79},
 'seven_station_radial_shafts':{44,59,73,82,83,84,85},
}
SELECTED=set().union(*GROUPS.values())
assert len(SELECTED)==53
assert 21 not in SELECTED

def om(e):
 o=e.find('origin');xyz=np.zeros(3);rpy=np.zeros(3)
 if o is not None:
  if o.get('xyz'):xyz=np.fromstring(o.get('xyz'),sep=' ')
  if o.get('rpy'):rpy=np.fromstring(o.get('rpy'),sep=' ')
 T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix();T[:3,3]=xyz;return T

def setom(e,T):
 o=e.find('origin')
 if o is None:o=ET.Element('origin');e.insert(0,o)
 o.set('xyz',' '.join(f'{v:.15g}' for v in T[:3,3]))
 o.set('rpy',' '.join(f'{v:.15g}' for v in Rotation.from_matrix(T[:3,:3]).as_euler('xyz')))

def mesh(v):return Path(v.find('geometry/mesh').get('filename')).name

parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
sr=ET.parse(STATIC,parser=parser).getroot();sl=sr.find(f"link[@name='{FEED}']")
sv=sl.findall('visual');sc=sl.findall('collision');assert len(sv)==len(sc)==214
rows=[];path=None;i=0
for child in sl:
 if child.tag is ET.Comment:
  m=re.search(r'swurdf-component-v1 id=([^ ]+)',child.text or '')
  if m:path=base64.b64decode(m.group(1)+'===').decode()
 elif child.tag=='visual':
  rows.append({'index':i,'path':path,'mesh':mesh(child),'vT':om(child),'cT':om(sc[i])});i+=1
assert len(rows)==214

root=ET.parse(URDF).getroot();links={x.get('name'):x for x in root.findall('link')};joints={x.get('name'):x for x in root.findall('joint')}
feed=links[FEED];motor=links[MOTOR];joint=joints[JOINT]
assert not motor.findall('visual') and not motor.findall('collision')
assert len(feed.findall('visual'))==len(feed.findall('collision'))==214
Tfm=om(joint);fv=feed.findall('visual');fc=feed.findall('collision')
for i,(v,c) in enumerate(zip(fv,fc)):
 assert mesh(v)==rows[i]['mesh']
 assert np.max(np.abs(om(v)-rows[i]['vT']))<2e-8
 assert np.max(np.abs(om(c)-rows[i]['cT']))<2e-8

moved=[]
for i in sorted(SELECTED):
 v,c=fv[i],fc[i]
 for e,T0 in ((v,rows[i]['vT']),(c,rows[i]['cT'])):
  setom(e,np.linalg.inv(Tfm)@T0);feed.remove(e);motor.append(e)
 moved.append({'source_feed_visual_index':i,'mesh':mesh(v),'cad_path':rows[i]['path']})

joint.set('type','revolute')
axis=joint.find('axis')
if axis is None:axis=ET.SubElement(joint,'axis')
axis.set('xyz','0 0 1')
limit=joint.find('limit')
if limit is None:limit=ET.SubElement(joint,'limit')
limit.attrib.update({'lower':'-3.14159265359','upper':'3.14159265359','effort':'10','velocity':'1.0'})
ET.indent(root,space='  ');ET.ElementTree(root).write(URDF,encoding='utf-8',xml_declaration=True)
report={
 'input_joint':JOINT,'rotating_link':MOTOR,'fixed_link':FEED,
 'intent':'M2006 drives the inner feed rotor; 0058_61 outer/bottom shell stays fixed',
 'fixed_shell_source_index':21,
 'moved_visual_count':len(SELECTED),'moved_collision_count':len(SELECTED),
 'feed_remaining_visual_count':214-len(SELECTED),
 'groups':{k:sorted(v) for k,v in GROUPS.items()},
 'axis_in_feed':(Tfm[:3,:3]@np.array([0.,0.,1.])).tolist(),
 'axis_origin_in_feed_m':Tfm[:3,3].tolist(),
 'moved':moved,
}
REPORT.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print('moved',len(SELECTED),'inner-rotor pairs; feed remaining',214-len(SELECTED))
print('shell index 21 remains in',FEED)
