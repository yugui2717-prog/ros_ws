#!/usr/bin/env python3
"""Attach the 1:1 M4310 belt drive to the rotating feed assembly.

The two equal-diameter pulleys and belt are already modelled in the exported
base link.  The driving pulley/output flange is moved to the M4310 frame and
the driven pulley/flange to sentry_feed_link.  base_to_feed_joint mimics the
M4310 joint with multiplier +1 because both joint axes are base +Y and this is
an open belt drive.  The belt itself remains at its fixed centre distance.
"""
from pathlib import Path
import base64, json, re
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
STATIC=PKG/'urdf/sentry.urdf';URDF=PKG/'urdf/sentry_movable.urdf'
REPORT=PKG/'reference/m4310_feed_belt.json'
BASE='sentry_base_link';FEED='sentry_feed_link';MOTOR='sentry_motor_M4310_1_frame'
FEED_JOINT='base_to_feed_joint';MOTOR_JOINT='sentry_motor_M4310_1_frame_joint'

# Global visual indices within the original exported sentry_base_link.
DRIVING={
    622,  # M4310 output rotor
    625,  # output flange above the motor
    620, 623, 624,  # driving pulley and its two flanges
}
DRIVEN={
    619, 626, 627, 629,  # driven pulley/flanges/spacer on the feed axis
}
BELT={628}
FIXED_MOTOR_BODY={621}
assert len(DRIVING)==5 and len(DRIVEN)==4

def om(e):
    o=e.find('origin');xyz=np.zeros(3);rpy=np.zeros(3)
    if o is not None:
        if o.get('xyz'):xyz=np.fromstring(o.get('xyz'),sep=' ')
        if o.get('rpy'):rpy=np.fromstring(o.get('rpy'),sep=' ')
    T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix();T[:3,3]=xyz
    return T

def setom(e,T):
    o=e.find('origin')
    if o is None:o=ET.Element('origin');e.insert(0,o)
    o.set('xyz',' '.join(f'{v:.15g}' for v in T[:3,3]))
    o.set('rpy',' '.join(f'{v:.15g}' for v in Rotation.from_matrix(T[:3,:3]).as_euler('xyz')))

def mesh(v):return Path(v.find('geometry/mesh').get('filename')).name

def read_static_base():
    parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root=ET.parse(STATIC,parser=parser).getroot();link=root.find(f"link[@name='{BASE}']")
    visuals=link.findall('visual');collisions=link.findall('collision')
    assert len(visuals)==len(collisions)==1391
    rows=[];path=None;i=0
    for child in link:
        if child.tag is ET.Comment:
            m=re.search(r'swurdf-component-v1 id=([^ ]+)',child.text or '')
            if m:path=base64.b64decode(m.group(1)+'===').decode()
        elif child.tag=='visual':
            rows.append({'index':i,'path':path,'mesh':mesh(child),
                         'vT':om(child),'cT':om(collisions[i])})
            i+=1
    assert len(rows)==1391
    return rows

rows=read_static_base()
root=ET.parse(URDF).getroot();links={x.get('name'):x for x in root.findall('link')}
joints={x.get('name'):x for x in root.findall('joint')}
base=links[BASE];feed=links[FEED];motor=links[MOTOR]
fj=joints[FEED_JOINT];mj=joints[MOTOR_JOINT]
assert fj.find('child').get('link')==FEED and mj.find('parent').get('link')==BASE
assert not motor.findall('visual') and not motor.findall('collision')

# Previous wheel consolidation removed exactly the 1008 M3508 visuals from the
# base link without changing the order of the remaining 383.
bv=base.findall('visual');bc=base.findall('collision')
assert len(bv)==len(bc)==383
current_for_source={};j=0
for i,row in enumerate(rows):
    if j<len(bv) and mesh(bv[j])==row['mesh'] and np.max(np.abs(om(bv[j])-row['vT']))<2e-8:
        current_for_source[i]=j
        j+=1
assert j==len(bv)
for i in DRIVING|DRIVEN:
    assert i in current_for_source, f'source visual {i} is not in base'

T_base_feed=om(fj);T_base_motor=om(mj)
records=[]
for target_name,target_link,T_base_target,indices in (
    (MOTOR,motor,T_base_motor,DRIVING),
    (FEED,feed,T_base_feed,DRIVEN),
):
    for i in sorted(indices):
        k=current_for_source[i];v=bv[k];c=bc[k]
        assert np.max(np.abs(om(v)-rows[i]['vT']))<2e-8
        assert np.max(np.abs(om(c)-rows[i]['cT']))<2e-8
        for e,T0 in ((v,rows[i]['vT']),(c,rows[i]['cT'])):
            setom(e,np.linalg.inv(T_base_target)@T0)
            base.remove(e);target_link.append(e)
        records.append({'source_base_visual_index':i,'target_link':target_name,
                        'mesh':mesh(v),'cad_path':rows[i]['path']})

# Explicit 1:1 open-belt relation.  JSP hides a mimicked joint, leaving only
# the M4310 slider as the input for this motion.
fj.set('type','revolute')
fa=fj.find('axis')
if fa is None:fa=ET.SubElement(fj,'axis')
fa.set('xyz','0 1 0')
fl=fj.find('limit')
if fl is None:fl=ET.SubElement(fj,'limit')
fl.attrib.update({'lower':'-3.14159265359','upper':'3.14159265359','effort':'10','velocity':'1.0'})
mimic=fj.find('mimic')
if mimic is None:mimic=ET.SubElement(fj,'mimic')
mimic.attrib.update({'joint':MOTOR_JOINT,'multiplier':'1','offset':'0'})

mj.set('type','revolute')
ma=mj.find('axis')
if ma is None:ma=ET.SubElement(mj,'axis')
ma.set('xyz','0 0 1')
ml=mj.find('limit')
if ml is None:ml=ET.SubElement(mj,'limit')
ml.attrib.update({'lower':'-3.14159265359','upper':'3.14159265359','effort':'10','velocity':'1.0'})

ET.indent(root,space='  ');ET.ElementTree(root).write(URDF,encoding='utf-8')
report={
    'input_joint':MOTOR_JOINT,'feed_joint':FEED_JOINT,
    'ratio':'1:1','mimic_multiplier':1,'mimic_offset':0,
    'reason_for_sign':'Both output axes are base +Y; open belt gives same direction.',
    'driving_source_indices':sorted(DRIVING),'driven_source_indices':sorted(DRIVEN),
    'belt_source_index_kept_in_base':sorted(BELT),
    'fixed_motor_body_source_index_kept_in_base':sorted(FIXED_MOTOR_BODY),
    'moved_visual_count':len(records),'moved_collision_count':len(records),
    'base_remaining_visual_count':383-len(records),
    'records':records,
}
REPORT.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print('moved driving',sorted(DRIVING),'to',MOTOR)
print('moved driven',sorted(DRIVEN),'to',FEED)
print('base visuals remaining',383-len(records))
print(FEED_JOINT,'mimics',MOTOR_JOINT,'x1')
