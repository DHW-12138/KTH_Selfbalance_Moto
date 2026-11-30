"""Approximate ground-only collision proxies; preserve all rigid-body inertias."""
import copy

def add_crash_contacts(model):
    model.find(".//geom[@name='road']").set('conaffinity','3')
    selected=['frame_cover','seat','handlebar','handlebar_stem','rider_hips','rider_torso','rider_head']
    selected += ['frame_tube_'+str(i) for i in range(5)]
    selected += [f'{part}_{side}' for part in ['upper_fork','lower_fork','swingarm'] for side in [-1,1]]
    for body in model.findall('.//body'):
        for geom in list(body.findall('geom')):
            if geom.get('name') not in selected:continue
            proxy=copy.deepcopy(geom)
            proxy.set('name','crash_'+geom.get('name'))
            for key,value in {'contype':'2','conaffinity':'0','condim':'3','friction':'.6 .01 .001','solref':'.01 1','solimp':'.9 .95 .001','group':'3','rgba':'0 0 0 0'}.items():proxy.set(key,value)
            body.append(proxy)

def crash_state(m,d):
    count=0;max_penetration=0.
    for i in range(d.ncon):
        c=d.contact[i]
        names=[m.geom(c.geom1).name or '',m.geom(c.geom2).name or '']
        if 'road' in names and any(n.startswith('crash_') for n in names) and c.efc_address>=0:
            count+=1;max_penetration=max(max_penetration,-float(c.dist))
    return count,max_penetration
