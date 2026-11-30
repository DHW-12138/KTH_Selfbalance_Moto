"""Generate an experimental rounded tread convex mesh, with source radii."""
from pathlib import Path
import math,json,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parent

def build_rounded(root=ROOT,segments=128,cross_segments=32):
    tree=ET.parse(root/'models/motorcycle_steering.xml');model=tree.getroot()
    model.set('model','TUM experimental rounded tire contact steering')
    groups=json.loads((root/'configs/motorcycle.json').read_text())['groups']
    for wheel,group,suffix in [('front_wheel','Group_Front_wheel','FW'),('rear_wheel','Group_Rear_wheel','RW')]:
        radius=groups[group]['r_'+suffix];width=groups[group]['rc_'+suffix]
        # Full torus surface; MuJoCo collision uses its convex hull. The hole is
        # filled by the hull, while the outer tread support surface is retained.
        name=wheel+'_rounded_contact';file=name+'.obj'
        with (root/'assets'/file).open('w') as f:
            for i in range(segments):
                a=2*math.pi*i/segments
                for j in range(cross_segments):
                    b=2*math.pi*j/cross_segments;rho=radius-width+width*math.cos(b)
                    f.write(f'v {rho*math.cos(a):.12g} {width*math.sin(b):.12g} {rho*math.sin(a):.12g}\n')
            for i in range(segments):
                for j in range(cross_segments):
                    a=i*cross_segments+j;b=((i+1)%segments)*cross_segments+j;c=((i+1)%segments)*cross_segments+(j+1)%cross_segments;d=i*cross_segments+(j+1)%cross_segments
                    f.write(f'f {a+1} {b+1} {c+1}\nf {a+1} {c+1} {d+1}\n')
        ET.SubElement(model.find('asset'),'mesh',name=name,file=file,maxhullvert='-1')
        geom=model.find(f".//geom[@name='{wheel}_collision']")
        geom.set('type','mesh');geom.set('mesh',name)
        for attr in ['size','quat']:geom.attrib.pop(attr,None)
    ET.indent(model);tree.write(root/'models/motorcycle_steering_rounded.xml',encoding='utf-8',xml_declaration=True)
    print('Built rounded contact candidate; source mass, inertia, radii, damping and friction retained.')
if __name__=='__main__':build_rounded()
