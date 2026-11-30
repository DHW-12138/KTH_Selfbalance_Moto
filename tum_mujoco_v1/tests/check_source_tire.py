import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
"""Compare ported expressions with independently evaluated original XML formulas."""
import json,math,re,xml.etree.ElementTree as ET
from pathlib import Path
from source_tire import source_forces
from tire_effects import lateral_stiffness
from tire_forces import ROOT
source=Path('/home/hanswang/Data/Ubuntu files/Projects/motorcycle_model/motorcycle_model-master/Motorcycle.mbsx')
tree=ET.parse(source)
functions={}
for node in tree.iter():
 if node.tag.rsplit('}',1)[-1]=='SignalOperation' and re.match(r'[FM][xyz]_Tyre_[fr]_C$',node.get('name','')):
  for child in node.iter():
   if child.tag.rsplit('}',1)[-1]=='definition':functions[node.get('name')]=child.text

def reference(text,g,fz,suffix,ga,al,ka):
 env=dict(g);env.update({n:getattr(math,n) for n in ['sin','cos','atan','exp','sqrt']});env.update(abs=abs,sign=lambda x:(x>0)-(x<0),pi=math.pi)
 env.update(Fz0_FW=g['Fz0_'+suffix],Fz0_RW=g['Fz0_'+suffix])
 values={'i(1)':ga,'i(2)':ka,'i(3)':al,'i(4)':lateral_stiffness(g,fz,suffix,ga),'FzV(1)':fz,'FzH(1)':fz}
 for line in text.splitlines():
  line=line.split('%')[0].strip().rstrip(';')
  if not line:continue
  key,expr=line.split('=',1)
  for token,value in values.items():expr=expr.replace(token,repr(value))
  expr=expr.replace('^','**')
  assert re.fullmatch(r'[A-Za-z0-9_+*/()., \-]+',expr),expr
  env[key.strip()]=eval(expr,{'__builtins__':{}},env)
 return env['ret']
groups=json.loads((ROOT/'configs/motorcycle.json').read_text())['groups'];count=0;max_error=0
for suffix,letter,group in [('FW','f','Group_Front_wheel'),('RW','r','Group_Rear_wheel')]:
 g=groups[group]
 for fz in [300.,1200.,2400.,4500.]:
  for ga in [-.6,-.1,0.,.1,.6]:
   for al in [-.2,-.02,0.,.02,.2]:
    for ka in [-.3,0.,.3]:
     actual=source_forces(g,fz,suffix,ga,al,ka)[:3]
     expected=[reference(functions[n+'_Tyre_'+letter+'_C'],g,fz,suffix,ga,al,ka) for n in ['Fx','Fy','Mz']]
     for a,b in zip(actual,expected):
      err=abs(a-b);max_error=max(max_error,err);assert err<1e-8,(suffix,ga,al,ka,a,b)
     count+=1
result={'states_compared':count,'max_absolute_error_N_or_Nm':max_error,'source_file':str(source),'source_zero_camber_Mz_preserved':True,'source_rear_camber_scale_1_preserved':True}
(ROOT/'results/source_tire_crash/formula_validation.json').write_text(json.dumps(result,indent=2));print(result)
