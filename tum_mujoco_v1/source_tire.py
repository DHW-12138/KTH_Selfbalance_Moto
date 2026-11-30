"""TUM Motorcycle.mbsx Fx/Fy/Mz constitutive formulas in road contact axes.
Native MuJoCo normal contact and ellipsoid support geometry remain in use.
The source Mz deliberately evaluates its base Fy with gamma=0, then uses
actual gamma in Bt/Dt/Et/Dr/SHr. Do not replace that with total camber Fy.
"""
import math
from tire_effects import lateral_stiffness

def sign(x):return (x>0)-(x<0)
def shape(z,c,e):return math.sin(c*math.atan(z-e*(z-math.atan(z))))
def lateral(g,fz,suffix,gamma,alpha,kappa,ky=None):
    df=(fz-g['Fz0_'+suffix])/g['Fz0_'+suffix]
    dy=fz*g['pDy1']*math.exp(g['pDy2']*df)/(1+g['pDy3']*gamma*gamma)
    if dy<=1e-12:return 0.
    ky=lateral_stiffness(g,fz,suffix,gamma) if ky is None else ky
    ey=g['pEy1']+g['pEy2']*gamma*gamma+g['pEy4']*gamma*sign(alpha)
    by=ky/(g['Cy']*dy)
    # Original front Fy uses 0.8, original rear Fy uses 1.0.
    kyga=(g['pKy6']+g['pKy7']*df)*fz*(.8 if suffix=='FW' else 1.)
    bga=kyga/(g['Cga']*dy)
    z=by*alpha;zg=bga*gamma
    pure=dy*math.sin(g['Cy']*math.atan(z-ey*(z-math.atan(z)))+g['Cga']*math.atan(zg-g['Ega']*(zg-math.atan(zg))))
    byka=g['rBy1']*math.cos(math.atan(g['rBy2']*(alpha-g['rBy3'])))
    return -math.cos(g['Cyka']*math.atan(byka*kappa))*pure

def source_forces(g,fz,suffix,gamma,alpha,kappa):
    if fz<=0:return 0.,0.,0.,0.
    df=(fz-g['Fz0_'+suffix])/g['Fz0_'+suffix]
    dx=(g['pDx1']+g['pDx2']*df)*fz
    kx=fz*(g['pKx1']+g['pKx2']*df)*math.exp(g['pKx3']*df)
    ex=(g['pEx1']+g['pEx2']*df+g['pEx3']*df*df)*(1-g['pEx4']*sign(kappa))
    fx0=dx*shape(kx/max(g['Cx']*dx,1e-12)*kappa,g['Cx'],ex)
    bxal=g['rBx1']*math.cos(math.atan(g['rBx2']*kappa))
    fx=math.cos(g['Cxal']*math.atan(bxal*alpha))*fx0
    fy=lateral(g,fz,suffix,gamma,alpha,kappa)
    # Exact source Mz convention: zero-camber base Fy, actual-camber moment.
    dy0=fz*g['pDy1']*math.exp(g['pDy2']*df)
    ky0=lateral_stiffness(g,fz,suffix,0.)
    by0=ky0/max(g['Cy']*dy0,1e-12)
    fy_base=lateral(g,fz,suffix,0.,alpha,kappa,ky0)
    bt=(g['qBz1']+g['qBz2']*df)*(1+g['qBz5']*abs(gamma)+g['qBz6']*gamma*gamma)
    dt=fz*g['rc_'+suffix]/g['Fz0_'+suffix]*(g['qDz1']+g['qDz2']*df)*(1+g['qDz3']*abs(gamma)+g['qDz4']*gamma*gamma)
    et=(g['qEz1']+g['qEz2']*df)*(1+g['qEz5']*gamma*2/math.pi*math.atan(bt*g['Ct']*alpha))
    br=g['qBz9']+g['qBz10']*by0*g['Cy']
    shr=(g['qHz3']+g['qHz4']*df)*gamma
    dr=fz*g['rc_'+suffix]*((g['qDz8']+g['qDz9']*df)*gamma+(g['qDz10']+g['qDz11']*df)*gamma*abs(gamma))/math.sqrt(1+alpha*alpha)
    lat=math.hypot(alpha,kx*kappa/max(ky0,1e-12))*sign(alpha)
    lar=math.hypot(alpha+shr,kx*kappa/max(ky0,1e-12))*sign(alpha+shr)
    z=bt*lat
    trail=dt*math.cos(g['Ct']*math.atan(z-et*(z-math.atan(z))))/math.sqrt(1+alpha*alpha)
    residual=dr*math.cos(math.atan(br*lar))
    mz=-trail*fy_base-residual
    return fx,fy,mz,trail
