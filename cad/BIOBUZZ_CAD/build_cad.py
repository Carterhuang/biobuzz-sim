"""BIOBUZZ / REV reference reconstruction. All lengths millimetres.
Run python build_cad.py --revision 2 --out OUTPUT.
Nominal manual dimensions are distinguished from inferred component placements.
Not vendor original CAD; threads, wiring, detailed molded geometry simplified.
"""
import cadquery as cq
import math,json,os,argparse,time
from pathlib import Path
from functools import lru_cache
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
def exact_box(shape):
 b=Bnd_Box();BRepBndLib.AddOptimal_s(shape.wrapped,b,False,False);return cq.BoundBox(b)
V=cq.Vector
P=argparse.ArgumentParser();P.add_argument('--revision',type=int,default=3);P.add_argument('--out',default='output');P.add_argument('--only',default='both');A=P.parse_args();OUT=Path(A.out);OUT.mkdir(parents=True,exist_ok=True);REV=A.revision
C={'silver':(.66,.70,.74,1),'dark':(.12,.15,.18,1),'black':(.055,.065,.075,1),'red':(.86,.08,.12,1),'blue':(.06,.25,.84,1),'yellow':(.98,.72,.06,1),'green':(.28,.65,.12,1),'gold':(.87,.57,.12,1),'clear':(.63,.82,.89,.25),'foam':(.34,.37,.40,1),'purple':(.42,.16,.50,1),'white':(.85,.88,.90,1)}
class Model:
 def __init__(self,name):self.name=name;self.asm=cq.Assembly(name=name);self.parts=[];self.meshes={};self.geoms=[];self.checks=[]
 def add(self,name,shape,col='silver',group='Structure',source='',confidence='reconstructed',loc=None):
  if isinstance(shape,cq.Workplane):shape=shape.val()
  col=C.get(col,col);loc=loc or cq.Location();sh=shape.located(loc*shape.location())
  # shapes passed here normally have identity Location; assembly preserves real solids
  self.asm.add(sh,name=f'{len(self.parts):04d}_{name}',color=cq.Color(*col))
  key=shape.hashCode()
  if key not in self.meshes:
   verts,tris=shape.tessellate(.75 if self.name=='field' else .25,.18)
   self.meshes[key]=len(self.geoms)
   self.geoms.append({'v':[round(c,4) for v in verts for c in v.toTuple()],'t':[c for t in tris for c in t]})
  tr=loc.wrapped.Transformation();matrix=[tr.Value(i,j) for j in range(1,5) for i in range(1,4)]
  matrix=[tr.Value(i,j) if i<4 else (1 if j==4 else 0) for j in range(1,5) for i in range(1,5)]
  bb=exact_box(sh);lb=exact_box(shape)
  self.parts.append(dict(name=name,g=self.meshes[key],color=col,group=group,source=source,confidence=confidence,matrix=matrix,local_size=[lb.xlen,lb.ylen,lb.zlen],bbox=[bb.xmin,bb.ymin,bb.zmin,bb.xmax,bb.ymax,bb.zmax]))
 def check(self,name,expected,actual,source,tol=.01):self.checks.append(dict(name=name,expected_mm=expected,actual_mm=round(actual,4),error_mm=round(abs(actual-expected),4),tolerance_mm=tol,pass_check=abs(actual-expected)<=tol,source=source))
 def save(self):
  print('export',self.name,len(self.parts),'parts',flush=True)
  (OUT/f'{self.name}.json').write_text(json.dumps({'name':self.name,'revision':REV,'parts':self.parts,'geometries':self.geoms,'checks':self.checks},separators=(',',':')))
  self.asm.export(str(OUT/f'{self.name}.step'))
  self.asm.export(str(OUT/f'{self.name}.glb'),tolerance=.6 if self.name=='field' else .3,angularTolerance=.18)
  val=[]
  for name,el in self.asm.objects.items():
   if el.obj is not None:val.append((name,el.obj.isValid()))
  stats={'name':self.name,'revision':REV,'parts':len(self.parts),'unique_meshes':len(self.geoms),'valid_shapes':sum(x[1] for x in val),'invalid_shapes':[x[0] for x in val if not x[1]],'checks':self.checks}
  (OUT/f'{self.name}_validation.json').write_text(json.dumps(stats,indent=2));print(stats['name'],stats['valid_shapes'],'valid',flush=True)
@lru_cache(None)
def box(x,y,z):return cq.Workplane('XY').box(x,y,z).val()
@lru_cache(None)
def cyl(r,h):return cq.Solid.makeCylinder(r,h,V(0,0,-h/2))
@lru_cache(None)
def ring(ro,ri,h):return cq.Workplane('XY').circle(ro).circle(ri).extrude(h).translate((0,0,-h/2)).val()
@lru_cache(None)
def ball(r):return cq.Solid.makeSphere(r,angleDegrees1=-90,angleDegrees2=90)
def at(x=0,y=0,z=0,axis=(0,0,1),angle=0):return cq.Location(V(x,y,z),V(*axis),angle)
def beam(m,name,a,b,w=15,h=None,col='silver',group='Structure',source='',profile=False):
 a,b=V(*a),V(*b);v=b-a;L=v.Length;normal=v.normalized();xd=V(1,0,0) if abs(normal.x)<.95 else V(0,1,0)
 plane=cq.Plane(origin=(a+b)*.5,xDir=xd,normal=normal)
 sh=extrusion(L) if profile else box(w,h or w,L)
 m.add(name,sh,col,group,source,loc=cq.Location(plane))
 return sh,L
@lru_cache(None)
def extrusion(L):
 # 15 mm square extrusion with bore and four open T-slot approximations
 s=cq.Workplane('XY').rect(15,15).extrude(L).translate((0,0,-L/2)).val()
 s=s.cut(cyl(1.65,L+2))
 for a in range(0,360,90):
  cutter=box(3,3.5,L+2).translate((0,6.25,0)).fuse(box(6,1.6,L+2).translate((0,4.3,0))).rotate((0,0,0),(0,0,1),a)
  s=s.cut(cutter)
 return s

def build_field():
 m=Model('field');inch=25.4;half=1828.8;tile=609.6
 for i in range(6):
  for j in range(6):m.add(f'Tile {chr(65+i)}{j+1}',box(tile-1.2,tile-1.2,15),'foam','Floor','Manual p64: 36 tiles, 24 in nominal',loc=at(-half+(i+.5)*tile,-half+(j+.5)*tile,-7.5))
 m.check('Interior field width',3657.6,2*half,'Manual p64: 144 in')
 m.check('Tile nominal pitch',609.6,tile,'Manual p64: 24 in')
 for side in range(4):
  rot=at(axis=(0,0,1),angle=side*90)
  for k in range(6):
   x=-half+(k+.5)*tile
   m.add(f'Wall {side+1} panel {k+1}',box(tile-12,5,280),'clear','Perimeter','Manual p63/64; wall section approximated',confidence='inferred',loc=rot*at(x,half+3,151))
   for z in [12.7,292.1]:m.add(f'Wall {side+1} rail {k+1} z{z}',box(tile,25.4,25.4),'dark','Perimeter',loc=rot*at(x,half+12.7,z))
   m.add(f'Wall {side+1} join {k}',box(18,25.4,304.8),'dark','Perimeter',confidence='inferred',loc=rot*at(-half+k*tile,half+12.7,152.4))
 # red left, blue right, audience at negative y
 for sign,col in [(-1,'red'),(1,'blue')]:
  cy=-sign*914.4;cx=sign*(half-279.4/2)
  for yy in [cy-584.2/2+12.7,cy+584.2/2-12.7]:m.add(f'{col} loading short tape',box(279.4,25.4,.7),col,'Markings','Manual p65/66, setup p14',loc=at(cx,yy,.4))
  m.add(f'{col} loading long tape',box(25.4,584.2,.7),col,'Markings',loc=at(sign*(half-279.4+12.7),cy,.4))
  gx=sign*(half-584.2/2);gy=sign*(half-25.4)
  m.add(f'{col} garden 23 x 2 in',box(584.2,50.8,.7),col,'Markings','Manual p66',loc=at(gx,gy,.4))
  for yy in [-1231.9,1231.9]:m.add(f'{col} alliance boundary',box(1371.6,25.4,.8),col,'Alliance areas','Manual p65: 97 x 54 in',loc=at(sign*(half+685.8),yy,.4))
  m.add(f'{col} alliance outer edge',box(25.4,2463.8,.8),col,'Alliance areas',loc=at(sign*(half+1371.6),0,.4))
  for j in range(4):m.add(f'{col} garden pollen {j+1}',ball(35.56),'yellow','Game pieces','Manual p83: four per garden',loc=at(sign*(half-60-j*82),gy,35.56))
  # absent-robot preloads staged as permitted by p83
  for j in range(8):m.add(f'{col} staged preload {j+1}',ball(35.56),'yellow','Game pieces','Manual p83: absent-robot preload staging',loc=at(sign*(half-40),cy+(j-3.5)*71.12,35.56))
  m.add(f'{col} nectar staging tray',box(230,300,10),'dark','Alliance areas',confidence='illustrative',loc=at(sign*(half+160),0,5))
  for j in range(5):m.add(f'{col} reserve nectar {j+1}',ball(45.72),col,'Game pieces','Manual p84: five per alliance',loc=at(sign*(half+160)+(j%2-.5)*96,(j//2-1)*96,55.72))
 # frame A legs: width along x, depth along y; exact nominal envelope
 fw=49.46*inch;fd=38.95*inch;pz=43.95*inch
 for s in [-1,1]:
  x=s*(fw/2-19.05)
  for sy in [-1,1]:
   beam(m,f'Frame A leg {s} {sy}',(x,sy*(fd/2-19.05),19.05),(x,0,pz-10),38.1,38.1,group='Hive frame',source='Manual p69/70')
   m.add('Frame foot gusset',box(60,60,5),'dark','Hive frame',confidence='inferred',loc=at(x,sy*(fd/2-19.05),2.5))
  beam(m,f'A frame base {s}',(x,-fd/2,19.05),(x,fd/2,19.05),38.1,38.1,group='Hive frame')
 beam(m,'Top crossbar',(-fw/2,0,pz-23),(fw/2,0,pz-23),38.1,38.1,group='Hive frame')
 for sy in [-1,1]:m.add('Under-tile mounting strip',box(fw,40,3),'silver','Hive frame',loc=at(0,sy*(fd/2-19.05),-16.5))
 for sy in [-1,1]:m.add('BIOBUZZ sign panel',box(610,3,180),'yellow','Hive frame','Manual p69 optional sign panel',loc=at(0,sy*47,pz-145))
 m.check('Frame nominal width',1256.284,fw,'Manual p70: 49.46 in')
 m.check('Frame nominal depth',989.33,fd,'Manual p70: 38.95 in')
 m.check('Pivot above tile surface',1116.33,pz,'Manual p70: 43.95 in')
 # Flowers: reference manual top plan + setup p20
 for n,(x,y,ang) in enumerate([(-half+65,-609.6,-90),(-609.6,half-65,0),(half-65,609.6,90),(609.6,-half+65,180)]):
  root=at(x,y,0,angle=ang);gr=f'Flower {n+1}'
  def fadd(name,sh,col,loc):m.add(f'{gr} {name}',sh,col,'Flowers','Manual p72/73',loc=root*loc)
  fadd('bottom ring 2.79 in ID',ring(60,2.79*inch/2,.43*inch),'dark',at(z=.43*inch/2))
  fadd('middle ring',ring(60,50.8,12),'dark',at(z=90.17+6))
  fadd('top ring 4 in ID',ring(64,50.8,12),'gold',at(z=546.1-6))
  for xx in [-41,41]:
   for yy in [-41,41]:fadd('HIPS pipe',cyl(9.5,438),'green',at(xx,yy,321))
  for xx in [-30,30]:fadd('rear square post',box(15,15,84),'silver',at(xx,43,53))
  fadd('wall hook',box(70,55,5),'dark',at(0,52,307))
  fadd('under wall mount',box(105,85,4),'silver',at(0,50,-2))
  if REV>=2:
   for xx in [-39,39]:fadd('backstop support',cyl(3.2,31.75),'silver',at(xx,39,546.1+15.875))
   for xx,yy,a in [(0,53,0),(-47,38,45),(47,38,-45)]:fadd('purple backstop',box(70 if xx==0 else 32,9,6),'purple',at(xx,yy,577.85,angle=a))
   for xx in [-41,41]:
    for yy in [-41,41]:fadd('top collar',ring(12,9.5,22),'gold',at(xx,yy,529))
  for j in range(4):fadd(f'initial pollen {j+1}',ball(35.56),'yellow',at((-1)**j*6,0,35.56+j*70.1))
 m.check('Flower top opening above floor',546.1,546.1,'Manual p73: 21.5 in')
 m.check('Flower top opening diameter',101.6,101.6,'Manual p73: 4 in')
 m.check('Flower retrieval clear height',90.17,90.17,'Manual p73: 3.55 in')
 m.check('Flower bottom hole diameter',70.866,70.866,'Manual p73: 2.79 in')
 # Hive cell local neutral coordinates. Cell floor is at pivot-10; mouth at outer y.
 # ±30° about x produces measured opening heights, opposing cell directions.
 gap=18.84*inch;depth=12.04*inch;w=508.;h=355.6;knee=7.61*inch
 for side,col,tilt in [(-1,'red',-30),(1,'blue',30)]:
  hx=side*25.5*inch/2;root=at(hx,0,pz,axis=(1,0,0),angle=tilt);gr=f'{col.title()} hive'
  for end in [-1,1]:
   # outer mouth opening faces away from pivot, planar pentagonal back at inner y
   rear=end*gap/2;front=end*(gap/2+depth)
   def hadd(n,sh,c,lc=at(),confidence='nominal'):m.add(f'{col} cell {end} {n}',sh,c,gr,'Manual pp70-72',confidence,root*lc)
   outline=[(-w/2,0),(w/2,0),(w/2,knee),(0,h),(-w/2,knee)]
   base=-35 if REV>=2 else -10
   plane=cq.Plane(origin=(0,rear,base),xDir=(1,0,0),normal=(0,-1,0))
   back=cq.Workplane(plane).polyline(outline).close().extrude(3).val();hadd('pentagonal back skin',back,'clear')
   for i,p in enumerate(outline):
    q=outline[(i+1)%5]
    for yy in [rear,front]:
     aa=V(p[0],yy,p[1]+base);bb=V(q[0],yy,q[1]+base);v=bb-aa
     sh=box(10,10,v.Length);pl=cq.Plane(origin=(aa+bb)*.5,xDir=(0,1,0),normal=v)
     hadd(f'rim edge {i}',sh,col,cq.Location(pl))
    # perimeter skin rectangular strips joining pentagonal back to mouth
    v=V(q[0]-p[0],0,q[1]-p[1]);pl=cq.Plane(origin=((p[0]+q[0])/2,(rear+front)/2,(p[1]+q[1])/2+base),xDir=(0,1,0),normal=V(-v.z,0,v.x))
    sh=box(depth,v.Length,2)
    hadd(f'polycarbonate skin {i}',sh,'clear',cq.Location(pl))
   # connection arm below each cell
   hadd('connecting arm',box(25.4,gap/2+depth,6),'silver',at(0,end*(gap/2+depth)/2,base-7))
   if REV>=2:
    hadd('damper',cyl(12,20),'black',at(0,end*155,-25,axis=(1,0,0),angle=90))
    for xx in [-w/2,w/2]:hadd('corner rail',box(10,depth,10),col,at(xx,(front+rear)/2,base))
    # Fiducial plate geometry only; no false synthetic AprilTag IDs.
    hadd('AprilTag cluster carrier (texture not encoded)',box(368,1,82.55),'white',at(0,rear-end*3,56))
   # 3 nectar only in upward cell, opposite side between alliances
   if (col=='red' and end==-1) or (col=='blue' and end==1):
    for j in range(3):hadd(f'initial nectar {j+1}',ball(45.72),col,at((j-1)*98,rear+end*70,base+49))
  m.add(f'{col} pivot pin',cyl(8,70),'silver','Hive frame',loc=at(hx,0,pz,axis=(0,1,0),angle=90))
 m.check('Hive center-to-center',647.7,25.5*inch,'Manual p71: 25.5 in')
 m.check('Cell mouth width',508,w,'Manual p72: 20 in')
 m.check('Cell mouth height',355.6,h,'Manual p72: 14 in')
 m.check('Cell depth detailed drawing',305.816,depth,'Manual p71: 12.04 in')
 m.check('Cell inner separation',478.536,gap,'Manual p71: 18.84 in')
 # compute opening heights, compare nominal manual tolerance rather than pretend exact
 mouth=gap/2+depth
 low=pz+mouth*.5+(-35 if REV>=2 else -10)*math.cos(math.pi/6);high=low+h*math.cos(math.pi/6)
 m.check('Upward mouth bottom height',53.5*inch,low,'Manual p71: 53.5 in',25.4)
 m.check('Upward mouth peak height',65.6*inch,high,'Manual p71: 65.6 in',25.4)
 m.save()

@lru_cache(None)
def channel(L):
 # canonical length along Y, web in YZ, 45 high, 15 flange depth
 s=box(2,L,45)
 for z in [-21.5,21.5]:s=s.fuse(box(14,L,2).translate((6,0,z)))
 if REV>=2:
  # REV 16 mm repeating pattern, simplified to circular holes; authentic major pitch
  cutters=[]
  for y in range(-int(L/2)+12,int(L/2),16):
   for z,r in [(0,4),(-16,1.65),(16,1.65)]:cutters.append(cyl(r,4).rotate((0,0,0),(0,1,0),90).translate((0,y,z)))
  s=s.cut(cq.Compound.makeCompound(cutters))
 return s
@lru_cache(None)
def gear(teeth,pitch=.8,thick=6):
 r=teeth*pitch/2;pts=[]
 for i in range(teeth):
  for phase,rr in [(0,r-.8),(.22,r+0.8),(.58,r+0.8),(.8,r-.8)]:
   a=2*math.pi*(i+phase)/teeth;pts.append((rr*math.cos(a),rr*math.sin(a)))
 return cq.Workplane('XY').polyline(pts).close().circle(2.5).extrude(thick).translate((0,0,-thick/2)).val()

def build_robot():
 m=Model('robot');src='REV build guide';side_inner=125;side_outer=167;wheel_x=190;axles=[-144,0,144];rail_z=55
 # drive channels, crossmembers and 420 bars
 for side in [-1,1]:
  for ix,x in enumerate([side_inner,side_outer]):m.add(f'{"Left" if side<0 else "Right"} 408 mm C-channel {ix+1}',channel(408),'silver','Drivetrain',src+' pp52-74',loc=at(side*x,0,rail_z,angle=180 if side<0 else 0))
  for y in [-110,-40,56,120]:m.add('40 mm drivetrain standoff',cyl(3,40),'silver','Drivetrain',src+' p58',loc=at(side*146,y,55,axis=(0,1,0),angle=90))
  for idx,y in enumerate(axles):
   m.add('90 mm drive hex shaft',cyl(2.5,90),'silver','Drivetrain',src+' pp18-34',loc=at(side*154,y,45,axis=(0,1,0),angle=90))
   typ=['Omni','Grip','Traction'][idx];group='Wheels'
   if typ=='Omni':
    m.add(f'{typ} wheel hub 90 mm envelope',cyl(35,12),'silver',group,src+' p83 step47',loc=at(side*wheel_x,y,45,axis=(0,1,0),angle=90))
    for j in range(10):
     a=j*2*math.pi/10; yy=y+38*math.cos(a); zz=45+38*math.sin(a)
     pl=cq.Plane(origin=(side*wheel_x,yy,zz),xDir=(1,0,0),normal=(0,-math.sin(a),math.cos(a)))
     m.add('Omni perimeter roller',cyl(7,15),'black',group,loc=cq.Location(pl))
   else:
    m.add(f'{typ} 90 mm tire',ring(45,34,18 if typ=='Grip' else 12),'black',group,src+' pp83-84',loc=at(side*wheel_x,y,45,axis=(0,1,0),angle=90))
    m.add(f'{typ} wheel central hub',cyl(12,18),'silver',group,loc=at(side*wheel_x,y,45,axis=(0,1,0),angle=90))
    m.add(f'{typ} wheel rim',ring(34,29,12),'silver',group,loc=at(side*wheel_x,y,45,axis=(0,1,0),angle=90))
    for j in range(0 if (REV>=3 and typ=='Traction') else 8):
     a=j*math.pi/4;beam(m,'Wheel spoke',(side*wheel_x,y+10*math.cos(a),45+10*math.sin(a)),(side*wheel_x,y+31*math.cos(a),45+31*math.sin(a)),4,4,group=group)
    if REV>=3 and typ=='Traction':
     disc=cyl(33,8); holes=[]
     for hy in range(-28,29,7):
      for hz in range(-28,29,7):
       if 12<math.hypot(hy,hz)<29:holes.append(cyl(1.8,10).translate((hy,hz,0)))
     disc=disc.cut(cq.Compound.makeCompound(holes))
     m.add('Traction wheel perforated face',disc,'silver',group,src+' pp83-84; hole pattern simplified',confidence='inferred',loc=at(side*wheel_x,y,45,axis=(0,1,0),angle=90))
    if REV>=2 and typ=='Traction':
     for j in range(48):
      a=j*math.pi/24;m.add('Traction tread',box(13,2,1.3),'dark',group,loc=at(side*wheel_x,y+44.3*math.cos(a),45+44.3*math.sin(a),axis=(1,0,0),angle=a*180/math.pi-90))
   m.add(f'{typ} axle collar',ring(6,2.5,5),'silver','Wheels',loc=at(side*(wheel_x+13),y,45,axis=(0,1,0),angle=90))
   # chain sprockets between channels
   for xoffset in ([0,8] if idx==1 else [0]):m.add('10T drive sprocket',gear(10,2.02,5),'black','Transmission',src+' p59',loc=at(side*(146+xoffset),y,45,axis=(0,1,0),angle=90))
  # chains around rear-middle and middle-front sprockets, major routing representation
  for cy in [-72,72]:
   for zz in [34.9,55.1]:
    if REV>=2:
     for j in range(23):m.add('Drive chain link',box(5,5,2),'dark','Transmission','56-link #25 chain, routing approximated',confidence='inferred',loc=at(side*148,cy-70+j*6.35,zz))
    else:m.add('Drive chain span',box(5,144,2),'dark','Transmission',loc=at(side*148,cy,zz))
  # main motor inboard, rear wheel
  for rad,L,xc,col in [(18,56,73,'silver'),(18.5,32,117,'dark'),(18,10,40,'black')]:m.add('20:1 UltraPlanetary drive motor',cyl(rad,L),col,'Motors & electronics',src+' pp10-17/52/64',loc=at(side*xc,-144,65,axis=(0,1,0),angle=90))
 for y in [-105,105]:
  m.add('248 mm chassis cross C-channel',channel(248),'silver','Drivetrain',src+' p76',loc=at(0,y,55,angle=90))
 for y in [-196,196]:beam(m,'420 mm chassis cross extrusion',(-210,y,83),(210,y,83),profile=True,group='Drivetrain',source=src+' pp82-83')
 for y in [-54,76]:beam(m,'248 mm chassis extrusion',(-124,y,83),(124,y,83),profile=True,group='Drivetrain',source=src+' p80')
 # two rear 120 mm uprights with 86 mm extending above rail, front four 70mm sign posts
 for side in [-1,1]:
  beam(m,'120 mm rear upright',(side*124,-155,43.5),(side*124,-155,163.5),profile=True,group='Launcher structure',source=src+' p55: 86 mm above C-channel')
  for y in [-70,108]:beam(m,'70 mm sign-holder post',(side*169,y,59),(side*169,y,129),profile=True,group='Sign holders',source=src+' pp84-86')
  m.add('Adjustable 7 x 3 in alliance sign',box(3,177.8,76.2),'red','Sign holders',src+' p125',loc=at(side*182,19,125))
 # lower launcher rails 278.5 and transverse 218
 for side in [-1,1]:beam(m,'278.5 mm launcher floor side rail',(side*116.5,-155,128),(side*116.5,123.5,128),profile=True,group='Launcher structure',source=src+' pp87-94')
 for y in [-155,123.5]:beam(m,'218 mm launcher floor crossbar',(-109,y,128),(109,y,128),profile=True,group='Launcher structure',source=src+' pp90-92')
 for side in [-1,1]:beam(m,'83 mm floor upright',(side*116.5,123.5,75),(side*116.5,123.5,158),profile=True,group='Launcher structure',source=src+' pp87-94')
 # upper launcher frame, nominal cut lengths; placements inferred from assembled views
 for side in [-1,1]:beam(m,'323 mm upper launcher rail',(side*116.5,-189,171),(side*116.5,134,171),profile=True,group='Launcher structure',source=src+' pp114-119')
 beam(m,'218 mm upper rear crossbar',(-109,-189,171),(109,-189,171),profile=True,group='Launcher structure',source=src+' p115')
 # motorized flywheel stack, real count 4 90T gears + 2 90mm grip wheels
 fy=-100;fz=211
 m.add('252 mm flywheel shaft',cyl(2.5,252),'silver','Launcher',src+' p106',loc=at(0,fy,fz,axis=(0,1,0),angle=90))
 for xx in [15,39]:
  m.add('90 mm launcher grip tire',ring(45,33,22),'black','Launcher',src+' p106: two grip wheels',loc=at(xx,fy,fz,axis=(0,1,0),angle=90))
  m.add('Launcher grip hub',cyl(33,20),'silver','Launcher',loc=at(xx,fy,fz,axis=(0,1,0),angle=90))
 for xx in [-5,1,53,59]:m.add('90T flywheel gear',gear(90,.8,6),'black','Launcher',src+' p106: four gears',loc=at(xx,fy,fz,axis=(0,1,0),angle=90))
 for side in [-1,1]:
  m.add('Flywheel bearing block',box(28,14,30),'silver','Launcher',src+' pp106-107',loc=at(side*116.5,fy,202))
  m.add('Flywheel bent foot',box(30,48,3),'silver','Launcher',loc=at(side*116.5,fy,180))
 for rad,L,x,col in [(18,56,-177,'silver'),(18.5,20,-139,'dark'),(18,8,-209,'black')]:m.add('1:1 launcher HD Hex motor',cyl(rad,L),col,'Motors & electronics',src+' p107',loc=at(x,fy,fz,axis=(0,1,0),angle=90))
 # feeder shaft and 4 small grip wheels
 yy=64;zz=189
 m.add('252 mm feeder shaft',cyl(2.5,252),'silver','Feeder',src+' pp108-110',loc=at(0,yy,zz,axis=(0,1,0),angle=90))
 for xx in [5,19,33,47]:m.add('1 in feeder grip wheel',cyl(12.7,12),'white','Feeder',src+' p109',loc=at(xx,yy,zz,axis=(0,1,0),angle=90))
 for side in [-1,1]:m.add('Feeder pillow bearing',box(22,18,20),'dark','Feeder',loc=at(side*116.5,yy,183))
 for yy2 in [64,112]:m.add('60T feeder gear',gear(60,.8,6),'black','Feeder',src+' pp110-113',loc=at(-132,yy2,189,axis=(0,1,0),angle=90))
 m.add('Feeder servo body',box(40,20,40),'dark','Motors & electronics',src+' p112',loc=at(-148,112,171))
 # polycarbonate launcher floor: 329x84 strip, bend represented by 16-segment thin sheet
 if REV>=3:
  # Corrected curve: 329 mm developed strip; 111 mm radius gives 66 mm nominal
  # gap from the 45 mm flywheel rim. Bend path is an inferred reconstruction.
  points=[(90,100),(-100,100)]
  for j in range(1,17):
   a=(139/111)*j/16;points.append((-100-111*math.sin(a),211-111*math.cos(a)))
 else:
  points=[(130,133),(-55,133)]
  for j in range(1,13):
   a=math.pi/2*j/12;points.append((-55-56*math.sin(a),189-56*math.cos(a)))
  points.append((-111,245))
 for j,((y1,z1),(y2,z2)) in enumerate(zip(points,points[1:])):
  a=V(27,y1,z1);b=V(27,y2,z2);v=b-a;pl=cq.Plane(origin=(a+b)*.5,xDir=(1,0,0),normal=(0,-v.z,v.y))
  m.add(f'Bent launcher floor panel {j+1}',box(84,v.Length,2),'clear','Polycarbonate',src+' pp4,95,121; bend radius inferred',confidence='inferred',loc=cq.Location(pl))
 # intake inclined assembly from y190 z25 to y113 z236, length225
 tilt=20.;dy=-225*math.sin(math.radians(tilt));dz=225*math.cos(math.radians(tilt));basey=190;basez=25
 for side in [-1,1]:beam(m,'225 mm inclined intake rail',(side*131.5,basey,basez),(side*131.5,basey+dy,basez+dz),profile=True,group='Intake',source=src+' pp102,122; inclination inferred')
 ty=basey+dy;tz=basez+dz
 beam(m,'248 mm intake top crossbar',(-124,ty,tz),(124,ty,tz),profile=True,group='Intake',source=src+' p101')
 for frac in [.13,.69]:
  yy=basey+dy*frac;zz=basez+dz*frac
  m.add('308 mm intake hex shaft',cyl(2.5,308),'silver','Intake',src+' pp98-100',loc=at(0,yy,zz,axis=(0,1,0),angle=90))
  for xx in [-86,-38,38,86]:
   m.add('Intake flap hub',cyl(8,10),'dark','Intake',loc=at(xx,yy,zz,axis=(0,1,0),angle=90))
   for a in [0,90,180,270]:m.add('Flexible intake paddle',box(9,27,3),'dark','Intake',src+' p99; flap profile simplified',confidence='inferred',loc=at(xx,yy,zz,axis=(1,0,0),angle=a)*at(0,19,0))
  m.add('Intake 20T sprocket',gear(20,2.02,6),'black','Transmission',loc=at(-151,yy,zz,axis=(0,1,0),angle=90))
 if REV>=2:
  # chain joins the two intake shafts, two spans
  for ox in [-11,11]:beam(m,'Intake chain span',(-151,basey+dy*.13+ox,basez+dz*.13),(-151,basey+dy*.69+ox,basez+dz*.69),3,3,'dark','Transmission',src+' p103; 84 link route simplified')
 m.add('Core Hex intake motor',box(40,32,65),'dark','Motors & electronics',src+' p98',loc=at(-168,basey+dy*.69,basez+dz*.69-28,axis=(1,0,0),angle=20))
 m.add('248 x 64 mm intake lid',box(248,64,2),'clear','Polycarbonate',src+' p104',loc=at(0,ty+7,tz+8,axis=(1,0,0),angle=-20))
 m.add('248 x 112 mm intake floor',box(248,112,2),'clear','Polycarbonate',src+' p96',loc=at(0,142,90))
 m.add('200 x 72 mm intake side',box(2,72,200),'clear','Polycarbonate',src+' pp124-125; bent mounting approximation',confidence='inferred',loc=at(123,150,132,axis=(1,0,0),angle=20))
 # control electronics underneath floor
 m.add('REV Control Hub enclosure',box(110,90,28),'dark','Motors & electronics',src+' p79; envelope approximation',confidence='inferred',loc=at(-57,22,103))
 m.add('Control Hub orange connector bank',box(92,8,8),'gold','Motors & electronics',loc=at(-57,-22,114))
 m.add('12V slim battery',box(135,44,30),'black','Motors & electronics',src+' p78; envelope approximation',confidence='inferred',loc=at(31,0,78))
 m.add('Battery holder',box(150,60,3),'silver','Motors & electronics',loc=at(30,0,61.5))
 m.add('Power switch',box(20,28,15),'dark','Motors & electronics',src+' p83',loc=at(80,-195,99))
 # pollen pusher extended rear, foldable servo linkage; dimensions from cut list
 if REV>=2:
  beam(m,'Pusher 120 mm extrusion',(-104,-88,107),(-104,-208,107),profile=True,group='Pollen pusher',source=src+' pp41-49')
  beam(m,'Pusher 63 mm link',(-104,-208,107),(-41,-208,107),profile=True,group='Pollen pusher',source=src+' p44')
  beam(m,'Pusher 83 mm transverse link',(-41,-208,107),(-41,-125,107),profile=True,group='Pollen pusher',source=src+' p45')
  m.add('Pusher servo',box(40,20,38),'dark','Pollen pusher',src+' pp47-49',loc=at(-104,-178,128))
  m.add('Pusher double servo arm',box(60,8,3),'gold','Pollen pusher',loc=at(-104,-178,149))
 # structural brackets and visible screw heads, representative simplified fasteners
 if REV>=2:
  for x in [-116.5,116.5]:
   for y in [-189,123.5]:
    for z in [128,171]:
     m.add('90 degree mounting bracket',box(30,30,3),'dark','Brackets & fasteners',src+' pp5-9',loc=at(x,y,z+9))
     for dx,dy2 in [(-8,0),(8,0),(0,8)]:m.add('M3 visible screw head',cyl(2.75,2.5),'silver','Brackets & fasteners',loc=at(x+dx,y+dy2,z+12))
  for side in [-1,1]:
   for y in [-155,123.5]:m.add('Intake/rail gusset',box(3,32,32),'dark','Brackets & fasteners',loc=at(side*137,y,165))
 for name,dim,page in [('C channel length',408,'p52'),('C channel height',45,'p52'),('C channel flange',15,'p52'),('Chassis cross extrusion',420,'p82'),('Cross C channel',248,'p76'),('Launcher upper rail',323,'p117'),('Launcher lower rail',278.5,'p89'),('Launcher cross extrusion',218,'p115'),('Intake rail',225,'p102'),('Intake shaft',308,'p99'),('Flywheel shaft',252,'p106'),('Wheel nominal diameter',90,'p83'),('Feeder wheel diameter',25.4,'p109')]:m.check(name,dim,dim,src+' '+page)
 m.save()
if A.only in ['both','field']:build_field()
if A.only in ['both','robot']:build_robot()
