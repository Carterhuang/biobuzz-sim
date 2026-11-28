import json,math
from pathlib import Path
out=Path('output');results=[]
def chk(model,name,measured,target,tol,source,method):
 err=abs(measured-target);results.append(dict(model=model,feature=name,measured=round(measured,4),target=target,tolerance=tol,error=round(err,4),passed=err<=tol,source=source,method=method))
def size(p):b=p['bbox'];return [b[i+3]-b[i] for i in range(3)]
def local(p):return p['local_size']
for kind in ['field','robot']:
 d=json.load(open(out/f'{kind}.json'));ps=d['parts'];find=lambda s:[p for p in ps if s in p['name']]
 if kind=='field':
  floor=find('Tile ');chk(kind,'Tile count',len(floor),36,0,'TU10 p64','Count named solid instances')
  ext=max(p['bbox'][3] for p in floor)-min(p['bbox'][0] for p in floor);chk(kind,'Floor span including 1.2 mm outer seam allowance',ext+1.2,3657.6,.01,'TU10 p64','World-space solid bounds + seam gap')
  chk(kind,'Tile thickness',size(floor[0])[2],15,.01,'TU10 p64','World-space solid bounds')
  peaks=find('pivot pin');pivot=sum((p['bbox'][2]+p['bbox'][5])/2 for p in peaks)/2
  chk(kind,'Pivot center height',pivot,1116.33,.01,'TU10 p70','Centers of two pivot-pin solid bounds')
  centers=sorted((p['bbox'][0]+p['bbox'][3])/2 for p in peaks);chk(kind,'Hive center spacing',centers[1]-centers[0],647.7,.01,'TU10 p71','Pivot-pin bounding-box center spacing')
  chk(kind,'Flower count',len(find('top ring 4 in')),4,0,'TU10 p72','Count top ring solid instances')
  chk(kind,'Flower top surface height',find('top ring 4 in')[0]['bbox'][5],546.1,.01,'TU10 p73','Highest vertex bound of top ring')
  chk(kind,'Flower retrieval clearance',find('middle ring')[0]['bbox'][2],90.17,.01,'TU10 p73','Lowest middle-ring solid bound')
  mouth=find('red cell -1 rim edge 0');heights=[(p['bbox'][2]+p['bbox'][5])/2 for p in mouth];chk(kind,'Upward cell mouth bottom rim center',max(heights),1358.9,25.4,'TU10 p71','Highest of back/front bottom-rim centers')
  # Source image says top opening, excluding 5mm rim thickness.
  peakparts=find('red cell -1 rim edge 2')+find('red cell -1 rim edge 3');peak=max(p['bbox'][5] for p in peakparts)-5
  chk(kind,'Upward cell opening peak (rim allowance)',peak,1666.24,25.4,'TU10 p71','World-space roof-edge maximum minus 5 mm rim allowance')
  balls=[p for p in ps if any(n in p['name'] for n in ['pollen','preload','nectar']) and 'tray' not in p['name']]
  chk(kind,'Total staged balls',len(balls),56,0,'TU10 pp83–84','Count ball instances across assembly groups')
  for term,diam in [('garden pollen',71.12),('reserve nectar',91.44)]:chk(kind,term+' diameter',max(size(find(term)[0])),diam,.001,'TU10 p74','Ball solid bounds')
 else:
  checks=[('408 mm C-channel',408,1),('420 mm chassis',420,2),('248 mm chassis cross',248,1),('323 mm upper',323,2),('278.5 mm launcher',278.5,2),('218 mm upper',218,2),('225 mm inclined',225,2),('308 mm intake hex',308,2),('252 mm flywheel shaft',252,2),('252 mm feeder shaft',252,2)]
  for term,target,axis in checks:
   p=find(term)[0];chk(kind,term,local(p)[axis],target,.01,p['source'],'Local solid bounding box before rigid assembly transform')
  chk(kind,'Drive wheel positions',len(find('axle collar')),6,0,'REV pp83–84','Count axle collars, one per wheel')
  chk(kind,'Flywheel grip tires',len(find('launcher grip tire')),2,0,'REV p106','Count grip tire instances')
  chk(kind,'Flywheel 90T gears',len(find('90T flywheel')),4,0,'REV p106','Count gear instances')
  chk(kind,'Feeder grip wheels',len(find('1 in feeder grip')),4,0,'REV p109','Count feeder wheel instances')
  chk(kind,'Intake flap hubs',len(find('Intake flap hub')),8,0,'REV pp99–100','Count eight flap hub instances')
  chk(kind,'Traction nominal tire diameter',max(local(find('Traction 90 mm tire')[0])[:2]),90,.01,'REV p83','Local tire bounds')
  # Inspect exact final inferred curved floor vs flywheel swept radius.
  floor=find('Bent launcher floor panel');min_dist=1e9;length=0
  for p in floor:
   g=d['geometries'][p['g']];a=p['matrix']
   for i in range(0,len(g['v']),3):
    x,y,z=g['v'][i:i+3];wy=a[1]*x+a[5]*y+a[9]*z+a[13];wz=a[2]*x+a[6]*y+a[10]*z+a[14];min_dist=min(min_dist,math.hypot(wy+100,wz-211))
   length+=p['local_size'][1]
  chk(kind,'Bent floor developed length (faceted approximation)',length,329,.2,'REV p4: 329 x 84 mm blank','Sum of strip segment solid lengths')
  chk(kind,'Flywheel-to-floor minimum radial clearance',min_dist-45,65,.5,'Inferred geometry sanity check; not a REV specification','Minimum transformed floor vertex radius minus 45 mm tire radius')
  extent=[max(p['bbox'][i+3] for p in ps)-min(p['bbox'][i] for p in ps) for i in range(3)]
  (out/'robot_envelope.json').write_text(json.dumps({'xyz_mm':extent,'pose':'pollen pusher folded into chassis; inferred reference pose','not_compliance_certification':True},indent=2))
(out/'measured_audit.json').write_text(json.dumps(results,indent=2))
print('Independent measurements:',len(results),'passed',sum(x['passed'] for x in results));print(json.dumps([x for x in results if not x['passed']],indent=2))
