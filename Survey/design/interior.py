"""Blender 5: render one furniture proposal, reading only geometry and colors."""
import bpy,sys,math,json,os,random,hashlib
from pathlib import Path
from math import sin,cos,pi
from mathutils import Vector
import bmesh
args=sys.argv[sys.argv.index('--')+1:]
source=Path(args[0]);quality=args[1] if len(args)>1 else 'normal'
assert source.name.split('_')[1].split('.')[0]==hashlib.sha256(source.read_bytes()).hexdigest()[:20]
obj=json.loads(source.read_text('utf8'));assert obj['format']==1
scene=bpy.context.scene
bpy.ops.wm.read_factory_settings(use_empty=True)
scene=bpy.context.scene
scene.render.engine='CYCLES';scene.cycles.device='CPU'
pref=bpy.context.preferences.addons['cycles'].preferences
for backend in ['OPTIX','CUDA','HIP','METAL','ONEAPI']:
 try:
  pref.compute_device_type=backend;pref.refresh_devices()
  if not any(d.type==backend for d in pref.devices):continue
  for d in pref.devices:d.use=d.type==backend
  scene.cycles.device='GPU';break
 except Exception:pass
print('RENDER DEVICE',scene.cycles.device,flush=True)
scene.render.resolution_x=1920 if quality!='test' else 1024
scene.render.resolution_y=1080 if quality!='test' else 576
scene.render.resolution_percentage=100
scene.render.image_settings.file_format='JPEG';scene.render.image_settings.quality=96
scene.render.film_transparent=False
scene.cycles.samples={'test':12,'normal':72,'film':172}.get(quality,72)
scene.cycles.use_adaptive_sampling=True;scene.cycles.adaptive_threshold=.017;scene.cycles.use_denoising=True
scene.cycles.max_bounces=8;scene.cycles.diffuse_bounces=5;scene.cycles.glossy_bounces=4;scene.cycles.sample_clamp_indirect=5
scene.view_settings.view_transform='AgX'
try:scene.view_settings.look='AgX - Medium High Contrast'
except Exception:pass
scene.view_settings.exposure=[-1.32,-2.06,-1.67][obj['mode']]
def srgb(col):
 def decode(n):
  x=n/255;return x/12.92 if x<=.04045 else ((x+.055)/1.055)**2.4
 return [decode(int(col[i:i+2],16))for i in [1,3,5]]
def mix(c1,c2,a=.5):
 return '#'+''.join('%02x'%round(int(c1[i:i+2],16)*(1-a)+int(c2[i:i+2],16)*a)for i in [1,3,5])
def mat(name,hex,rough=.63,metal=.0,emit=0,noise=0,grain=False):
 m=bpy.data.materials.new(name);m.diffuse_color=(*srgb(hex),1);m.use_nodes=True
 nodes=m.node_tree.nodes;links=m.node_tree.links;bs=nodes.get('Principled BSDF')
 bs.inputs['Base Color'].default_value=(*srgb(hex),1);bs.inputs['Roughness'].default_value=rough;bs.inputs['Metallic'].default_value=metal
 if emit:
  bs.inputs['Emission Color'].default_value=(*srgb(hex),1);bs.inputs['Emission Strength'].default_value=emit
 if noise:
  tex=nodes.new('ShaderNodeTexCoord');n=nodes.new('ShaderNodeTexNoise')
  sc=nodes.new('ShaderNodeVectorMath');sc.operation='MULTIPLY';sc.inputs[1].default_value=(1.1,9.,4.)if grain else(1,1,1)
  links.new(tex.outputs['Object'],sc.inputs[0]);links.new(sc.outputs[0],n.inputs[0])
  n.inputs['Scale'].default_value=noise;n.inputs['Detail'].default_value=5.;n.inputs['Roughness'].default_value=.67
  if grain:n.inputs['Distortion'].default_value=.77
  ramp=nodes.new('ShaderNodeValToRGB');ramp.color_ramp.elements[0].position=.22;ramp.color_ramp.elements[1].position=.81
  for k,g in enumerate([.64,1.27]if grain else[.86,1.093]):ramp.color_ramp.elements[k].color=(*[min(1,t*g)for t in srgb(hex)],1.)
  links.new(n.outputs['Fac'],ramp.inputs[0]);links.new(ramp.outputs[0],bs.inputs[0])
  bump=nodes.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.22 if grain else .16;bump.inputs['Distance'].default_value=.0014 if grain else .00079
  links.new(n.outputs['Fac'],bump.inputs['Height']);links.new(bump.outputs[0],bs.inputs['Normal'])
 return m
scheme=obj['mode'];colors=obj['colors'];rng=random.Random(979+scheme)
paint=mat('Limewash',colors[0],.78,noise=38)
white=mat('Warm white','#f4f2ec',.45);warm=mat('Pale clay','#e2d6c0',.62);black=mat('Black steel','#233235',.38,.48)
ink=mat('Ink','#1a2a2e',.52);bronze=mat('Brushed brass','#b58751',.29,.74)
steel=mat('Aluminium','#a5aca8',.26,.83);accent=mat('Fitted millwork',colors[2],.47)
seat=mat('Upholstery',colors[2],.85,noise=212);felt=mat('Felt','#c5b499',.83,noise=260)
cream=mat('Boucle','#f1e9d7',.97,noise=180);rust=mat('Saddle','#c17342',.62,noise=77)
linen=mat('Linen','#ede8df',.94,noise=230);cloth=mat('Forest linen','#39625a',.84,noise=142)
oak=mat('Oiled oak',['#c7996e','#d8b391','#a07750'][scheme],.50,noise=4,grain=True)
ash=mat('Solid ash','#785336',.39,noise=4,grain=True)
woodprint=mat('Cabinet face','#c39771',.5,noise=7,grain=True)
floor0=mix(colors[1],['#c4a17a','#d6c9b6','#a29b92'][scheme],.44)
floors=[mat('Floor '+str(i),mix(floor0,['#161718','#ffffff'][i%2],i*.014),.48 if scheme<2 else .78,noise=6 if scheme<2 else 138,grain=scheme<2)for i in range(8)]
plaster=mat('Recess','#7a7c75',.55);darkwood=mat('Charcoal wood','#263938',.52,noise=4,grain=True)
glass=mat('Glazed panels','#adced7',.20,.26);glow=mat('Softbox','#fff2d5',.28,emit=5.2)
sky=mat('Diffuse sky','#d5e9ef',.25,emit=2.25);glint=mat('Monitor pixels','#26404c',.27,emit=.18)
green=[mat('Foliage '+str(i),t,.5,noise=32) for i,t in enumerate(['#366343','#809d4e','#559064','#2b4d35','#57733c'])]
collection=bpy.data.collections.new('Pinea Survey · Design study');scene.collection.children.link(collection)
def place(mesh,ma,location,rz=0,name=None,soft=0):
 ob=bpy.data.objects.new(name or ma.name,mesh);collection.objects.link(ob);ob.location=location
 ob.rotation_euler.z=rz;ob.data.materials.append(ma)
 if soft>.0002:
  bevel=ob.modifiers.new('Soft corners','BEVEL');bevel.width=soft;bevel.segments=3 if soft<.025 else 6;bevel.limit_method='ANGLE';bevel.harden_normals=True
  ob.modifiers.new('Faces','WEIGHTED_NORMAL')
 return ob
def box(x,y,z,a,b,h,ma,r=.005,u=0,name=None):
 if min(a,b,h)<.0004:return
 q=a/2;v=b/2;k=h/2
 mesh=bpy.data.meshes.new('Box')
 mesh.from_pydata([(-q,-v,-k),(q,-v,-k),(q,v,-k),(-q,v,-k),(-q,-v,k),(q,-v,k),(q,v,k),(-q,v,k)],[],[(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)])
 return place(mesh,ma,(x,y,z),u,name,min(r,q*.98,v*.98,k*.98))
def tube(p0,p1,r,ma,r1=None,sides=18):
 v=Vector(p1)-Vector(p0);m=bpy.data.meshes.new('Tube')
 bm=bmesh.new();bmesh.ops.create_cone(bm,cap_ends=True,cap_tris=False,segments=sides,radius1=r,radius2=r1 if r1!=None else r,depth=v.length)
 bm.to_mesh(m);bm.free()
 for poly in m.polygons:poly.use_smooth=len(poly.vertices)==4
 ob=place(m,ma,(Vector(p1)+Vector(p0))*.5);ob.rotation_euler=v.to_track_quat('Z','Y').to_euler()
 return ob
def oval(x,y,z,rx,ry,rz,ma,tilt=0,spin=0):
 m=bpy.data.meshes.new('Rounded');bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=18,v_segments=10,radius=1)
 bm.to_mesh(m);bm.free()
 for q in m.polygons:q.use_smooth=True
 ob=place(m,ma,(x,y,z));ob.scale=(rx,ry,rz);ob.rotation_euler=(0,tilt,spin);return ob
def light(center,target,power,w,h,color=(1,.95,.86),name='Area'):
 d=bpy.data.lights.new(name,'AREA');d.shape='RECTANGLE';d.size=w;d.size_y=h;d.energy=power;d.color=color
 o=bpy.data.objects.new(name,d);collection.objects.link(o);o.location=center;o.rotation_euler=(Vector(target)-Vector(center)).to_track_quat('-Z','Y').to_euler()
 return o
world=bpy.data.worlds.new('Cool day');scene.world=world;world.use_nodes=True
world.node_tree.nodes.get('Background').inputs['Color'].default_value=(.72,.86,1.,1)
world.node_tree.nodes.get('Background').inputs['Strength'].default_value=1.36
def words(line,x,y,z,u,w,ma):
 gr=bpy.data.curves.new('Identity','FONT');gr.body=line;gr.align_x='CENTER';gr.align_y='CENTER';gr.extrude=.004;gr.bevel_depth=.0008;gr.space_character=1.23
 ob=place(gr,ma,(x,y,z));ob.rotation_euler=(pi/2,0,u);gr.size=w
 return ob
def plant(x,y,z,s=1):
 tube((x,y,z),(x,y,z+s*.41),s*.157,warm,s*.21,36)
 tube((x,y,z+s*.385),(x,y,z+s*.414),s*.212,cream,s*.212,36)
 tube((x,y,z+s*.414),(x,y,z+s*.418),s*.189,ash,None,36)
 for i in range(18):
  a=i*2.3999;t=rng.uniform(.10,.285)*s;h=rng.uniform(.525,1.34)*s
  start=(x+.041*s*cos(a),y+.041*s*sin(a),z+.412*s);end=(x+t*cos(a),y+t*sin(a),z+h)
  tube(start,end,s*.006,green[0],s*.0029,6)
  for j in range(2):
   m=a+(-.35 if j==0 else .51)
   tx=end[0]+s*.048*cos(m);ty=end[1]+s*.048*sin(m)
   oval(tx,ty,end[2]-j*.146*s,.128*s,.054*s,.0105*s,rng.choice(green),-.60+j*.23,m)
x0,y0,x1,y1=obj['bounds'];W=x1-x0;D=y1-y0;H=obj['parts']['height']
# Keep the camera inside the measured room, even on a smaller subsequent capture.
assert .4<W<130 and .4<D<130 and 2.0<H<5 and len(obj['items'])<2450
xx,yy=obj['axes']
rooms=[]
for i,(l,r)in enumerate(zip(xx,xx[1:])):
 for j,(b,t)in enumerate(zip(yy,yy[1:])):
  n=[o for o in obj['items'] if l<o['x']<r and b<o['y']<t]
  if n:rooms.append([l,r,b,t,n])
assert rooms
rooms.sort(key=lambda o:sum(1 for a in o[-1]if a['kind']in('sofa','island','desk'))*4+len(o[-1])*.08+o[2]*.10,reverse=True)
l,r,b,t,items=rooms[0 if len(args)<3 else int(args[2])%len(rooms)]
length=r-l;width=t-b;mx=(l+r)/2;my=(t+b)/2
# Floor planks / broad modular tiles. The underlying grid belongs only to this job.
box((x0+x1)/2,(y0+y1)/2,-.091,W+.23,D+.23,.156,plaster)
A,B=(2.4,.26) if scheme==0 else (.94,.94)if scheme==1 else(.75,.75)
for j in range(math.ceil(D/B)):
 v=y0+j*B;d=min(B,y1-v)
 u=x0-(j%3)*.67 if scheme==0 else x0
 while u<x1:
  p=max(u,x0);q=min(u+A,x1)
  box((p+q)/2,v+d*.5,-.009,q-p-.0014,d-.0014,.018,rng.choice(floors),.0006)
  u+=A
box((x0+x1)/2,(y0+y1)/2,H+.06,W+.35,D+.35,.12,white,.004)
for wall in obj['parts']['walls']:
 horizontal=wall['axis']==1;at=wall['at']
 def pos(u,v,z):return (u,at+v,z)if horizontal else(at+v,u,z)
 def run(lo,hi,a,h,ma,v=0,th=.175,round=.004):
  box(*pos((lo+hi)/2,v,(a+h)/2),hi-lo if horizontal else th,th if horizontal else hi-lo,h-a,ma,round)
 def full(a,b):
  if b-a<.001:return
  run(a,b,0,H,paint);run(a,b,.004,.095,white,0,.20)
  run(a,b,H-.104,H-.04,white,0,.224)
 last=wall['lo']-.092
 for o in wall['parts']:
  a,f=o['a'],o['b'];u=(a+f)*.5;span=f-a;base=o['base'];cap=o['top']
  full(last,a);last=f;door=o['kind']=='door';win=o['kind']=='window'
  if base>.01:fullheight=base;run(a,f,0,base,paint);run(a,f,0,.094,white,0,.20);run(a-.04,f+.04,base-.064,base,oak,0,.36)
  if door and o['glass']and wall['inside']:
   run(a,f,cap,H,glass,0,.04);run(a,a+.056,cap,H,ink);run(f-.056,f,cap,H,ink)
  else:run(a,f,cap,H,paint)
  tint=oak if door and not o['glass']else black
  for k in (a,f):run(k-.033,k+.033,base,cap+.034,tint,0,.208)
  run(a,f,cap-.045,cap+.034,tint,0,.208)
  side=1 if (abs(at-(y0 if horizontal else x0))<.11 or wall['inside'])else -1
  if win:
   run(a,f,base,base+.057,black,0,.185)
   n=max(2,int(span/.60))
   for k in range(1,n):run(a+span*k/n-.019,a+span*k/n+.019,base,cap,black,0,.095)
   run(a,f,cap-.475,cap-.432,black,0,.11)
   run(a,f,base,cap,sky,-side*.37,.015)
   light(pos(u,side*.145,(base+cap)*.5),pos(u,side*3.25,max(.4,base-.25)),240*span*(cap-base),span,cap-base,(.79,.92,1.),'Daylight')
   run(a-.156,f+.156,cap+.11,cap+.161,black,side*.172,.055)
   if scheme!=1:
    for end in [a-.05,f-.20]:
     for j in range(7):
      run(end+.037*j,end+.037*j+.075,max(.07,base-.33),cap+.11,linen,side*(.16+.038*cos(j*1.8)),.075,.035)
   else:
    for j in range(8):run(a,f,cap-.064*(j+1),cap-.064*(j+1)+.024,linen,side*.124,.08)
  elif door:
   count=2 if o['desc']=='双开门'else 1
   for j in range(count):
    op=(span-.057)/count;hinge=a+.024 if not j else f-.024
    alpha=(0 if horizontal else pi/2)+(pi if j else 0)+(1 if horizontal else -1)*(1 if j==0 else -1)*side*(1.02 if count==2 else .91)
    X,Y,Z=pos(hinge,0,0)
    def leaf(p,q,z,w,d,h,material,soft=.007):
     box(X+p*cos(alpha)-q*sin(alpha),Y+p*sin(alpha)+q*cos(alpha),z,w,d,h,material,soft,alpha)
    leaf(op*.5,0,cap/2,op,.042,cap-.08,glass if o['glass']else oak)
    for p in (.022,op-.022):leaf(p,0,cap*.5,.047,.065,cap-.07,tint)
    for p in (.058,cap-.091):leaf(op*.5,0,p,op,.068,.072,tint)
    for q in [-.068,.068]:
     leaf(op-.095,q,1.045,.034,.039,.33,bronze,.01)
     for z in [.92,1.17]:leaf(op-.095,q*.55,z,.027,.063,.035,bronze)
 full(last,wall['hi']+.092)
def furnish(item):
 k=item['kind'];a=item['w'];d=item['d'];xx=item['x'];yy=item['y'];rot=pi/2*item['rot']
 ca=cos(rot);sa=sin(rot);r=a*.5;v=d*.5
 def p(x,y,z):return(xx+x*ca-y*sa,yy+x*sa+y*ca,z)
 def part(x,y,z,w,g,h,ma,bv=.008,u=0):return box(*p(x,y,z),w,g,h,ma,bv,rot+u)
 def cyl(x,y,z,z1,r,ma,r1=None,n=32):return tube(p(x,y,z),p(x,y,z1),r,ma,r1,n)
 def foot(x,y,z,y1,base,rad,ma):tube(p(x,y,z),p(x,y1,base),rad,ma)
 def books(x,y,z,rot=0):
  for j,m in enumerate([ash,linen,accent]):part(x,y,z+.013+j*.027,.268-j*.016,.174,.024,m,.004,rot+j*.09)
 def mug(x,y,z):
  cyl(x,y,z,z+.115,.038,cream,.047)
  cyl(x,y,z+.114,z+.117,.04,ash)
 if k=='plant':
  plant(xx,yy,0,max(.78,a*2.2));return
 if k in ('rug','roundrug'):
  if k=='rug':
   part(0,0,.0075,a,d,.015,felt,.007)
   for j in [-1,1]:
    part(j*(r-.042),0,.0148,.012,d-.06,.002,linen,.0006);part(0,j*(v-.042),.0148,a-.06,.012,.002,linen,.0006)
  else:
   cyl(0,0,.001,.015,a/2,felt,None,112)
   cyl(0,0,.014,.017,a/2-.059,linen,None,112)
  return
 if k in ('chair','stool'):
  if k=='chair':
   for s in (-1,1):
    for e in (-1,1):
     tube(p(s*(r-.035),e*(v-.039),.022),p(s*.162,e*.153,.439),.016,black,.021,15)
    tube(p(s*.18,-v+.05,.342),p(s*.179,-v-.046,.833),.015,black)
   part(0,0,.442,a-.038,d-.034,.072,black,.032)
   part(0,0,.48,a-.047,d-.04,.094,seat,.046)
   q=part(0,-v+.005,.761,a-.047,.098,.347,seat,.048);q.rotation_euler.x=.101
   for s in [-1,1]:
    part(s*(r-.017),0,.638,.034,.336,.038,oak if scheme==0 else black,.015)
    part(s*(r-.017),-.027,.552,.028,.054,.171,black,.01)
  else:
   cyl(0,0,.546,.586,.235,oak);cyl(0,0,.578,.65,.223,seat)
   for j in range(4):
    k=j*math.pi/2+.785;s=sin(k);c=cos(k)
    tube(p(.195*c,.195*s,.018),p(.141*c,.141*s,.573),.02,black)
   part(0,-.143,.219,.28,.024,.022,bronze)
  return
 if k in ('desk','bench','island'):
  z=.918 if k=='bench' else .758
  for s in (-1,1):
   if k=='desk':
    for j in [-1,1]:part(s*(r-.081),j*(v-.066),z*.5,.048,.051,z-.047,black)
    part(s*(r-.081),0,.083,.05,d-.085,.043,black)
   else:
    part(s*(r-.33),0,z*.5,.132,d*.74,z-.046,accent,.034)
    part(s*(r-.39),0,.079,.156,d*.82,.048,bronze,.018)
  part(0,0,z-.078,a-.19,d-.153,.079,black)
  part(0,0,z-.027,a,d,.054,white if k=='desk'else oak,.014)
  if k=='desk':
   part(r-.279,.04,.345,.403,d-.14,.68,white,.016)
   for j in range(3):
    part(r-.279,-v+.118,.171+j*.202,.392,.041,.192,accent)
    part(r-.279,-v+.083,.224+j*.202,.133,.023,.014,steel)
   part(0,v-.217,z+.021,.241,.148,.038,steel)
   part(0,v-.198,z+.174,.066,.058,.342,steel)
   part(0,v-.238,z+.374,.721,.053,.411,black,.014)
   part(0,v-.269,z+.376,.692,.012,.369,glint,.004)
   for j in range(5):part(-.16,v-.278,z+.45-j*.031,.237-j*.022,.003,.008,steel,.0006)
   part(-.053,-.169,z+.012,.427,.126,.019,ink)
   for j in range(4):part(-.07,-.209+.028*j,z+.024,.375,.019,.006,black,.003)
   oval(*p(.258,-.162,z+.023),.033,.059,.024,black,0,rot)
   if rng.random()>.46:plant(*p(-r+.16,v-.148,z),.265)
   else:books(-r+.179,-.012,z,.2)
   if rng.random()>.52:mug(r-.169,-v+.199,z)
  else:
   for i in [-1,1]:
    part(i*a*.256,0,z+.004,.755,.489,.008,ash if k=='bench'else warm)
    if k=='bench':
     part(i*a*.256,0,z+.101,.42,.266,.179,accent,.037)
     part(i*a*.256,0,z+.262,.119,.14,.169,black)
     part(i*a*.256,0,z+.377,.24,.183,.137,cream,.024)
    else:
     part(i*a*.256,.047,z+.021,.368,.268,.026,steel,.009)
     part(i*a*.256,.035,z+.038,.288,.12,.008,ink)
     q=part(i*a*.256,.171,z+.134,.369,.017,.233,black,.006);q.rotation_euler.x=-.167
     mug(i*a*.256+.496,.15*i,z)
   plant(*p(0,0,z),.332);books(-.34,-.12,z)
   for j in [-1,1]:
    for q in [-1,1]:
     X,Y,Z=p(j*.96,q*.12,0)
     tube((X,Y,2.285),(X,Y,H-.053),.006,black)
   part(0,0,2.302,a*.79,.31,.125,ink,.026)
   part(0,0,2.236,a*.762,.267,.009,glow,.003)
   light(p(0,0,2.216),p(0,0,.07),79,a*.701,.19)
  return
 if k in ('rack','cab'):
  part(0,0,.087,a-.094,d-.103,.151,ink)
  part(0,0,.441,a,d,.65,oak if scheme==2 else accent,.012)
  part(0,0,.802,a+.034,d+.016,.067,oak if scheme==0 else white)
  count=max(2,round(a/.53))
  for j in range(count):
   xx1=((j+.5)/count-.5)*a
   for sign in [-1,1]:
    part(xx1,sign*v,.452,a/count-.009,.019,.62,oak if scheme==2 else accent,.004)
    part(xx1,sign*(v+.02),.686,.11,.028,.016,bronze,.006)
  if k=='rack':
   part(0,-v+.056,1.402,a,.096,1.224,accent)
   for j in range(3):
    hh=.854+j*.51
    part(0,0,hh,a,d,.041,woodprint)
    if j==2:continue
    for n in range(7):
     part((n-3)*.39,.025,hh+.145,.302,.21,.233,[warm,linen,white,rust,ink][(j*2+n)%5])
     part((n-3)*.39,.13,hh+.16,.078,.017,.035,white)
  else:
   books(-a*.28,0,.837);plant(*p(a*.31,0,.839),.378)
   cyl(-.03,.018,.838,1.1,.081,white,.064)
   cyl(.194,.04,.838,1.002,.058,rust,.073)
  return
 if k in ('sofa','lounge'):
  fab=cream if k=='sofa' else rust
  for i in [-1,1]:
   for j in [-1,1]:part(i*(r-.151),j*(v-.127),.072,.075,.075,.124,ash)
   part(i*(r-.097),0,.394,.194,d,.531,fab,.082)
  part(0,0,.237,a-.08,d-.065,.25,fab,.096)
  part(0,-v+.097,.562,a-.072,.198,.61,fab,.075)
  n=3 if a>2.28 else 2 if a>1.4 else 1
  for j in range(n):
   u=((j+.5)/n-.5)*(a-.373)
   part(u,.086,.381,(a-.381)/n-.008,d-.193,.185,fab,.089)
   q=part(u,-v+.216,.682,(a-.364)/n-.017,.203,.475,fab,.099);q.rotation_euler.x=.135
  if k=='sofa':
   for j,col in [(-1,cloth),(1,rust)]:
    q=part(j*(r-.429),.005,.633,.407,.183,.404,col,.086,u=.232*j)
    q.rotation_euler.x=.32;q.rotation_euler.y=.219*j
  return
 if k=='round':
  top=.456 if a>.55 else .528
  cyl(0,0,.018,top-.052,r*.51,ash,r*.57,64)
  cyl(0,0,top-.049,top,r,oak if a>.6 else white,None,96)
  if a>.6:books(-.124,.027,top,.386);mug(.14,.103,top)
  return
 if k=='screen':
  part(0,0,.041,a,d,.081,ash)
  part(0,0,2.153,a,d,.072,ash)
  N=max(3,round(a/.17))
  for j in range(N):
   part(((j+.5)/N-.5)*a,0,1.095,.062,d,2.07,oak)
  return
 if k=='case':
  part(0,0,.122,a-.14,d-.138,.182,black)
  part(0,0,.493,a,d,.73,white,.026);part(0,0,.871,a+.015,d+.015,.044,woodprint)
  # The stand follows the placement plan. Orient only the exhibit on top of the stand.
  rot=math.atan2(xa-xx,yy-ya)+(-.37 if xx>dx else .35)
  ca=cos(rot);sa=sin(rot)
  part(.303,0,.921,.191,.116,.051,linen,.007)
  for j in range(3):part(.288,-.025+j*.018,.949,.125-j*.012,.008,.003,ash,.0008)
  cyl(0,0,.894,.942,.186,ink)
  cyl(0,0,.943,.958,.176,woodprint)
  part(0,0,1.105,.109,.106,.312,white,.021)
  part(0,0,1.236,.181,.143,.075,ash,.016)
  part(0,-.01,1.345,.233,.196,.245,white,.022)
  part(0,-.113,1.344,.203,.018,.211,ink,.016)
  tube(p(0,-.123,1.389),p(0,-.143,1.389),.045,black)
  tube(p(0,-.143,1.389),p(0,-.145,1.389),.031,glint)
  tube(p(0,-.145,1.389),p(0,-.146,1.389),.023,ink)
  tube(p(-.007,-.146,1.398),p(-.007,-.147,1.398),.006,linen)
  part(0,-.125,1.286,.147,.018,.055,black,.006)
  part(-.02,-.137,1.286,.051,.009,.032,glint,.003)
  tube(p(.036,-.136,1.286),p(.036,-.139,1.286),.014,rust)
  part(0,-.055,1.183,.044,.013,.03,rust,.005)
  tube(p(0,-.059,1.13),p(0,-.075,1.13),.017,black)
  for j in (-1,1):
   for z in [1.381,1.396,1.411]:part(.118*j,0,z,.004,.078,.007,ink,.001)
  return
 if k=='board':
  part(0,0,1.443,a,.112,1.03,ink,.024)
  for j in [-1,1]:
   part(0,j*.064,1.444,a-.045,.029,.981,glint,.004)
   part(j*(r-.07),0,.54,.053,.06,.99,black)
   part(j*(r-.07),0,.063,.073,d,.06,black)
for obj_ in obj['items']:
 if obj_['kind']!='case':furnish(obj_)
# Ceiling lighting tracks, actual partition offsets and unchanged openings.
for L,R,B,T,things in rooms:
 X=(L+R)/2;Y=(B+T)/2;sz=min(R-L,T-B)
 if sz<2:continue
 for sy in [-1,1]:
  row=Y+sy*(T-B)*.301
  box(X,row,H-.055,(R-L)*.736,.052,.063,black,.008)
  for n in range(4):
   U=X+(n-1.5)*(R-L)*.211
   tube((U,row,H-.219),(U,row,H-.052),.059,black,None,24)
   tube((U,row,H-.223),(U,row,H-.215),.048,glow,None,24)
  light((X,row,H-.186),(X,row,.1),(R-L)*(T-B)*1.56,(R-L)*.692,.42,(1,.892,.764),'Warm rail')
 light((X,Y,H-.072),(X,Y,0),(R-L)*(T-B)*5.4,(R-L)*.73,(T-B)*.69,(.96,.975,1.),'Fill')
 for ZZ in [-1,1]:
  yc=Y+ZZ*((T-B)/2-.268)
  box(X,yc,H-.083,R-L-.23,.06,.082,white)
  box(X,yc,H-.126,R-L-.36,.029,.008,glow,.002)
  light((X,yc,H-.136),(X,Y+ZZ*(T-B)*.50,H-1.06),12.5*(R-L),R-L-.34,.094,(1,.825,.65),'Cove')
# Choose a wall with enough uninterrupted space for a small identity detail.
def solidRange(horizontal,z,low,high):
 for w in obj['parts']['walls']:
  if w['axis']!=int(horizontal) or abs(w['at']-z)>.04:continue
  if w['lo']<=low and w['hi']>=high and not any(lo['b']>low-.1 and lo['a']<high+.1 for lo in w['parts']):return True
 return False
if length>4.65 and solidRange(True,t,l+length*.224,l+length*.61):
 ux=l+length*(.41 if scheme==0 else .35)
 if scheme==2:
  # three original abstract reliefs
  for n in [-1,0,1]:
   X=ux+n*.789
   box(X,t-.121,1.737,.711,.078,1.062,ash)
   box(X,t-.168,1.737,.662,.023,1.011,linen)
   box(X-.06*n,t-.191,1.68,.25,.012,.50,[accent,oak,rust][n+1],.004)
   tube((X+.09*n,t-.204,1.82),(X+.09*n,t-.20,1.82),.19,[rust,cloth,ash][n+1],None,48)
 elif scheme==0:
  box(ux,t-.137,1.664,3.159,.071,1.377,accent,.032)
  for n in [-1,1]:
   for k in range(9):
    box(ux+n*(1.641+k*.06),t-.131,1.622,.033,.06,1.465,oak,.006)
  words('P I N E A',ux,t-.184,1.871,0,.307,white)
  words('S U R V E Y',ux,t-.183,1.533,0,.126,warm)
 else:
  for n in range(5):
   box(ux+(n-2)*.549,t-.122,2.084,.496,.076,.811,[seat,linen,seat,felt,seat][n],.035)
# Sun and a bright autumn sky incident from the principal daylight side.
sun=bpy.data.lights.new('Sun','SUN');sun.energy=1.6;sun.angle=.13;sun.color=(1.,.903,.765)
so=bpy.data.objects.new('Sun',sun);collection.objects.link(so);so.rotation_euler=Vector((.88,.28,-.6)).to_track_quat('-Z','Y').to_euler()
for ob in collection.objects:
 if ob.type=='MESH' and ob.data.materials[0]==sky:ob.visible_shadow=False
camera=bpy.data.cameras.new('Human view');cam=bpy.data.objects.new('View',camera);collection.objects.link(cam);scene.camera=cam
def shoot(x,y,z,u,v,h,lens):
 cam.location=(x,y,z);cam.rotation_euler=(Vector((u,v,h))-cam.location).to_track_quat('-Z','Y').to_euler();camera.lens=lens
 camera.clip_start=.036;camera.clip_end=320
focus=next((o for o in items if o['kind']=='sofa'),None)
desk=next((o for o in items if o['kind']in ('island','bench')),None)
displays=[o for o in items if o['kind']=='case']
divider=next((o for o in items if o['kind']=='screen'),None)
if focus:
 if length>=width:
  shoot(l+length*.525,b+max(.52,width*.116),1.42,l+length*.278,b+width*.708,1.207,20)
 else:shoot(r-.82,b+width*.44,1.46,l+length*.32,b+width*.336,1.288,19)
elif displays:
 # Look into the display bay, away from desks on the opposite side of the divider.
 dx=sum(o['x']for o in displays)/len(displays)
 dy=sum(o['y']for o in displays)/len(displays)
 pts=[]
 for x,y in ((l+length*q,b+.52)for q in [.19,.5,.81]):pts.append((x,y))
 for x,y in ((l+length*q,t-.52)for q in [.19,.5,.81]):pts.append((x,y))
 for y in [b+.19*width,my,t-.19*width]:pts.extend([(l+.52,y),(r-.52,y)])
 def grade(pos):
  x,y=pos
  off=0
  for obj2 in items:
   w,d=obj2['w'],obj2['d']
   if obj2['rot']%2:w,d=d,w
   for n in range(12):
    px=x+(dx-x)*n/12;py=y+(dy-y)*n/12
    if abs(obj2['x']-px)<w*.5+.17 and abs(obj2['y']-py)<d*.5+.17:
     if n<2:off+=32
     if obj2['kind'] in ('screen','plant','desk','board'):off+=80
  gap=math.hypot(dx-x,dy-y)
  return -off-abs(gap-3.9)+.69*(dy-y)/max(gap,.03)
 xa,ya=max(pts,key=grade)
 shoot(xa,ya,1.57,dx,dy,1.26,20)
elif desk:
 if length>=width:
  shoot(l+length*.91,b+width*.245,1.52,desk['x']-.49,desk['y']+.35,1.28,22)
 else:shoot(r-length*.19,t-width*.11,1.55,desk['x']-.12,desk['y']-.35,1.26,21)
elif length>=width:
 shoot(r-.815,my+.059,1.55,l+length*.281,my,1.34,21)
else:shoot(mx,t-.79,1.59,mx,b+width*.27,1.30,21)
xa,ya=cam.location.x,cam.location.y
dx=mx
for obj_ in obj['items']:
 if obj_['kind']=='case':furnish(obj_)
if quality=='film':
 scene.render.resolution_x=2560;scene.render.resolution_y=1440
if quality!='test':
 bpy.context.preferences.filepaths.save_version=0
 bpy.ops.wm.save_as_mainfile(filepath=str(source.with_suffix('.blend')),compress=True)
out=source.with_suffix('.test.jpg'if quality=='test'else'.tmp.jpg')
scene.render.filepath=str(out)
bpy.ops.render.render(write_still=True)
if quality!='test':out.replace(source.with_suffix('.jpg'))
print('DONE',source.stem)

