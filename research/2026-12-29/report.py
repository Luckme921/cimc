"""Draw the briefing from actual segmented vertices and CSV targets; offline only."""
from pathlib import Path
import math, csv, statistics, sys, io
import cairo
import gi
import numpy as np
from PIL import Image
gi.require_version("Pango", "1.0")
gi.require_version("PangoCairo", "1.0")
from gi.repository import Pango, PangoCairo

root=Path(__file__).resolve().parent
pdf=cairo.PDFSurface(sys.argv[1],1280,720)
pdf.set_metadata(cairo.PDF_METADATA_TITLE,"鹅颈槽焊缝识别与轨迹规划｜五种工作模式")
pdf.set_metadata(cairo.PDF_METADATA_AUTHOR,"华南理工大学智能焊接实验室")
c=cairo.Context(pdf)
W='#ffffff'; BG='#f4f7fa'; I='#102c42'; M='#455f74'; Q='#aac4d6'; L='#d8e2e9'
D='#081e32'; A='#43f0ce'; B='#ffb64e'; T='#047567'; O='#a94a06'; R='#ff6167'
def rgb(col):return [int(col[i:i+2],16)/255 for i in [1,3,5]]
def ink(col):c.set_source_rgb(*rgb(col))
def box(x,y,w,h,col):
 ink(col);c.rectangle(x,y,w,h);c.fill()
def dot(x,y,r,col):
 ink(col);c.new_path();c.arc(x,y,r,0,2*math.pi);c.fill()
def line(p,q,col,width=2,dash=()):
 c.save();ink(col);c.set_line_width(width);c.set_dash(dash);c.set_line_cap(1);c.move_to(*p);c.line_to(*q);c.stroke();c.restore()
def txt(x,y,s,size,col=I,bold=False,align=0,lim=None):
 layout=PangoCairo.create_layout(c)
 font=Pango.FontDescription("Noto Sans CJK SC")
 font.set_absolute_size(size*1024)
 if bold:font.set_weight(Pango.Weight.BOLD)
 layout.set_font_description(font);layout.set_text(str(s),-1)
 w,h=layout.get_pixel_size()
 if lim and w>lim:
  return txt(x,y,s,size-0.5,col,bold,align,lim)
 c.move_to(x-w*align,y-h/2);ink(col);PangoCairo.show_layout(c,layout)
def head(n,cat,title):
 box(0,0,1280,720,BG);box(0,0,1280,6,T)
 txt(52,38,'华南理工大学智能焊接实验室',17,T,True)
 txt(1228,38,cat+'     /     2026.12.29',16,M,True,1)
 txt(50,93,title,37,I,True)
 line((52,661),(1228,661),L,1)
 txt(52,687,'鹅颈槽焊缝识别与轨迹规划     /     历史点云离线验证',15,M)
 txt(1228,687,'%02d    /    10'%n,16,T,True,1)
def data(k):return list(csv.DictReader((root/'modes'/f'{k}_features.csv').open()))
def matrix(rows):
 t=np.array([[float(r[a]) for a in ('x','y','z','workpiece_x','workpiece_y','workpiece_z')] for r in rows])
 return np.linalg.lstsq(np.c_[t[:,:3],np.ones(len(t))],t[:,3:],rcond=None)[0]
def cloud(k,x,y,w,h,labels=True,show=True,raw=False):
 dual=k in ('M05','M06')
 mat=matrix(data('M05' if dual else 'M01'))
 hdr,body=(root/'modes'/f'{k}_result.ply').read_bytes().split(b'end_header\n',1)
 n=int(hdr.split(b'element vertex ')[1].splitlines()[0])
 v=np.frombuffer(body,dtype=[('p','<f4',3),('col','u1',3)],count=n)
 pts=v['p']@mat[:3]+mat[3]
 # Reorient both camera views to place the bottom flange in the foreground.
 def proj(t):
  a,b,z=t.T
  b=b*(1 if dual else -1)
  return np.stack((a-.36*b, .66*b-.78*z-.09*a),axis=1)
 origin=proj(np.array([[-47,0,15] if dual else [122,0,16]]))[0]
 s=min(w/(418 if dual else 191),h/(138 if dual else 102))
 def screen(t):return (proj(t)-origin)*s+np.array([w/2,h/2])
 xy=screen(pts)
 # Recolour segmented surfaces, preserving measured seam points in red.
 palette={115:'#48657b',60:'#4282bb',55:'#269c8d',155:'#786ca3',245:'#ca9342',235:'#ba769b'}
 cols=v['col'];colors=np.zeros((n,3))
 keep=np.zeros(n,dtype=bool)
 for code,col in palette.items():
  mask=cols[:,0]==code;colors[mask]=np.array(rgb(col))*255;keep|=mask
 mask=cols[:,0]==255
 keep|=mask & (cols[:,1]==150);colors[mask]=[232,137,79]
 red=mask & (cols[:,1]==0)
 colors[(cols[:,0]==55)&(cols[:,1]==205)]=[45,170,205]
 z=pts[:,2]
 keep&=(z<115)&(z>-15)
 colors*=np.clip(.85+.002*z[:,None],.7,1.08)
 scale=2
 pix=np.round(xy*scale).astype(int)
 ok=(pix[:,0]>=0)&(pix[:,0]<w*scale)&(pix[:,1]>=0)&(pix[:,1]<h*scale)
 arr=np.zeros((h*scale,w*scale,3),dtype='uint8');arr[:]=[8,30,50]
 for a in range(0,w*scale,88):arr[:,a]=[16,43,62]
 for a in range(0,h*scale,88):arr[a]=[16,43,62]
 if raw:
  colors[:]=[138,185,208];keep|=red;red[:]=False
 for mask,r,cl in [(ok&keep,1,None),(ok&red,2,[255,87,100])]:
  u,t=pix[mask].T; cc=colors[mask].astype('uint8') if cl is None else cl
  for i in range(-r,r+1):
   for j in range(-r,r+1):
    if i*i+j*j<=r*r:arr[(t+j).clip(0,h*scale-1),(u+i).clip(0,w*scale-1)]=cc
 buf=io.BytesIO();Image.fromarray(arr).save(buf,format="PNG");buf.seek(0)
 im=cairo.ImageSurface.create_from_png(buf)
 c.save();c.translate(x,y);c.scale(.5,.5);c.set_source_surface(im);c.paint();c.restore()
 if not show:return
 rows=[r for r in data(k) if r['weld_enabled']=='1']
 pts=screen(np.array([[float(r['workpiece_'+a]) for a in 'xyz'] for r in rows]))+[x,y]
 for i,(p,q) in enumerate(zip(pts,pts[1:])):
  if rows[i]['pass_id']!=rows[i+1]['pass_id']:continue
  col=A if k=='M01' or rows[i]['pass_id']=='pass_a' else B
  line(p,q,D,9);line(p,q,col,4)
  if np.linalg.norm(q-p)>43:
   ray=(q-p)/np.linalg.norm(q-p);normal=np.array([-ray[1],ray[0]])
   for sign in (-1,1):line((q+p)/2+ray*5,(q+p)/2-ray*4+normal*sign*6,col,3)
 for i,(p,r) in enumerate(zip(pts,rows)):
  num=int(r['weld_number']);col=A if k=='M01' or r['pass_id']=='pass_a' else B
  if k=='M04' and num==3 and i==3:continue
  dot(*p,9,D);dot(*p,6,col)
  if labels:
   delta={1:(-8,-39),2:(-40,-3),3:(-5,39),4:(-5,41),5:(39,5),6:(8,-40)}[num]
   a,b=p+delta
   line(p,(a,b),W,1.4);dot(a,b,16,D);dot(a,b,14,col)
   txt(a,b-1,str(num),17,D,True,.5)
def seq(x,y,nums,clr,step=53):
 for j,num in enumerate(nums):
  a=x+j*step
  if j:line((a-step+18,y),(a-18,y),Q,2)
  if type(num)==str:
   dot(a,y,17,'#e5edf3');txt(a,y-1,num,15,M,True,.5)
  else:
   dot(a,y,17,clr);txt(a,y-1,num,18,W,True,.5)
def footnote(x,y,color,s):
 dot(x,y,5,color);txt(x+12,y,s,15,W)
def page(n,k,title,count,tip,desc,notes):
 mode=['single','pass_a','pass_b','split','dual_groove'][n-3]
 head(n+1,'工作模式   '+str(n-2)+' / 5',title)
 box(52,143,709,490,D)
 cloud(k,52,196,709,373)
 txt(76,172,'实测点云   /   焊接段叠加',17,W,True)
 txt(735,172,k+'    '+('双槽' if n==7 else '单槽'),16,Q,False,1)
 footnote(79,603,R,'识别到的焊缝')
 if n!=5:footnote(267,603,A,'整槽路径' if n==3 else 'A 段')
 if n>=5:footnote(405,603,B,'B 段')
 txt(737,603,'仅标焊点编号',15,Q,False,1)
 x=800
 txt(x,164,mode,23,T,True)
 txt(1226,164,count,19,I,True,1)
 line((x,192),(1228,192),L)
 txt(x,225,'正向点序',17,M,True)
 txt(1228,225,'进 / 退是过渡点',15,M,False,1)
 if n==3:seq(x+19,271,['进',1,2,3,4,5,6,'退'],T,55)
 if n==4:seq(x+19,271,['进',1,2,3,'退'],T,68)
 if n==5:seq(x+19,271,['进',3,4,5,6,'退'],O,68)
 if n>=6:
  for j in range(2):
   col=[T,O][j]; y=266+j*53
   txt(x,y,(['A 段','B 段'] if n==6 else ['槽 1 · A','槽 2 · B'])[j],17,col,True)
   seq(x+109,y,[['进',1,2,3,'退'],['进',3,4,5,6,'退']][j],col,57)
 else:txt(x,321,tip,18,M,False,0,428)
 line((x,360),(1228,360),L)
 txt(x,398,desc,24,I,True,0,426)
 for j,ss in enumerate(notes):txt(x,443+33*j,ss,19,M,False,0,430)
 box(x,566,428,63,'#e0f1ef');txt(x+16,597,tip if n>=6 else ['一次输出，覆盖整个槽。','只生成 1 到 3 的焊接段。','只生成 3 到 6 的焊接段。'][n-3],18,T,True,0,393)
 c.show_page()
# 01
box(0,0,1280,720,D)
cloud('M01',523,115,738,465,False)
box(56,52,33,5,A)
txt(56,90,'华南理工大学智能焊接实验室',19,W,True)
txt(1222,86,'项目进展汇报     /     2026.12.29',17,Q,True,1)
txt(52,224,'鹅颈槽焊缝识别',51,W,True)
txt(52,298,'与轨迹规划',51,W,True)
txt(56,390,'六个焊点，五种工作模式',28,A,True)
txt(56,459,'从单槽连续焊到双槽分工，按工位需要',21,W)
txt(56,495,'选取焊接段、安排顺序和进退方向。',21,W)
txt(1225,622,'单槽实测点云  /  青色为整槽焊接路径  ·  M01',16,Q,False,1)
line((56,650),(1224,650),'#31536a',1)
txt(56,682,'当前进度    五种模式均已生成离线轨迹，双槽转场和实焊质量待现场验证。',18,W,True)
txt(1224,682,'01    /    10',16,A,True,1);c.show_page()
# 02
head(2,'识别方法','同一份点云，如何得到焊接路径？')
for j,(label,caption,desc) in enumerate([
 ('01    取景','看清槽口与底板',['在相机画面框出工件区域，','保留底板、背板和两侧竖缝。']),
 ('02    找焊缝','找到板件相接的位置',['根据板面形状提取交界处的点。','图中红色部分是识别到的焊缝。']),
 ('03    套用模板','选择这次需要焊的部分',['本例选整槽，依次连接六个焊点。','软件再补上进退点和各点枪姿。'])]):
 x=52+j*400
 box(x,148,376,260,D)
 cloud('M01',x,200,376,208,False,j==2,j==0)
 txt(x+18,174,label,20,A,True)
 txt(x,447,caption,23,I,True)
 for u,t in enumerate(desc):txt(x,493+u*32,t,18,M)
box(52,570,1176,63,'#e0f1ef')
txt(70,601,'模板保留每段的点序、方向和补偿。工件位置改变后，重新拍照定位，复核新路径以及进退空间。',19,T,True)
txt(53,687-40,'M01  /  同一实测点云的局部投影，左图隐藏分类颜色，右图叠加目标路径。',14,M)
c.show_page()
# 03
head(3,'选择模板','先看工位要完成哪一段')
box(52,143,1176,60,I)
for x,t in [(73,'工位需求'),(421,'界面选项'),(650,'本次输出（正向）'),(1149,'点数')]:txt(x,172,t,18,W,True)
for j,(a,b,d,num) in enumerate([
 ('一个槽，一次完成','single','1 → 2 → 3 → 4 → 5 → 6',8),
 ('只焊左侧短段','pass_a','A 段    1 → 2 → 3',5),
 ('只焊底边和右侧','pass_b','B 段    3 → 4 → 5 → 6',6),
 ('一个槽，分两次进退枪','split','同一槽    先 A 段，再 B 段',11),
 ('一帧两个槽，每槽各焊一段','dual_groove','不同槽    一个取 A，另一个取 B',11)]):
 y=203+j*65;box(52,y,1176,64,W if j%2==0 else '#eaf0f4')
 txt(73,y+31,a,20,I,True);txt(421,y+31,b,20,T,True);txt(650,y+31,d,20,I);txt(1170,y+31,num,23,I,True,.5)
txt(53,564,'如何复用',20,T,True);txt(184,564,'在“鹅颈槽参数 → 焊接路径”选择输出模式，再选分段方向，用当前参数离线预览。',19,I)
txt(53,610,'如何读图',20,T,True);txt(184,610,'1～6 是工件上的焊点编号。每段另有一进一退，计入总点数。箭头表示本次焊接方向。',19,I)
c.show_page()
page(3,'M01','单槽连续焊   /   一次走完整条焊缝','6 个焊点  +  2 个过渡点','由左端竖缝进入，从右端竖缝退出。','适合整槽能一次焊完的工位',
 ['画面中要能看到两侧竖缝和底部轮廓。','软件按顺序连接六个焊点。','经过焊点 3 时，继续走向焊点 4。'])
page(4,'M02','只取 A 段   /   从左竖缝到前缘','3 个焊点  +  2 个过渡点','反向可选   3 → 2 → 1','适合只负责左侧的工位',
 ['从焊点 1 沿左竖缝到 2，再转向 3。','如果工艺要求从前缘起焊，选 A 段反向，','进枪点和退枪点也随之交换。'])
page(5,'M03','只取 B 段   /   沿底边转向右竖缝','4 个焊点  +  2 个过渡点','反向可选   6 → 5 → 4 → 3','适合由另一工位接续焊接',
 ['从焊点 3 沿前缘到 4，再经过 5 到 6。','若上一工位已完成 A 段，本工位可以','单独调整 B 段起点的位置和枪姿。'])
page(6,'M04','同槽分两段   /   在焊点 3 交接','7 个焊点位姿  +  4 个过渡点','两个“3”可分别调整，进退点也可分开调。','同一个槽需要两次进退枪',
 ['A 段结束后退枪，B 段重新进枪。','两段在同一个几何角点交接，图中重合。','焊点 3 计两次，所以总共输出 11 点。'])
page(7,'M05','双槽流水线   /   一次拍照，各取一段','7 个焊点位姿  +  4 个过渡点','本例 A 段取槽 1，B 段取槽 2。','一次拍照覆盖两个相邻槽',
 ['把两槽框进同一个取景区，保留底板、','两个焊点 3 和本次需要的竖缝。','本拍只规划各自的一段，移位后再接续。'])
# 08
head(9,'双槽示例','换槽号决定焊哪里，换方向决定从哪端开始')
for j,(key,label,cap) in enumerate([('M05','A 段槽号 1    /    取外侧竖缝','左槽取 A 段，右槽取 B 段'),('M06','A 段槽号 2    /    取内侧竖缝','右槽取 A 段，左槽取 B 段')]):
 x=52+j*600
 box(x,144,576,298,D);cloud(key,x,193,576,194,False)
 txt(x+19,172,label,20,W,True);txt(x+554,172,key,15,Q,False,1)
 txt(x+19,411,cap,17,W);footnote(x+410,412,A,'A 段');footnote(x+491,412,B,'B 段')
txt(52,483,'工件向右移一槽时，怎样接续？',23,I,True)
txt(53,529,'以左图为例，同一工件槽在本拍位于左侧，先取 A 段。下一拍移到右侧，再取 B 段，两拍拼成整槽。',20,M)
txt(53,569,'槽号按每张图从左到右重新排列。只改方向时，仍焊原来那段，例如 A 段可从 1 → 2 → 3 改为 3 → 2 → 1。',19,M)
box(52,598,1176,45,'#fff0d9')
txt(68,620,'移位示例需由产线确保步距和拍照同步。软件不跨拍追踪，首件、末件和漏拍要另行核对。',18,O,True)
c.show_page()
# 09
head(10,'进度与边界','已验证轨迹输出，下一步核对现场转场')
runs=list(csv.DictReader((root/'runs.csv').open()))
def group(k):return [r for r in runs if r['group']==k]
box(52,145,1176,118,I)
for i,(s,t) in enumerate([('5 种','已离线出点的工作模式'),('11 帧','完整双槽原图，每帧测两种分配'),('%0.1f ms'%statistics.median(float(r['sdk_ms']) for r in group('full')),'22 次双槽提取的耗时中位数')]):
 x=79+i*392;txt(x,181,s,32,A,True);txt(x,230,t,17,W)
 if i:line((x-32,168),(x-32,240),'#486780',1)
txt(53,309,'双槽取景对出点的影响',23,I,True)
for i,(k,title) in enumerate([('full','完整原图 + 统一取景区'),('wide','已裁剪，外侧留有余量'),('narrow','已裁剪，外侧竖缝缺失'),('other_view','另一视角，底板未确认')]):
 rows=group(k);a=sum(r['status']=='ok' for r in rows);b=len(rows)
 y=362+i*54;txt(54,y,title,18,I);box(297,y-7,236,14,L)
 if a:box(297,y-7,236*a/b,14,T if a==b else '#db852f')
 txt(608,y,f'{a} / {b}',17,I,True,1)
txt(53,580,'横条表示生成轨迹的次数 / 该组尝试次数。',16,M)
line((650,300),(650,581),L)
txt(691,309,'现场复核要点',23,I,True)
for i,(title,ds) in enumerate([('取景','框住背板和底板，竖缝外留余量。窄框仅内侧组合出点。'),('转场','第 5 到第 6 点之间需停弧，复核焊枪与夹具的间隙。'),('工艺','现场核对焊点位置、进退方向、起熄弧和焊接成形。')]):
 y=355+83*i;txt(693,y,title,19,T,True);txt(693,y+34,ds,18,M,False,0,535)
txt(53,628,'数据取自 12 月 28 日双槽样本，SDK 1.4.1 离线回放。计时不含相机、网络与机器人。出点不代表焊接质量或可达性。',16,M,False,0,1170)
c.show_page();pdf.finish()
