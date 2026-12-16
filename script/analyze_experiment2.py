#!/usr/bin/env python3
"""Analyze two ROS 2 sqlite3 rosbags without ROS installation.

Dependencies: numpy, matplotlib. One zip each for 50 mm and 100 mm obstacles.
The default analysis assumes six PAUSED recording sections per zip in the
order 0.1, 0.3, 0.5, 1.0, 1.5, 2.0 m from the LiDAR to the object's near face.
"""
from __future__ import annotations
import argparse
import csv
import math
from collections import defaultdict
import shutil
import sqlite3
import struct
import tempfile
import warnings
import zipfile
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

class CDR:
    def __init__(self, b):
        if len(b) < 4 or b[:2] not in (b'\x00\x01', b'\x00\x00'):
            raise ValueError('Expected CDR ROS 2 message')
        self.b=b; self.p=4; self.end='<' if b[1]==1 else '>'
    def val(self, kind):
        n=struct.calcsize(kind); self.p=4+(self.p-4+n-1)//n*n
        result=struct.unpack_from(self.end+kind,self.b,self.p)[0];self.p+=n;return result
    def string(self):
        n=self.val('I');s=self.b[self.p:self.p+n];self.p+=n
        return s.rstrip(b'\0').decode('utf-8')
    def header(self):return self.val('i')+self.val('I')/1e9,self.string()
    def tf(self):
        out=[]
        for _ in range(self.val('I')):
            stamp,parent=self.header(); child=self.string()
            xyz=[self.val('d') for _ in range(3)]; quat=[self.val('d') for _ in range(4)]
            out.append((stamp,parent.lstrip('/'),child.lstrip('/'),xyz,quat))
        return out
    def odom(self):
        stamp,parent=self.header();child=self.string()
        xyz=[self.val('d') for _ in range(3)];quat=[self.val('d') for _ in range(4)]
        return stamp,parent.lstrip('/'),child.lstrip('/'),xyz,quat
    def cloud(self):
        stamp,frame=self.header();height,width=self.val('I'),self.val('I')
        fields=[]
        for _ in range(self.val('I')):
            fields.append((self.string(),self.val('I'),self.val('B'),self.val('I')))
        big=self.val('B');step=self.val('I');self.val('I');n=self.val('I')
        data=memoryview(self.b)[self.p:self.p+n];self.p+=n
        if n != height*width*step:raise ValueError('Malformed PointCloud2 byte length')
        if big:raise ValueError('Big-endian PointCloud2 unsupported')
        wanted={name:(offset,datatype,count) for name,offset,datatype,count in fields}
        if not all(name in wanted and wanted[name][1]==7 and wanted[name][2]==1 for name in ('x','y','z')):
            raise ValueError('PointCloud2 x/y/z must be float32')
        dtype=np.dtype({'names':['x','y','z'],'formats':['<f4']*3,'offsets':[wanted[name][0] for name in ('x','y','z')],'itemsize':step})
        arr=np.frombuffer(data,dtype=dtype,count=height*width)
        return stamp,frame.lstrip('/'),np.column_stack([arr[k] for k in ('x','y','z')])

def rotation(q):
    x,y,z,w=np.asarray(q,dtype=float);norm=x*x+y*y+z*z+w*w
    if norm<1e-20:raise ValueError('Zero quaternion')
    x,y,z,w=np.array([x,y,z,w])/np.sqrt(norm)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def extract_zip(source,folder):
    source = Path(source)
    if source.is_dir():
        paths = sorted(source.rglob('*.db3'))
        if not paths: raise ValueError(f'{source}: no .db3 files')
        return paths
    if source.suffix.lower() == '.db3':
        if not source.is_file(): raise ValueError(f'{source}: file not found')
        return [source]
    with zipfile.ZipFile(source) as z:
        entries={x.filename:x for x in z.infolist() if not x.is_dir()}
        names=[x for x in entries.values() if x.filename.lower().endswith('.db3')]
        if not names:raise ValueError(f'{source}: no .db3 found (this tool supports sqlite3 rosbag2)')
        paths=[]
        for i,info in enumerate(sorted(names,key=lambda x:x.filename)):
            target=folder/f'{i}_{Path(info.filename).name}'
            with z.open(info) as inp,open(target,'wb') as out:shutil.copyfileobj(inp,out)
            # SQLite may keep committed data in a write-ahead log. It must be
            # present beside the database under the same basename when opened.
            for suffix in ('-wal',):
                sidecar=entries.get(info.filename+suffix)
                if sidecar:
                    with z.open(sidecar) as inp,open(str(target)+suffix,'wb') as out:
                        shutil.copyfileobj(inp,out)
            paths.append(target)
    return paths

def read_index(paths):
    conns=[];clouds=[]; poses=[]; statics=[];topic_report=set()
    for file_index,path in enumerate(paths):
        try:
            con=sqlite3.connect(f'file:{path}?mode=ro',uri=True);conns.append(con)
            topics={name:tid for tid,name in con.execute('SELECT id,name FROM topics')}
            topic_report.update(topics)
            if '/livox/lidar' not in topics:raise ValueError(f'No /livox/lidar in {path.name}')
            for row_id,t in con.execute('SELECT id,timestamp FROM messages WHERE topic_id=? ORDER BY timestamp',(topics['/livox/lidar'],)):
                clouds.append((t/1e9,file_index,row_id))
            for name in ('/tf_static','/tf'):
                if name not in topics:continue
                for (data,) in con.execute('SELECT data FROM messages WHERE topic_id=?',(topics[name],)):
                    for stamp,parent,child,xyz,q in CDR(data).tf():
                        if name=='/tf_static':statics.append((parent,child,xyz,q))
                        if parent=='odom' and child=='base_link' and name=='/tf':poses.append((stamp,xyz,q))
            if not poses:
                for name in ('/odometry/filtered','/odom'):
                    if name not in topics:continue
                    for (data,) in con.execute('SELECT data FROM messages WHERE topic_id=?',(topics[name],)):
                        stamp,parent,child,xyz,q=CDR(data).odom()
                        if parent=='odom' and child in ('base_link','base_footprint'):poses.append((stamp,xyz,q))
                    if poses:break
        except sqlite3.DatabaseError as error:
            raise ValueError(
                f'SQLite rosbag is unreadable ({path.name}: {error}). '
                'A zip made before ros2 bag record finished may omit pending WAL data. '
                'After Ctrl+C, zip the entire finalized bag directory including metadata.yaml; '
                'check the original .db3 with PRAGMA quick_check. Do not rename or overwrite the original.'
            ) from error
    clouds.sort();poses.sort(key=lambda v:v[0])
    if not clouds:raise ValueError('No LiDAR messages')
    static=next(((xyz,q) for parent,child,xyz,q in statics if parent=='base_link' and child=='livox_frame'),None)
    if static is None:raise ValueError('Missing /tf_static base_link -> livox_frame; record /tf_static before pausing')
    if not poses:raise ValueError('Missing odom -> base_link /tf or /odom; cannot make fixed 10 cm grid')
    return conns,clouds,np.array([r[0] for r in poses]),np.array([r[1] for r in poses]),np.array([r[2] for r in poses]),static,topic_report

def segments_from_gaps(clouds,gap):
    stamps=np.array([v[0] for v in clouds]);starts=np.r_[0,np.flatnonzero(np.diff(stamps)>gap)+1];ends=np.r_[starts[1:],len(stamps)]
    return [(int(a),int(b)) for a,b in zip(starts,ends)]

def load_manifest(path,first_stamp):
    # start_s/end_s are seconds after the first /livox/lidar bag receive time.
    with open(path,newline='') as f:rows=list(csv.DictReader(f))
    for row in rows:
        if not {'height_mm','distance_mm','start_s','end_s'}<=row.keys():raise ValueError('Manifest columns: height_mm,distance_mm,start_s,end_s')
    out={}
    for r in rows:
        k=(int(r['height_mm']),float(r['distance_mm'])/1000)
        if k in out:raise ValueError(f'Duplicate manifest condition {k}')
        out[k]=(first_stamp+float(r['start_s']),first_stamp+float(r['end_s']))
    return out

def samples_for_condition(clouds,start,end,trim,target):
    selected=[i for i,c in enumerate(clouds) if start+trim<=c[0]<=end-trim]
    if not selected:raise ValueError('No clouds after trimming condition boundaries; reduce --trim-seconds')
    if len(selected)<target:warnings.warn(f'Only {len(selected)} clouds; target is {target}')
    ix=np.unique(np.rint(np.linspace(0,len(selected)-1,min(target,len(selected)))).astype(int))
    return [selected[i] for i in ix]

def grid_ranges(xyz,xy_local,mask,grid):
    # xyz is transformed odom XYZ; xy_local selects which cells count for this ROI.
    ids=np.flatnonzero(mask)
    if len(ids)==0:return []
    cell=np.floor(xyz[ids,:2]/grid).astype(np.int32)
    order=np.lexsort((cell[:,1],cell[:,0]));ids=ids[order];cell=cell[order]
    cuts=np.r_[0,np.flatnonzero(np.any(np.diff(cell,axis=0),axis=1))+1,len(cell)]
    out=[]
    for a,b in zip(cuts[:-1],cuts[1:]):
        if b-a<2:continue
        j=ids[a:b]
        out.append((float(np.ptp(xyz[j,2])),int(b-a),j))
    return out

def pct(values,p):return float(np.percentile(values,p)) if values else float('nan')
def fmt(value):return '' if not np.isfinite(value) else f'{value:.5f}'

def analyze_one(height,source,args,manifest,output):
    with tempfile.TemporaryDirectory(prefix='rosbag_exp2_') as temp:
        conns,clouds,pose_t,pose_xyz,pose_q,static,topics=read_index(extract_zip(source,Path(temp)))
        indices=segments_from_gaps(clouds,args.pause_gap)
        print(f'\n{source}: {len(clouds)} point clouds; pause-gap segments {len(indices)}; /tf_static present; range {clouds[0][0]:.2f}..{clouds[-1][0]:.2f}')
        for i,(a,b) in enumerate(indices,1):print(f'  segment {i}: {b-a} clouds, {clouds[a][0]-clouds[0][0]:.1f}..{clouds[b-1][0]-clouds[0][0]:.1f} s')
        if manifest is None and len(indices)!=len(args.distances):
            raise ValueError(f'{source}: found {len(indices)} segments, expected {len(args.distances)}. Set --pause-gap or supply --manifest CSV; no labels were guessed.')
        (sensor_xyz,sensor_q)=static;sensor_xyz=np.asarray(sensor_xyz);sensor_R=rotation(sensor_q)
        if args.distances[0]+sensor_xyz[0]<args.footprint_xmax:
            warnings.warn(f'{source}: closest obstacle front face lies inside footprint exclusion; its boundary may be unobservable')
        summaries=[];allframes=[];allcells=[]
        for j,dist in enumerate(args.distances):
            if manifest is None:
                a,b=indices[j];start,end=clouds[a][0],clouds[b-1][0]
            else:
                key=(height,dist)
                if key not in manifest:raise ValueError(f'Manifest lacks {height} mm at {dist} m')
                rel_start,rel_end=manifest[key];start,end=clouds[0][0]+rel_start,clouds[0][0]+rel_end
            selected=samples_for_condition(clouds,start,end,args.trim_seconds,args.samples)
            ground_d=[];object_d=[];mixed_d=[];peak_d=[];ground_n=[];mixed_frames=0;seen_frames=0;pose_gaps=[]
            for ci in selected:
                _,file_index,row_id=clouds[ci]
                blob=conns[file_index].execute('SELECT data FROM messages WHERE id=?',(row_id,)).fetchone()[0]
                stamp,frame,raw=CDR(blob).cloud()
                if frame!='livox_frame':raise ValueError(f'Expected livox_frame, got {frame}')
                base=raw@sensor_R.T+sensor_xyz
                valid=np.isfinite(base).all(axis=1)&(np.linalg.norm(raw,axis=1)>.1)
                # Exclude robot footprint; sensor-coordinate geometry independent of heading.
                valid &= ~((base[:,0]>=args.footprint_xmin)&(base[:,0]<=args.footprint_xmax)&(np.abs(base[:,1])<=args.footprint_halfwidth))
                dx=base[:,0]-sensor_xyz[0];side=base[:,1]-sensor_xyz[1];rad=np.hypot(dx,side)
                sector=(dx>0)&(np.abs(side)<=dx)
                obj=valid&sector&(dx>=dist-args.edge_margin)&(dx<=dist+args.object_depth+args.edge_margin)&(np.abs(side)<=args.object_width/2+args.edge_margin)&(base[:,2]>=args.zmin)&(base[:,2]<=args.zmax)
                road=valid&sector&(rad>=max(.1,dist-.20))&(rad<dist+.25)&(np.abs(side)>args.object_width/2+args.edge_margin)&(base[:,2]>=args.zmin)&(base[:,2]<=args.road_zmax)
                # Stamp from PointCloud2 header, matching the same transform for all points in a cloud.
                pi=int(np.searchsorted(pose_t,stamp));pi=min(max(pi,1),len(pose_t)-1)
                if abs(pose_t[pi-1]-stamp)<=abs(pose_t[pi]-stamp):pi-=1
                pose_gap=abs(pose_t[pi]-stamp);pose_gaps.append(pose_gap)
                if pose_gap>args.max_tf_gap:raise ValueError(f'Missing nearby odom TF: {pose_gap:.3f}s (limit {args.max_tf_gap}s)')
                xyz=base@rotation(pose_q[pi]).T+pose_xyz[pi]
                gr=grid_ranges(xyz,base,road,args.grid);ob=grid_ranges(xyz,base,obj,args.grid)
                if not gr:
                    allframes.append((height,dist,ci,stamp-clouds[0][0],0,len(ob),0,'no_ground_cells'))
                    continue
                # Estimate local road baseline from nearby cells outside the box footprint.
                ground_z=float(np.median(base[road,2])); thresh=max(.015,.35*height/1000)
                candidates=[];mixed=[]
                for d,n,ids in ob:
                    if np.any(base[ids,2]>ground_z+thresh):
                        candidates.append((d,n))
                        if np.any(base[ids,2]<ground_z+.015):mixed.append((d,n))
                ground_d.extend([v[0]*1000 for v in gr]);ground_n.extend([v[1] for v in gr]);object_d.extend([v[0]*1000 for v in candidates]);mixed_d.extend([v[0]*1000 for v in mixed]);
                for typ,items in [('road',gr),('object',[(d,n,None) for d,n in candidates]),('mixed',[(d,n,None) for d,n in mixed])]:
                    for d,n,_ in items:allcells.append((height,dist,ci,typ,d*1000,n))
                seen_frames+=1;peak=max((d*1000 for d,n in mixed),default=float('nan'))
                if mixed:mixed_frames+=1;peak_d.append(peak)
                allframes.append((height,dist,ci,stamp-clouds[0][0],len(gr),len(ob),len(mixed),fmt(peak)))
            if not seen_frames:raise ValueError(f'{height}mm/{dist}m: no usable road cells; inspect ROI, footprint and TF')
            summary=dict(height_mm=height,distance_m=dist,selected_updates=len(selected),updates_with_road=seen_frames,updates_with_mixed=mixed_frames,
                         mixed_coverage=mixed_frames/len(selected),road_cells=len(ground_d),object_cells=len(object_d),mixed_cells=len(mixed_d),
                         road_p50_mm=pct(ground_d,50),road_p95_mm=pct(ground_d,95),object_p50_mm=pct(object_d,50),object_p05_mm=pct(object_d,5),
                         mixed_p50_mm=pct(mixed_d,50),mixed_p05_mm=pct(mixed_d,5),mixed_p95_mm=pct(mixed_d,95),mixed_peak_p50_mm=pct(peak_d,50),road_points_p50=pct(ground_n,50),
                         max_tf_gap_s=max(pose_gaps),first_relative_s=start-clouds[0][0],last_relative_s=end-clouds[0][0])
            print(f"  {height}mm @ {dist:.2f}m: {len(selected)} updates; road p95={summary['road_p95_mm']:.1f}mm; mixed cells={len(mixed_d)}; mixed coverage={mixed_frames}/{len(selected)}")
            summaries.append(summary)
        for con in conns:con.close()
        return summaries,allframes,allcells

def write_csv(path,rows,headers=None):
    if not rows:return
    keys=headers or (list(rows[0]) if isinstance(rows[0],dict) else None)
    with open(path,'w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=keys) if isinstance(rows[0],dict) else csv.writer(f)
        if isinstance(rows[0],dict):writer.writeheader();writer.writerows(rows)
        else:
            if headers:writer.writerow(headers)
            writer.writerows(rows)

def draw(rows,out,cells):
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2})
    fig,(a,b)=plt.subplots(2,1,figsize=(8.2,7.2),sharex=True,gridspec_kw={'height_ratios':[1.5,1]})
    distances=sorted(set(r['distance_m'] for r in rows))
    spacing=min((v-u for u,v in zip(distances,distances[1:])),default=.2)
    bar_width=min(.08,.38*spacing)
    mixed=defaultdict(list)
    for cell in cells:
        if isinstance(cell,dict):
            height,dist,kind,value=cell['height_mm'],cell['distance_m'],cell['class'],cell['height_range_mm']
        else:
            height,dist,_,kind,value,_=cell
        if kind=='mixed' and np.isfinite(float(value)):
            mixed[int(height),float(dist)].append(float(value))
    for height,color in [(50,'#167a88'),(100,'#a33b65')]:
        r=sorted([x for x in rows if x['height_mm']==height],key=lambda x:x['distance_m']);x=[v['distance_m'] for v in r]
        offset=(-.5 if height==50 else .5)*bar_width
        data=[mixed[height,v] for v in x if mixed[height,v]]
        positions=[v+offset for v in x if mixed[height,v]]
        if data:
            a.boxplot(data,positions=positions,widths=bar_width,whis=(5,95),showfliers=False,
                      patch_artist=True,manage_ticks=False,
                      boxprops=dict(facecolor=color,edgecolor=color,alpha=.55),
                      medianprops=dict(color='black',linewidth=1.5),
                      whiskerprops=dict(color=color),capprops=dict(color=color))
        b.bar([v+offset for v in x],[v['mixed_coverage']*100 for v in r],width=bar_width,color=color,label=f'{height} mm: mixed-cell availability')
    road=[x for x in rows if x['height_mm']==50]
    a.scatter([r['distance_m'] for r in road],[r['road_p95_mm'] for r in road],marker='s',s=49,color='#777',label='Road-only cells: 95th pct (50 mm run)')
    from matplotlib.patches import Patch
    from matplotlib.lines import Line2D
    a.set(ylabel='Cell height range (mm)',title='Experiment 2 | Ground–obstacle boundary by distance')
    a.legend(handles=[Patch(facecolor='#167a88',alpha=.55,label='50 mm obstacle: mixed-cell distribution'),
                      Patch(facecolor='#a33b65',alpha=.55,label='100 mm obstacle: mixed-cell distribution'),
                      Line2D([],[],color='#777',marker='s',linestyle='none',label='Road-only cells: 95th pct (50 mm run)')],fontsize=8)
    b.set(xlabel='Obstacle near-face distance from LiDAR (m)',ylabel='Updates with mixed cell (%)',ylim=(-3,103));b.legend(fontsize=8)
    b.set_xticks(distances)
    fig.text(.12,.012,'Boxes: 25th–75th pct; line: median; whiskers: 5th–95th pct. Only measured distances are plotted.',fontsize=8,color='#555')
    fig.tight_layout(rect=(0,.035,1,1))
    fig.savefig(out/'experiment2.png',dpi=220);fig.savefig(out/'experiment2.pdf');plt.close(fig)

def main():
    ap=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument('--zip50',type=Path,required=True,help='50 mm bag: ZIP, .db3 or rosbag directory');ap.add_argument('--zip100',type=Path,required=True,help='100 mm bag: ZIP, .db3 or rosbag directory')
    ap.add_argument('--output',type=Path,default=Path('experiment2_results'))
    ap.add_argument('--distances-mm',nargs='+',type=float,default=[100,300,500,1000,1500,2000])
    ap.add_argument('--pause-gap',type=float,default=5.,help='Gap between LiDAR receive timestamps to detect pause')
    ap.add_argument('--manifest',type=Path,help='CSV: height_mm,distance_mm,start_s,end_s; seconds after FIRST cloud of EACH bag')
    ap.add_argument('--trim-seconds',type=float,default=2.,help='Omit seconds at start and end of each section')
    ap.add_argument('--samples',type=int,default=100,help='Equally spaced cloud updates per condition')
    ap.add_argument('--grid',type=float,default=.1);ap.add_argument('--object-width',type=float,default=.30)
    ap.add_argument('--object-depth',type=float,default=.20);ap.add_argument('--edge-margin',type=float,default=.05)
    ap.add_argument('--footprint-xmin',type=float,default=-.3);ap.add_argument('--footprint-xmax',type=float,default=.6)
    ap.add_argument('--footprint-halfwidth',type=float,default=.3)
    ap.add_argument('--zmin',type=float,default=-.2);ap.add_argument('--zmax',type=float,default=.3)
    ap.add_argument('--road-zmax',type=float,default=.06);ap.add_argument('--max-tf-gap',type=float,default=.2)
    args=ap.parse_args();args.distances=[d/1000 for d in args.distances_mm]
    if args.samples<1 or any(d<=0 for d in args.distances):ap.error('samples and distances must be positive')
    args.output.mkdir(parents=True,exist_ok=True)
    manifest=load_manifest(args.manifest,0) if args.manifest else None
    # Manifest times are relative to each bag, converted in analyze_one after its first cloud is known.
    allsummary=[];frames=[];cells=[]
    for height,path in [(50,args.zip50),(100,args.zip100)]:
        a,b,c=analyze_one(height,path,args,manifest,args.output);allsummary.extend(a);frames.extend(b);cells.extend(c)
    write_csv(args.output/'summary.csv',allsummary)
    write_csv(args.output/'updates.csv',frames,['height_mm','distance_m','cloud_index','relative_s','road_cells','object_roi_cells','mixed_cells','mixed_peak_mm'])
    write_csv(args.output/'cells.csv',cells,['height_mm','distance_m','cloud_index','class','height_range_mm','point_count'])
    draw(allsummary,args.output,cells)
    print(f'\nSaved plots and CSVs to {args.output}')
if __name__=='__main__':main()
