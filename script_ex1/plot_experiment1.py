#!/usr/bin/env python3
"""Plot experiment 1 from cells.csv with scales comparable to experiment 2."""
import argparse
import csv
import shutil
import subprocess
import sys
import tempfile
import zipfile
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np


def boxes(ax, values, positions, widths, face, alpha=.65):
    ax.boxplot(values, positions=positions, widths=widths, whis=(5, 95),
               showfliers=False, patch_artist=True, manage_ticks=False,
               boxprops={'facecolor': face, 'edgecolor': face, 'alpha': alpha},
               medianprops={'color': 'black', 'linewidth': 1.4},
               whiskerprops={'color': face}, capprops={'color': face})


def format_distance(ax, xlabel):
    ax.set(xlim=(0, 2.27), xlabel=xlabel)
    ax.set_xticks([.1, .3, .5, 1., 1.5, 2.])


def save_single(output, name, values, positions, widths, face, title,
                ylabel, ylim, footnote):
    fig, ax = plt.subplots(figsize=(8.2, 4.5))
    boxes(ax, values, positions, widths, face)
    ax.set(title=title, ylabel=ylabel, ylim=ylim)
    format_distance(ax, 'Horizontal distance from LiDAR to cell center (m)')
    fig.text(.12, .018, footnote, fontsize=8, color='#555')
    fig.tight_layout(rect=(0, .045, 1, 1))
    fig.savefig(output / name, dpi=220)
    plt.close(fig)


def save_comparison(output, keys, road_values, experiment2_cells, aligned=False):
    mixed = defaultdict(list)
    with open(experiment2_cells, newline='', encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            if row['class'] == 'mixed':
                mixed[int(row['height_mm']), float(row['distance_m'])].append(
                    float(row['height_range_mm']))
    distances = sorted({distance for _, distance in mixed})
    if not distances:
        raise ValueError(f'No mixed cells in {experiment2_cells}')
    spacing = min((right - left for left, right in zip(distances, distances[1:])), default=.2)
    width = min(.08, .38 * spacing)

    fig, ax = plt.subplots(figsize=(8.2, 5.2))
    road_centers = ([key for key in keys] if aligned else
                    [(lo + hi) / 2 for lo, hi in keys])
    road_widths = ([width] * len(keys) if aligned else
                   [(hi - lo) * .85 for lo, hi in keys])
    boxes(ax, road_values, road_centers, road_widths, '#777777', alpha=.50)
    for height, color, side in [(50, '#167a88', -.5), (100, '#a33b65', .5)]:
        x = [distance for distance in distances if mixed[height, distance]]
        if x:
            boxes(ax, [mixed[height, distance] for distance in x],
                  [distance + side * width for distance in x], width,
                  color, alpha=.55)
    ax.set(title='Experiment 1 road and Experiment 2 obstacle boundaries',
           ylabel='Cell height range (mm)', ylim=(0, 160))
    format_distance(ax, 'Horizontal distance from LiDAR (m; distance definitions differ)')
    ax.legend(handles=[
        Patch(facecolor='#777777', alpha=.50, label=('Experiment 1: road (±0.10 m radial window)' if aligned else
                                                    'Experiment 1: road (cell-center distance bands)')),
        Patch(facecolor='#167a88', alpha=.55, label='Experiment 2: 50 mm obstacle (near-face distance)'),
        Patch(facecolor='#a33b65', alpha=.55, label='Experiment 2: 100 mm obstacle (near-face distance)')],
        fontsize=8, loc='upper left')
    fig.text(.12, .045, 'Boxes: 25th–75th pct; line: median; whiskers: 5th–95th pct. Road windows: ±0.10 m.' if aligned else
             'Boxes: 25th–75th pct; line: median; whiskers: 5th–95th pct. Road bands: 0.25 m wide.',
             fontsize=8, color='#555')
    fig.text(.12, .020, 'Road ROI starts at 0.25 m; x locations do not imply identical measurement geometry.',
             fontsize=8, color='#555')
    fig.tight_layout(rect=(0, .085, 1, 1))
    fig.savefig(output / 'experiment1_experiment2_comparison.png', dpi=220)
    plt.close(fig)


def draw_aligned(cells_csv, output, experiment2_cells=None, half_width=.10):
    """Pool experiment 1 cells in radial-distance windows at experiment 2 x values.

    The experiment 2 x value is an obstacle near-face distance, so alignment
    of the plotted ticks does not make the two spatial ROIs identical.
    """
    targets = [.1, .3, .5, 1., 1.5, 2.]
    road = []
    with open(cells_csv, newline='', encoding='utf-8') as stream:
        road = list(csv.DictReader(stream))
    if not road:
        raise ValueError(f'No valid cells in {cells_csv}')
    output.mkdir(parents=True, exist_ok=True)
    all_summary = []
    groups = {}
    for distance in targets:
        selected = [row for row in road if distance-half_width <= float(row['cell_center_distance_m']) < distance+half_width]
        heights = [float(row['height_range_m'])*1000 for row in selected]
        points = [float(row['point_count']) for row in selected]
        groups[distance] = heights, points
        all_summary.append(dict(distance_m=distance,cell_center_low_m=round(max(0,distance-half_width),3),
                                cell_center_high_m=round(distance+half_width,3),
                                valid_cells=len(selected),updates_with_cells=len({row['update_id'] for row in selected}),
                                height_p05_mm=float(np.percentile(heights,5)) if heights else '',
                                height_p25_mm=float(np.percentile(heights,25)) if heights else '',
                                height_median_mm=float(np.percentile(heights,50)) if heights else '',
                                height_p75_mm=float(np.percentile(heights,75)) if heights else '',
                                height_p95_mm=float(np.percentile(heights,95)) if heights else '',
                                points_median=float(np.percentile(points,50)) if points else '',
                                points_p95=float(np.percentile(points,95)) if points else ''))
    with open(output/'summary_aligned.csv','w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(all_summary[0]));writer.writeheader();writer.writerows(all_summary)
    x = [distance for distance in targets if groups[distance][0]]
    heights = [groups[distance][0] for distance in x]
    points = [groups[distance][1] for distance in x]
    spacing = min(right-left for left,right in zip(targets,targets[1:]))
    widths = [min(.08,.38*spacing)]*len(x)
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2})
    note = 'Road cells: radial center distance ±0.10 m. Box: 25th–75th; whiskers: 5th–95th.'
    save_single(output,'experiment1_road_full_scale.png',heights,x,widths,'#777777',
                'Experiment 1 | Road at Experiment 2 distance ticks','Cell height range (mm)',(0,160),note)
    save_single(output,'experiment1_road_detail.png',heights,x,widths,'#777777',
                'Experiment 1 | Road detail at Experiment 2 distance ticks','Cell height range (mm)',(0,30),note)
    save_single(output,'experiment1_point_counts.png',points,x,widths,'#6e8195',
                'Experiment 1 | Points at Experiment 2 distance ticks','Points per valid cell',(0,None),note)
    if experiment2_cells is not None:
        save_comparison(output,x,heights,experiment2_cells,aligned=True)


def draw_half_meter(cells_csv, output):
    """Recompute, rather than average, percentiles in four 0.5 m road bands."""
    centers = [.5, 1., 1.5, 2.]
    grouped = {center: ([], [], set()) for center in centers}
    with open(cells_csv, newline='', encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            old_band = int(round((float(row['distance_low_m'])-.25)/.25))
            if 0 <= old_band < 8:
                center = centers[old_band//2]
                heights, points, updates = grouped[center]
                heights.append(float(row['height_range_m'])*1000)
                points.append(float(row['point_count']))
                updates.add(row['update_id'])
    if not any(grouped[center][0] for center in centers):
        raise ValueError(f'No road cells between 0.25 m and 2.25 m in {cells_csv}')
    summary = []
    for center in centers:
        heights, points, updates = grouped[center]
        summary.append(dict(distance_center_m=center,distance_low_m=center-.25,
                            distance_high_m=center+.25,valid_cells=len(heights),
                            updates_with_cells=len(updates),
                            height_median_mm=float(np.median(heights)) if heights else '',
                            height_p95_mm=float(np.percentile(heights,95)) if heights else '',
                            points_median=float(np.median(points)) if points else '',
                            points_p95=float(np.percentile(points,95)) if points else ''))
    output.mkdir(parents=True, exist_ok=True)
    with open(output/'summary_half_meter.csv','w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(summary[0]))
        writer.writeheader();writer.writerows(summary)

    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2})
    fig,(top,bottom)=plt.subplots(2,1,figsize=(8.2,7.2),sharex=True,
                                  gridspec_kw={'height_ratios':[1.3,1]})
    top.scatter(centers,[row['height_median_mm'] for row in summary],s=60,marker='o',
                color='#087e8b',label='Median')
    top.scatter(centers,[row['height_p95_mm'] for row in summary],s=60,marker='s',
                color='#d86735',label='95th percentile')
    top.set(title='Experiment 1 | Stationary measurement on flat ground',
            ylabel='Cell height range (mm)')
    top.legend(loc='upper right')
    bottom.scatter(centers,[row['points_median'] for row in summary],s=60,marker='o',
                   color='#386fa4',label='Median points')
    bottom.scatter(centers,[row['points_p95'] for row in summary],s=60,marker='s',
                   color='#7861a5',label='95th percentile points')
    bottom.set(ylabel='Points per valid cell',xlabel='LiDAR to cell center: distance-band midpoint (m)',
               xlim=(.25,2.25),xticks=centers,ylim=(0,None))
    bottom.legend(loc='upper right')
    fig.text(.12,.015,'0.50 m bands: [0.25,0.75), [0.75,1.25), [1.25,1.75), [1.75,2.25) m; no interpolation.',
             fontsize=8,color='#555')
    fig.tight_layout(rect=(0,.04,1,1))
    fig.savefig(output/'experiment1_distance_half_meter.png',dpi=220)
    fig.savefig(output/'experiment1_distance_half_meter.pdf')
    plt.close(fig)


def draw_fine(cells_csv, output):
    """Use observed cell distances in twenty adjacent 0.10 m bands."""
    bins = [(round(.25+.10*i, 2), round(.35+.10*i, 2)) for i in range(20)]
    groups = [[] for _ in bins]
    with open(cells_csv,newline='',encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            distance = float(row['cell_center_distance_m'])
            if .25 <= distance < 2.25:
                index = min(int((distance-.25)/.10),19)
                groups[index].append(row)
    summary=[]
    for (lo,hi),group in zip(bins,groups):
        heights=[float(row['height_range_m'])*1000 for row in group]
        points=[float(row['point_count']) for row in group]
        summary.append(dict(distance_center_m=round((lo+hi)/2,2),distance_low_m=lo,distance_high_m=hi,
                            valid_cells=len(group),updates_with_cells=len({row['update_id'] for row in group}),
                            height_median_mm=float(np.median(heights)) if heights else '',
                            height_p95_mm=float(np.percentile(heights,95)) if heights else '',
                            points_median=float(np.median(points)) if points else '',
                            points_p95=float(np.percentile(points,95)) if points else ''))
    if any(not group for group in groups):
        raise ValueError('One or more 0.10 m bands have no valid cells; a continuous line would be misleading')
    output.mkdir(parents=True,exist_ok=True)
    with open(output/'summary_fine.csv','w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(summary[0]));writer.writeheader();writer.writerows(summary)
    x=[row['distance_center_m'] for row in summary]
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2})
    fig,(top,bottom)=plt.subplots(2,1,figsize=(8.2,7.2),sharex=True,
                                  gridspec_kw={'height_ratios':[1.3,1]})
    top.plot(x,[row['height_median_mm'] for row in summary],'-o',markersize=4,
             color='#087e8b',label='Median')
    top.plot(x,[row['height_p95_mm'] for row in summary],'-s',markersize=4,
             color='#d86735',label='95th percentile')
    top.set(title='Experiment 1 | Stationary measurement on flat ground',
            ylabel='Cell height range (mm)')
    top.legend(loc='upper right')
    bottom.plot(x,[row['points_median'] for row in summary],'-o',markersize=4,
                color='#386fa4',label='Median points')
    bottom.plot(x,[row['points_p95'] for row in summary],'-s',markersize=4,
                color='#7861a5',label='95th percentile points')
    bottom.set(ylabel='Points per valid cell',xlabel='LiDAR to cell center: observed 0.10 m bands (m)',
               xlim=(.25,2.25),xticks=[.5,1.,1.5,2.],ylim=(0,None))
    bottom.legend(loc='upper right')
    fig.text(.12,.015,'Each marker is an observed 0.10 m band. Lines join neighboring observed bands; no extrapolation.',
             fontsize=8,color='#555')
    fig.tight_layout(rect=(0,.04,1,1))
    fig.savefig(output/'experiment1_distance_fine.png',dpi=220)
    fig.savefig(output/'experiment1_distance_fine.pdf')
    plt.close(fig)


def draw_quadratic(fine_summary_csv, output):
    """Descriptive, unweighted quadratic fits to the measured 0.10 m band summaries."""
    with open(fine_summary_csv,newline='',encoding='utf-8') as stream:
        rows=list(csv.DictReader(stream))
    x=np.array([float(row['distance_center_m']) for row in rows])
    if len(x)<4:
        raise ValueError('At least four observed distance bands are required for a quadratic fit')
    fits=[]
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2})
    fig,ax=plt.subplots(figsize=(8.2,5.4))
    dense=np.linspace(x.min(),x.max(),300)
    equations=[]
    for key,label,color,marker in [
        ('height_median_mm','Median','#087e8b','o'),
        ('height_p95_mm','95th percentile','#d86735','s')]:
        y=np.array([float(row[key]) for row in rows])
        a,b,c=np.polyfit(x,y,2)
        predicted=np.polyval([a,b,c],x)
        r_squared=1-np.sum((y-predicted)**2)/np.sum((y-y.mean())**2)
        rmse=float(np.sqrt(np.mean((y-predicted)**2)))
        fits.append(dict(series=key,a_mm_per_m2=a,b_mm_per_m=b,c_mm=c,
                         r_squared=r_squared,rmse_mm=rmse,
                         fit_min_m=x.min(),fit_max_m=x.max(),bands=len(x)))
        ax.scatter(x,y,s=42,marker=marker,color=color,label=f'{label}: observed')
        ax.plot(dense,np.polyval([a,b,c],dense),color=color,linestyle='--',
                linewidth=1.8,label=f'{label}: quadratic fit')
        equations.append(f'{label}:  D = {a:.3f}d² {b:+.3f}d {c:+.3f} mm  (R² = {r_squared:.3f})')
    ax.set(title='Experiment 1 | Quadratic fit to observed road height ranges',
           xlabel='LiDAR to cell center: 0.10 m band midpoint d (m)',
           ylabel='Cell height range D (mm)',xlim=(.25,2.25),ylim=(0,None))
    ax.set_xticks([.5,1.,1.5,2.])
    ax.legend(fontsize=8,loc='upper right')
    fig.text(.12,.080,equations[0],fontsize=8,color='#087e8b')
    fig.text(.12,.055,equations[1],fontsize=8,color='#d86735')
    fig.text(.12,.020,f'Unweighted fits to {len(x)} observed bands, {x.min():.2f}–{x.max():.2f} m. Descriptive only; do not extrapolate.',
             fontsize=8,color='#555')
    fig.tight_layout(rect=(0,.13,1,1))
    fig.savefig(output/'experiment1_height_quadratic.png',dpi=220)
    fig.savefig(output/'experiment1_height_quadratic.pdf')
    plt.close(fig)
    with open(output/'quadratic_fit.csv','w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(fits[0]));writer.writeheader();writer.writerows(fits)


def fit_saturating(x,y):
    """Fit D(d)=floor+amplitude*exp(-rate*(d-min(x))) with nonnegative parameters."""
    t=x-x.min()
    best=None
    for rate in np.geomspace(.02,20,12000):
        shape=np.exp(-rate*t)
        amplitude,floor=np.linalg.lstsq(np.column_stack((shape,np.ones_like(shape))),y,rcond=None)[0]
        if amplitude<0:
            amplitude=0.;floor=max(0.,float(np.mean(y)))
        elif floor<0:
            floor=0.;amplitude=max(0.,float(np.dot(y,shape)/np.dot(shape,shape)))
        predicted=floor+amplitude*shape
        sse=float(np.sum((y-predicted)**2))
        if best is None or sse<best[0]:
            best=(sse,float(floor),float(amplitude),float(rate))
    return best


def draw_saturating(fine_summary_csv,output):
    """Fit a monotone decreasing curve with a nonnegative horizontal asymptote."""
    with open(fine_summary_csv,newline='',encoding='utf-8') as stream:
        rows=list(csv.DictReader(stream))
    x=np.array([float(row['distance_center_m']) for row in rows])
    if len(x)<4:raise ValueError('At least four measured distance bands are required')
    dense=np.linspace(x.min(),x.max(),300)
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2})
    specs=[
        ('height_median_mm','Median height','#087e8b','o','mm'),
        ('height_p95_mm','95th percentile height','#d86735','s','mm'),
        ('points_median','Median points','#386fa4','o','points'),
        ('points_p95','95th percentile points','#7861a5','s','points')]
    fits=[];fitted={}
    for key,label,color,marker,unit in specs:
        y=np.array([float(row[key]) for row in rows])
        sse,floor,amplitude,rate=fit_saturating(x,y)
        r_squared=1-sse/float(np.sum((y-y.mean())**2))
        rmse=float(np.sqrt(sse/len(y)))
        fits.append(dict(series=key,unit=unit,asymptote=floor,amplitude=amplitude,
                         rate_per_m=rate,r_squared=r_squared,rmse=rmse,
                         fit_min_m=x.min(),fit_max_m=x.max(),bands=len(x)))
        fitted[key]=(y,floor,amplitude,rate,r_squared)

    def paint(ax,part):
        for key,label,color,marker,unit in specs[part]:
            y,floor,amplitude,rate,_=fitted[key]
            ax.scatter(x,y,s=38,marker=marker,color=color,alpha=.6,
                       label=f'{label}: observed')
            ax.plot(dense,floor+amplitude*np.exp(-rate*(dense-x.min())),
                    color=color,linewidth=1.8,label=f'{label}: fit')
        ax.set(xlim=(.25,2.25),ylim=(0,None))
        ax.set_xticks([.5,1.,1.5,2.])
        ax.legend(fontsize=8,loc='upper right')

    fig,(ax,bx)=plt.subplots(2,1,figsize=(8.2,8.0),sharex=True,
                              gridspec_kw={'height_ratios':[1.35,1]})
    paint(ax,slice(0,2));paint(bx,slice(2,4))
    ax.set(title='Experiment 1 | Road height range and points per cell',
           ylabel='Cell height range D (mm)')
    bx.set(xlabel='LiDAR to cell center: 0.10 m band midpoint d (m)',
           ylabel='Points per valid cell')
    fig.text(.12,.025,'Solid curves: decreasing fits to 20 observed bands, 0.30–2.20 m; no extrapolation.',
             fontsize=8,color='#555')
    fig.tight_layout(rect=(0,.055,1,1))
    fig.savefig(output/'experiment1_height_saturating.png',dpi=220)
    fig.savefig(output/'experiment1_height_saturating.pdf')
    plt.close(fig)

    for part,name,title,ylabel,symbol in [
        (slice(0,2),'experiment1_height_saturating_only','Experiment 1 | Road height range','Cell height range D (mm)','D'),
        (slice(2,4),'experiment1_points_saturating','Experiment 1 | Points per valid road cell','Points per valid cell N','N')]:
        fig,ax=plt.subplots(figsize=(8.2,5.4))
        paint(ax,part)
        ax.set(title=title,xlabel='LiDAR to cell center: 0.10 m band midpoint d (m)',ylabel=ylabel)
        for j,(key,label,color,_,unit) in enumerate(specs[part]):
            _,floor,amplitude,rate,r_squared=fitted[key]
            fig.text(.12,.080-.025*j,
                     f'{label}: {symbol} = {floor:.3f} + {amplitude:.3f} exp[-{rate:.3f}(d−{x.min():.2f})]  (R² = {r_squared:.3f})',
                     fontsize=8,color=color)
        fig.text(.12,.020,'Unweighted fits to 20 observed bands (0.30–2.20 m); descriptive, no extrapolation.',
                 fontsize=8,color='#555')
        fig.tight_layout(rect=(0,.13,1,1))
        fig.savefig(output/f'{name}.png',dpi=220)
        plt.close(fig)
    with open(output/'saturating_fit.csv','w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(fits[0]));writer.writeheader();writer.writerows(fits)


def draw(cells_csv, output, experiment2_cells=None):
    bands = defaultdict(lambda: ([], []))
    with open(cells_csv, newline='', encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            band = (float(row['distance_low_m']), float(row['distance_high_m']))
            bands[band][0].append(float(row['height_range_m']) * 1000)
            bands[band][1].append(float(row['point_count']))
    if not bands:
        raise ValueError(f'No valid cells in {cells_csv}')
    keys = sorted(bands)
    centers = [(lo + hi) / 2 for lo, hi in keys]
    widths = [(hi - lo) * .85 for lo, hi in keys]
    heights = [bands[key][0] for key in keys]
    points = [bands[key][1] for key in keys]

    plt.rcParams.update({'font.size': 10, 'axes.grid': True, 'grid.alpha': .2})
    fig, (full, zoom, count) = plt.subplots(
        3, 1, figsize=(8.2, 9.3), sharex=True,
        gridspec_kw={'height_ratios': [1.1, 1.1, .9]})

    boxes(full, heights, centers, widths, '#777777')
    full.set(title='Experiment 1 | Stationary flat road (Experiment 2 scale)',
             ylabel='Cell height range (mm)', ylim=(0, 160))
    boxes(zoom, heights, centers, widths, '#777777')
    zoom.set(ylabel='Cell height range (mm)', ylim=(0, 30),
             title='Road detail (0–30 mm)')
    boxes(count, points, centers, widths, '#6e8195')
    count.set(xlabel='Horizontal distance from LiDAR to cell center (m)',
              ylabel='Points per valid cell', ylim=(0, None))
    count.set_xlim(.05, 2.27)
    count.set_xticks([.1, .3, .5, 1., 1.5, 2.])
    fig.text(.12, .012,
             'Boxes span 0.25 m distance bands; box: 25th–75th pct; black line: median; whiskers: 5th–95th pct.',
             fontsize=8, color='#555')
    fig.tight_layout(rect=(0, .035, 1, 1))
    output.mkdir(parents=True, exist_ok=True)
    fig.savefig(output / 'experiment1_distance.png', dpi=220)
    fig.savefig(output / 'experiment1_distance.pdf')
    plt.close(fig)
    common = '0.25 m road distance bands; box: 25th–75th pct; line: median; whiskers: 5th–95th pct.'
    save_single(output, 'experiment1_road_full_scale.png', heights, centers, widths,
                '#777777', 'Experiment 1 | Road height range (Experiment 2 scale)',
                'Cell height range (mm)', (0, 160), common)
    save_single(output, 'experiment1_road_detail.png', heights, centers, widths,
                '#777777', 'Experiment 1 | Road height range (0–30 mm)',
                'Cell height range (mm)', (0, 30), common)
    save_single(output, 'experiment1_point_counts.png', points, centers, widths,
                '#6e8195', 'Experiment 1 | Points per valid road cell',
                'Points per valid cell', (0, None), common)
    if experiment2_cells is not None:
        save_comparison(output, keys, heights, experiment2_cells)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--cells', type=Path, help='Experiment 1 cells.csv')
    source.add_argument('--zip', type=Path, help='Experiment 1 analysis ZIP (cells.csv) or raw rosbag ZIP (.db3)')
    parser.add_argument('--output', type=Path, default=Path('experiment1'))
    parser.add_argument('--experiment2-cells', type=Path,
                        help='Experiment 2 cells.csv for an additional comparison PNG')
    parser.add_argument('--experiment2-zip', type=Path,
                        help='Experiment 2 analysis ZIP containing cells.csv (for comparison)')
    parser.add_argument('--align-experiment2', action='store_true',
                        help='Regroup road cells at experiment 2 distances using ±0.10 m radial windows')
    parser.add_argument('--half-meter', action='store_true',
                        help='Regroup road cells into 0.5 m bands with clean x ticks 0.5, 1.0, 1.5, 2.0')
    parser.add_argument('--fine-bins', action='store_true',
                        help='Use observed 0.10 m distance bands for a continuous-looking measured profile')
    parser.add_argument('--quadratic', action='store_true',
                        help='Fit quadratic curves to the observed 0.10 m road height summaries')
    parser.add_argument('--saturating', action='store_true',
                        help='Fit decreasing curves with nonnegative asymptotes to observed 0.10 m bands')
    parser.add_argument('--also-half-meter', action='store_true',
                        help='With --align-experiment2, also save the 0.5 m band graph from the same data')
    parser.add_argument('--also-fine-bins', action='store_true',
                        help='With --align-experiment2, also save the measured 0.10 m band profile')
    parser.add_argument('--also-quadratic', action='store_true',
                        help='With --align-experiment2, also save quadratic fits to the 0.10 m profile')
    parser.add_argument('--also-saturating', action='store_true',
                        help='With --align-experiment2, also save decreasing asymptotic fits')
    args = parser.parse_args()
    if sum((args.half_meter,args.fine_bins,args.quadratic,args.saturating,args.align_experiment2))>1:
        parser.error('Choose one of --half-meter, --fine-bins, --quadratic, --saturating, or --align-experiment2')
    if args.also_half_meter and not args.align_experiment2:
        parser.error('--also-half-meter requires --align-experiment2')
    if args.also_fine_bins and not args.align_experiment2:
        parser.error('--also-fine-bins requires --align-experiment2')
    if args.also_quadratic and not args.align_experiment2:
        parser.error('--also-quadratic requires --align-experiment2')
    if args.also_saturating and not args.align_experiment2:
        parser.error('--also-saturating requires --align-experiment2')
    if args.experiment2_cells and args.experiment2_zip:
        parser.error('Choose either --experiment2-cells or --experiment2-zip')

    def extract_csv(archive, destination):
        with zipfile.ZipFile(archive) as z:
            matches = [info for info in z.infolist() if not info.is_dir() and
                       Path(info.filename).name == 'cells.csv']
            if len(matches) != 1:
                raise ValueError(f'{archive}: expected exactly one cells.csv, found {len(matches)}')
            with z.open(matches[0]) as src, open(destination, 'wb') as dst:
                shutil.copyfileobj(src, dst)
        return destination

    with tempfile.TemporaryDirectory(prefix='experiment1_plot_') as tempdir:
        temp = Path(tempdir)
        cells = args.cells or Path('experiment1/cells.csv')
        if args.zip:
            with zipfile.ZipFile(args.zip) as z:
                filenames = [info.filename for info in z.infolist() if not info.is_dir()]
                csv_names = [name for name in filenames if Path(name).name == 'cells.csv']
                db_names = [name for name in filenames if name.lower().endswith('.db3')]
                if len(csv_names) == 1:
                    cells = extract_csv(args.zip, temp / 'cells.csv')
                elif len(db_names) == 1:
                    original_name = db_names[0]
                    bag = temp / Path(original_name).name
                    with z.open(original_name) as src, open(bag, 'wb') as dst:
                        shutil.copyfileobj(src, dst)
                    if original_name + '-wal' in filenames:
                        with z.open(original_name + '-wal') as src, open(str(bag) + '-wal', 'wb') as dst:
                            shutil.copyfileobj(src, dst)
                    analyzed = temp / 'analysis'
                    subprocess.run([sys.executable, str(Path(__file__).with_name('analyze_experiment1.py')),
                                    '--bag', str(bag), '--output', str(analyzed)], check=True)
                    cells = analyzed / 'cells.csv'
                else:
                    raise ValueError(f'{args.zip}: need one cells.csv or one .db3; found {len(csv_names)} CSVs and {len(db_names)} DBs')
        experiment2 = args.experiment2_cells
        if args.experiment2_zip:
            experiment2 = extract_csv(args.experiment2_zip, temp / 'experiment2_cells.csv')
        if args.half_meter:
            draw_half_meter(cells,args.output)
        elif args.fine_bins:
            draw_fine(cells,args.output)
        elif args.quadratic:
            draw_fine(cells,args.output)
            draw_quadratic(args.output/'summary_fine.csv',args.output)
        elif args.saturating:
            draw_fine(cells,args.output)
            draw_saturating(args.output/'summary_fine.csv',args.output)
        elif args.align_experiment2:
            draw_aligned(cells, args.output, experiment2)
            if args.also_half_meter:
                draw_half_meter(cells,args.output)
            if args.also_fine_bins:
                draw_fine(cells,args.output)
            if args.also_quadratic:
                if not args.also_fine_bins:
                    draw_fine(cells,args.output)
                draw_quadratic(args.output/'summary_fine.csv',args.output)
            if args.also_saturating:
                if not (args.also_fine_bins or args.also_quadratic):
                    draw_fine(cells,args.output)
                draw_saturating(args.output/'summary_fine.csv',args.output)
        else:
            draw(cells, args.output, experiment2)
