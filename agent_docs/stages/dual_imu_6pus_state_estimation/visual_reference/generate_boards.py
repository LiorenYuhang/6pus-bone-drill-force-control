"""Generate exact vector cells; black outer tag edge defines tag_size_m."""
import argparse
from pathlib import Path
import cv2
from core import load_config,DICTIONARY

def generate(config,out):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    for name,b in config['boards'].items():
        w,h=b['width_m']*1000,b['height_m']*1000
        svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="{h}mm" viewBox="0 0 {w} {h}">',f'<rect width="{w}" height="{h}" fill="white"/>']
        for t in b['tags']:
            # 36h11 contains 6x6 data bits plus a one-cell black border.
            img=cv2.aruco.drawMarker(DICTIONARY,t['id'],8)
            s=b['tag_size_m']*1000;x,y=[v*1000 for v in t['center_m']]
            svg.append(f'<g transform="translate({x},{y}) rotate({t.get("yaw_rad",0)*180/3.141592653589793}) translate({-s/2},{-s/2})">')
            for row in range(8):
                for col in range(8):
                    if img[row,col]==0:svg.append(f'<rect x="{col*s/8}" y="{row*s/8}" width="{s/8}" height="{s/8}" fill="black"/>')
            svg.append('</g>')
        svg.append('</svg>');(out/f'{name}_template.svg').write_text('\n'.join(svg))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',default=str(Path(__file__).parent/'config/boards_template.yaml'));p.add_argument('--out',default=str(Path(__file__).parent/'boards'));a=p.parse_args();generate(load_config(a.config),a.out)
