"""Offline camera calibration and printable target generation."""
from pathlib import Path
import argparse
import glob
import json
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.calibration.camera import detect_boards,fit_ground_plane,fit_lens


def target(path,columns,rows,square_mm):
    margin=20
    width=(columns+1)*square_mm+2*margin
    height=(rows+1)*square_mm+2*margin
    elements=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}mm" height="{height}mm" viewBox="0 0 {width} {height}">',
              f'<rect width="{width}" height="{height}" fill="white"/>']
    for y in range(rows+1):
        for x in range(columns+1):
            if (x+y)%2==0:
                elements.append(f'<rect x="{margin+x*square_mm}" y="{margin+y*square_mm}" width="{square_mm}" height="{square_mm}" fill="black"/>')
    elements.append(f'<text x="20" y="10" font-size="4">{columns} x {rows} inner corners; nominal square {square_mm} mm. Print at 100%; measure actual squares.</text></svg>')
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text('\n'.join(elements),encoding='utf-8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    board=sub.add_parser('target')
    board.add_argument('--output',type=Path,default=root/'local/calibration/target.svg')
    board.add_argument('--columns',type=int,default=9)
    board.add_argument('--rows',type=int,default=6)
    board.add_argument('--square-mm',type=float,default=20)
    lens=sub.add_parser('lens')
    lens.add_argument('--images',required=True,help='Local image glob; use native, unrotated camera frames')
    lens.add_argument('--columns',type=int,default=9)
    lens.add_argument('--rows',type=int,default=6)
    lens.add_argument('--square-mm',type=float,required=True,help='Measured printed square size')
    lens.add_argument('--output',type=Path,default=root/'local/calibration/lens.json')
    ground=sub.add_parser('ground')
    ground.add_argument('--points',type=Path,required=True,help='JSON with normalized_pixels and forward_right_m')
    ground.add_argument('--output',type=Path,default=root/'local/calibration/ground.json')
    args=parser.parse_args()
    if args.action=='target':
        if min(args.columns,args.rows)<3 or not 5<=args.square_mm<=50:
            parser.error('Use at least 3x3 inner corners and 5–50 mm squares')
        target(args.output,args.columns,args.rows,args.square_mm)
        print(args.output)
    elif args.action=='lens':
        paths=sorted(glob.glob(args.images))
        corners,size,accepted=detect_boards(paths,args.columns,args.rows)
        result,report=fit_lens(corners,size,columns=args.columns,rows=args.rows,square_m=args.square_mm/1000)
        result.save(args.output)
        report['accepted_images']=accepted
        args.output.with_suffix('.report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        print(json.dumps({'saved':str(args.output),'model':result.model,'heldout_rms_px':result.heldout_rms_px}))
    else:
        data=json.loads(args.points.read_text(encoding='utf-8'))
        matrix,report=fit_ground_plane(data['normalized_pixels'],data['forward_right_m'])
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps({'image_to_ground':matrix.tolist(),**report},indent=2),encoding='utf-8')
        print(json.dumps(report))
