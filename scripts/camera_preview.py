"""Interactive Python launcher; no PowerShell policy changes or shell interpolation."""
from pathlib import Path
import argparse
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))


def main(argv=None):
    parser=argparse.ArgumentParser(description='Camera only, never motor commands')
    parser.add_argument('--duration',type=float,default=0,help='0 = until stopped')
    args=parser.parse_args(argv)
    print('CAMERA ONLY: no motor-control sender. Close other camera clients.')
    print('Duration: '+('until Ctrl+C or the browser Stop button' if args.duration==0 else f'{args.duration:g} seconds'))
    source=input('RTSP URL [rtsp://172.16.11.1/live/ch00_1]: ').strip() or 'rtsp://172.16.11.1/live/ch00_1'
    if input('Type PREVIEW to open this camera connection; Enter cancels: ').strip()!='PREVIEW':
        print('Cancelled; no connection opened.')
        return 0
    from racecar.acquisition.camera import main as diagnostic
    return diagnostic(['--source',source,'--allow-network','--duration',str(args.duration)])


if __name__=='__main__':
    raise SystemExit(main())
