from pathlib import Path
import argparse
import sys
import ipaddress
import secrets

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))

if __name__=='__main__':
    import uvicorn
    from racecar.runtime import request_full_speed
    from racecar.web.app import create_app
    request_full_speed()
    parser=argparse.ArgumentParser(description='Offline dashboard; hardware disabled unless explicitly authorized')
    parser.add_argument('--host',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=8000)
    parser.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument('--camera-source',help='Known RTSP URL or local diagnostic video; no discovery/probing')
    parser.add_argument('--allow-camera',action='store_true',help='Requires manual PREVIEW confirmation before network capability is enabled')
    parser.add_argument('--hardware-profile',type=Path)
    parser.add_argument('--allow-motors',action='store_true',help='Requires verified profile, presence and manual ARM REAL CAR confirmation')
    parser.add_argument('--access-code-file',type=Path,help='Private local access code for an explicitly selected LAN interface')
    args=parser.parse_args()
    loopback=args.host=='localhost' or ipaddress.ip_address(args.host).is_loopback
    access_code=None
    if not loopback:
        if ipaddress.ip_address(args.host).is_unspecified:
            parser.error('Select a specific private interface address instead of all interfaces')
        if not ipaddress.ip_address(args.host).is_private:
            parser.error('Only localhost or a specific private interface may be used')
        code_path=args.access_code_file or args.root/'local/dashboard_access.txt'
        if not code_path.exists():
            code_path.parent.mkdir(parents=True,exist_ok=True)
            code_path.write_text(secrets.token_urlsafe(12),encoding='utf-8')
        access_code=code_path.read_text(encoding='utf-8').strip()
        if len(access_code)<12: parser.error('The private access code must have at least 12 characters')
        print('Local dashboard access code:',access_code,flush=True)
    if args.allow_camera:
        if not args.camera_source: parser.error('--camera-source is required')
        if input('Camera connection capability only. Type PREVIEW to authorize: ').strip()!='PREVIEW':
            raise SystemExit('Cancelled; no camera connected')
    if args.allow_motors:
        if not args.allow_camera or not args.hardware_profile:
            parser.error('Motor capability requires --allow-camera and --hardware-profile')
        from racecar.hardware.transport import load_verified_profile
        load_verified_profile(args.hardware_profile)
        if input('Operator present, verified stopping and controlled test area. Type ARM REAL CAR: ').strip()!='ARM REAL CAR':
            raise SystemExit('Cancelled; no motor sender initialized')
    uvicorn.run(create_app(args.root,access_code=access_code,camera_source=args.camera_source,allow_network=args.allow_camera,
                          physical_profile=args.hardware_profile,allow_motors=args.allow_motors,
                          operator_present=args.allow_motors),host=args.host,port=args.port)
