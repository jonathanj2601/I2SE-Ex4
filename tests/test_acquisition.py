from pathlib import Path
import subprocess
import sys

import pytest

from media_factory import make_video
from racecar.acquisition.camera import CameraConfig, PreviewServer, run_diagnostic


def test_network_diagnostic_does_not_create_output_without_authorization(tmp_path):
    output = tmp_path / "not-created"
    with pytest.raises(PermissionError):
        run_diagnostic(CameraConfig("rtsp://172.16.11.1/live/ch00_1"), output, serve=False)
    assert not output.exists()


def test_camera_worker_report_and_rotation(tmp_path):
    source = make_video(tmp_path / "input.mkv")
    output = tmp_path / "diagnostic"
    result = run_diagnostic(CameraConfig(str(source), max_frames=8, rotation=90), output, serve=False)
    assert result["frames"] == 8
    assert result["status"] == "complete"
    assert result["physical_motion_available"] is False
    assert result["width"] == 160 and result["height"] == 96
    assert (output / "camera_report.json").is_file()
    assert len((output / "frame_diagnostics.csv").read_text().splitlines()) == 9
    import cv2
    assert cv2.imread(str(output / "first_frame.png")).shape[:2] == (160, 96)


def test_truncated_input_produces_report_instead_of_hanging(tmp_path):
    source = tmp_path / "broken.mp4"
    source.write_bytes(b"not a video")
    result = run_diagnostic(CameraConfig(str(source), duration_s=2, open_timeout_s=1,
                                         read_timeout_s=1), tmp_path / "broken-report", serve=False)
    assert result["status"] == "error"
    assert result["interruptions"] == 1
    assert result["frames"] == 0


def test_camera_entrypoint_is_independent_and_has_no_arm_option():
    root = Path(__file__).resolve().parents[1]
    process = subprocess.run([sys.executable, str(root / "scripts/camera_diagnostic.py"), "--help"],
                             capture_output=True, text=True, timeout=15)
    assert process.returncode == 0
    assert "--allow-network" in process.stdout
    assert "--arm" not in process.stdout


def test_camera_preview_http_is_local_and_reports_no_motion():
    import httpx
    preview = PreviewServer(port=0)
    preview.start()
    try:
        base = f"http://127.0.0.1:{preview.server.server_port}"
        with httpx.Client(trust_env=False, timeout=3) as client:
            assert "No motor-control sender" in client.get(base).text
            status = client.get(base + "/status").json()
            assert status["physical_motion_available"] is False
            assert status["frames"] == 0
            assert client.get(base + "/frame.jpg").status_code == 404
    finally:
        preview.close()


def test_mjpeg_delivers_continuously_instead_of_polling():
    import importlib.util
    path=Path(__file__).resolve().parents[1]/'scripts'/'benchmark_preview.py'
    spec=importlib.util.spec_from_file_location('preview_benchmark',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    result=module.measure(duration=.5,source_fps=20)
    assert result['received_frames']>=6
    assert result['local_delivery_fps']>8


def test_preview_stop_button_signals_capture_stop():
    import threading
    import httpx
    stop=threading.Event()
    preview=PreviewServer(port=0,on_stop=stop.set);preview.start()
    try:
        response=httpx.post(f'http://127.0.0.1:{preview.server.server_port}/stop',trust_env=False)
        assert response.status_code==202 and stop.is_set()
    finally: preview.close()


def test_continuous_mode_and_explicit_duration_have_distinct_stop_reasons(tmp_path):
    source=make_video(tmp_path/'timing.mkv',count=400)
    continuous=run_diagnostic(CameraConfig(str(source),max_frames=4),tmp_path/'continuous',serve=False)
    assert continuous['configuration']['duration_s']==0
    assert continuous['stop_reason']=='frame-limit'
    timed=run_diagnostic(CameraConfig(str(source),duration_s=.01),tmp_path/'timed',serve=False)
    assert timed['status']=='complete' and timed['stop_reason']=='duration-limit'
    assert timed['frames']<400


def test_windows_launcher_runs_without_powershell_or_network(tmp_path):
    import os
    root=Path(__file__).resolve().parents[1]
    launcher=root/'scripts'/'camera_preview.cmd'
    assert 'powershell' not in launcher.read_text().lower()
    if os.name!='nt':
        pytest.skip('Windows launcher regression')
    result=subprocess.run(['cmd.exe','/d','/c',str(launcher)],input='\n\n',capture_output=True,
                          text=True,cwd=tmp_path,timeout=10)
    assert result.returncode==0,result.stderr
    assert 'Cancelled; no connection opened.' in result.stdout
