import threading
import time

import numpy as np

from racecar.recording.coordinator import RecordingCoordinator
from racecar.recording.session import RecordingFrame
from racecar.recording.verify import verify_session


def test_stop_does_not_wait_for_slow_finalization_and_new_segment_is_independent(tmp_path):
    manager=RecordingCoordinator(tmp_path)
    first=manager.start({'mode':'test'})
    image=np.zeros((96,160,3),np.uint8)
    manager.submit(RecordingFrame(0,1.,image,image,50,0,{}))
    entered,release=threading.Event(),threading.Event()
    original_close=manager.session.close
    def slow_close():
        entered.set();release.wait(3);original_close()
    manager.session.close=slow_close
    started=time.perf_counter();manager.stop()
    assert time.perf_counter()-started<.05
    assert entered.wait(2)
    second=manager.start({'mode':'test'})
    assert first!=second
    manager.submit(RecordingFrame(1,2.,image,image,50,0,{}))
    release.set();manager.close()
    assert verify_session(tmp_path/first)['valid']
    assert verify_session(tmp_path/second)['valid']
