"""Independently scheduled command expiration; tested without a physical sender."""
import threading
import time
from typing import Protocol

from ..models import DriveCommand, SafetyState


class Actuator(Protocol):
    def apply(self, command: DriveCommand) -> None: ...


class MockActuator:
    def __init__(self):
        self.commands=[]

    def apply(self, command):
        self.commands.append(command)


class SafetySupervisor:
    def __init__(self, actuator: Actuator, *, physical=False, hardware_verified=False,
                 clock=time.monotonic_ns, max_frame_age_s=.20, race_duration_s=60):
        if max_frame_age_s<=0 or race_duration_s<=0:
            raise ValueError("Safety time limits must be positive")
        self.actuator,self.physical,self.hardware_verified=actuator,physical,hardware_verified
        self.clock=clock
        self.frame_timeout_ns=int(max_frame_age_s*1e9)
        self.race_duration_ns=int(race_duration_s*1e9)
        self.state=SafetyState.DISARMED
        self.reason=""
        self.command=None
        self.started_ns=None
        self.last_frame_ns=None
        self.lock=threading.RLock()

    def arm(self, *, operator_confirmed=False):
        with self.lock:
            if not operator_confirmed:
                raise PermissionError("Deliberate arming confirmation is required")
            if self.physical and not self.hardware_verified:
                raise PermissionError("Physical hardware verification is required")
            if self.state not in {SafetyState.DISARMED,SafetyState.STOPPED}:
                raise RuntimeError("Fault must be explicitly cleared before arming")
            self.command=None
            self.last_frame_ns=None
            self.state=SafetyState.ARMED

    def start(self):
        with self.lock:
            if self.state!=SafetyState.ARMED:
                raise RuntimeError("Supervisor is not armed")
            self.started_ns=self.clock()
            self.state=SafetyState.RUNNING

    def submit(self, command: DriveCommand, frame_received_ns: int):
        with self.lock:
            now=self.clock()
            if self.state!=SafetyState.RUNNING:
                return False
            if not command.is_valid_at(now):
                self.stop("expired-command",fault=True)
                return False
            if frame_received_ns>now or now-frame_received_ns>self.frame_timeout_ns:
                self.stop("stale-frame",fault=True)
                return False
            self.command,self.last_frame_ns=command,frame_received_ns
            return True

    def stop(self, reason="emergency-stop", *, fault=False):
        with self.lock:
            already_faulted=self.state==SafetyState.FAULT
            self.command=None
            if not already_faulted:
                self.reason=reason
            self.state=SafetyState.FAULT if fault or already_faulted else SafetyState.STOPPED
            try:
                self.actuator.apply(DriveCommand.neutral(self.clock()))
            except Exception:
                self.state=SafetyState.FAULT
                self.reason="communication-failure-during-stop"

    def clear_fault(self, *, operator_confirmed=False):
        with self.lock:
            if not operator_confirmed:
                raise PermissionError("Fault clearance requires operator confirmation")
            if self.state==SafetyState.RUNNING:
                raise RuntimeError("Stop before clearing state")
            self.state=SafetyState.DISARMED
            self.reason=""
            self.command=None

    def tick(self):
        with self.lock:
            now=self.clock()
            if self.state!=SafetyState.RUNNING:
                return
            if now-self.started_ns>=self.race_duration_ns:
                self.stop("race-finished")
            elif self.command is None or not self.command.is_valid_at(now):
                self.stop("missing-or-expired-command",fault=True)
            elif self.last_frame_ns is None or now-self.last_frame_ns>self.frame_timeout_ns:
                self.stop("stale-frame",fault=True)
            else:
                try:
                    self.actuator.apply(self.command)
                except Exception:
                    self.stop("communication-failure",fault=True)

    def run(self, shutdown_event, frequency_hz=20):
        if frequency_hz<=0:
            raise ValueError("Frequency must be positive")
        try:
            while not shutdown_event.wait(1/frequency_hz):
                self.tick()
        finally:
            self.stop("shutdown")
