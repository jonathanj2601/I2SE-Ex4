# Assignment checklist

Checked on 29 December 2026 against the complete assignment text, after the four-lap run.
"Lecturer, via owner" marks a requirement that is **not in the written assignment**.

| # | Source quote | Status | Evidence / what is missing |
|---|---|---|---|
| 1 | "perform a full (single) loop on the given track in under 1 minute" | **Done** | 12.4-13.0 s per lap, Track 1 clockwise, RACE_RESULTS.md |
| 2 | "without getting off the track(stay in the lane)" | **Done** | External video: no contact with a solid line in any checked frame |
| 3 | "maximize the number of laps ... in 1 minute" | **Done** | 4 laps in 51.6 s; a fifth was not finished |
| 4 | "without any 'human in the loop'" | Done | The whole 60 s run was driven by the program |
| 5 | "compute in real time the middle line and mark it (say in yellow)" | Done | `overlay.mp4`, live page |
| 6 | "mark the required controls in terms of wheel and speed" | Done | `overlay.mp4`; 50% wheel is straight ahead |
| 7 | "Find (or construct) a related simulation" ... "as close as possible to the physical video" | Done | `run.cmd simulate`; `scripts/simulate_photo_track.py` renders the real tracks from private photos |
| 8 | "design a control loop framework for driving the car in the simulation" | Done | ARCHITECTURE.md, RACE_RESULTS.md |
| 9 | "simple smartphone app (web-based application)" | Partly | The web page adapts to a phone screen; never opened on a real phone |
| 10 | "Create a repository, define the problem and the scope" (README) | Done | README.md |
| 11 | "Define an SRS document" | Done | SRS.md |
| 12 | "short technical review on related simulations" | Done | SIMULATION_REVIEW.md |
| 13 | "training mechanism & benchmark ... both in simulation and on real videos" | Done | TUNING_AND_BENCHMARKS.md; parameter tuning, no neural training |
| 14 | "Define a testing strategy" | Done | TESTING.md and the test suite |
| 15 | "Perform a set of races; make sure to record everything" | Done | Every run is recorded; table of runs in RACE_RESULTS.md |
| 16 | "Original video, Overlay Video, CSV file with <time, frame. wheel, and speed>" | Done | Recorded for every run. In Git: the [CSV](../demo/telemetry.csv) and the [combined video](../demo/four_laps_combined.mp4) of the four-lap run |
| 17 | "at the original video frame rate" | Done | `verify-recording`: valid, 1580 rows for 1580 frames |
| 18 | "well-recorded demo in class" | **Open** | Owner, in class |
| 19 | "short description of the framework results" | Done | README.md, RACE_RESULTS.md |
| 20 | "applicable for the common student ... KISS and fun" | Partly | One launcher, Hebrew guides, fresh clone tested on the same computer; not tried by another student |
| 21 | "The actual track may change" | Partly | Only Track 1, clockwise. Track 2 and counter-clockwise fail |
| 22 | External video and POV of the same run, synchronized, real speed (lecturer, via owner) | Done | Combined video; both views agree within about 0.05 s |

## Unclear; ask the lecturer

- **Submission.** The text gives no deadline, form, file format or video length.
- **Where the run must happen.** "The actual racing will be held in TA sessions and in
  class": ask whether the recorded run counts, or whether the car must drive again.
- **Track.** "The actual track may change": ask which track and direction will be used.
- **Grading.** The text only calls one lap "the minimal requirement in order to pass".
