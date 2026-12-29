# Assignment checklist

Checked on 29 December 2026 against the complete assignment text. "Lecturer, via owner"
marks requirements that are **not in the written assignment**.

| # | Source quote | Status | Evidence / what is missing |
|---|---|---|---|
| 1 | "perform a full (single) loop on the given track in under 1 minute" | **Missing** | Three physical attempts on 29 December failed in an end turn; laps are simulated only |
| 2 | "without getting off the track(stay in the lane)" | **Missing** | Must be visible in the external video |
| 3 | "maximize the number of laps ... in 1 minute" | **Missing** | Target: at least 4 laps |
| 4 | "without any 'human in the loop'" | Done in software | Show an unassisted run |
| 5 | "compute in real time the middle line and mark it (say in yellow)" | Done | Overlay; checked on real recordings |
| 6 | "mark the required controls in terms of wheel and speed" | Done | Overlay, 50% wheel is straight ahead |
| 7 | "Find (or construct) a related simulation" ... "as close as possible to the physical video" | Done | `run.cmd simulate`; `scripts/simulate_photo_track.py` renders the real tracks |
| 8 | "design a control loop framework for driving the car in the simulation" | Done | ARCHITECTURE.md, simulated laps in DIAGNOSIS.md |
| 9 | "simple smartphone app (web-based application)" | Partly | The local web page is responsive; never opened on a real phone |
| 10 | "Create a repository, define the problem and the scope" (README) | Done | README.md |
| 11 | "Define an SRS document" | Done | SRS.md |
| 12 | "short technical review on related simulations" | Done | SIMULATION_REVIEW.md |
| 13 | "training mechanism & benchmark ... both in simulation and on real videos" | Done | TUNING_AND_BENCHMARKS.md, DIAGNOSIS.md; parameter tuning, no neural training |
| 14 | "Define a testing strategy" | Done | TESTING.md and the test suite |
| 15 | "Perform a set of races; make sure to record everything" | **Missing** | The physical session, SESSION_HE.md |
| 16 | "Original video, Overlay Video, CSV file with <time, frame. wheel, and speed>" | Done in software | Produced for every run; needs one from a real lap |
| 17 | "at the original video frame rate" | Done in software | `verify-recording` checks every frame |
| 18 | "well-recorded demo in class" | **Missing** | Owner, in class |
| 19 | "short description of the framework results" | Partly | RACE_RESULTS.md; add the physical results |
| 20 | "applicable for the common student ... KISS and fun" | Partly | One launcher and a Hebrew guide; not tried by another student |
| 21 | External video and POV of the same run, synchronized, real speed (lecturer, via owner) | **Missing** | Tool ready: `scripts/combine_videos.cmd` |

## Unclear; ask the lecturer

- **Grading.** The text only calls one lap "the minimal requirement in order to pass".
  60 for one lap and four laps as the target come from the lecturer via the owner.
- **Track.** "The actual track may change". The owner was told that any provided track,
  including Track 1, is allowed.
- **Submission.** The text gives no deadline, form, file format or video length. The
  report format is also not defined beyond a "short description".
- **Direction.** Neither clockwise nor counter-clockwise is required.
- **Where the car's run must happen.** "The actual racing will be held in TA sessions
  and in class": ask whether a video recorded elsewhere counts.
