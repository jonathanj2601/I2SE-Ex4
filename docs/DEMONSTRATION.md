# Demonstration and required recordings

The class demonstration must include actual autonomous driving on the real track,
original car FPV, an annotated FPV derivative with Wheel/speed/confidence/geometry,
native-rate telemetry and a manually filmed external iPhone video. Synthetic laps
and software tests do not replace this evidence. The run of 29 December 2026 has all of
these files; the combined video and the CSV are in [demo](../demo). The demonstration in class is still to be done.

1. Verify the hardware and stopping behavior in FINALS_HE.md before floor racing.
2. Start the external iPhone recording before the run; keep the whole car/track in
   view. The laptop can operate the controller while the phone records.
3. Enable recording and capture a common visible event in both cameras: the large
   /sync screen or a clearly visible card/flash. A software countdown timestamp
   alone is not exposure-time synchronization unless both recordings see it.
4. Arm deliberately, run the supervised autonomous race without human steering or
   throttle, and use Stop if necessary. An intervention invalidates that attempt;
   keep its evidence rather than removing the failure.
5. Preserve session ID/configuration, original.mp4 (or documented original.nut),
   overlay.mp4, telemetry.csv, diagnostics, manifest, external video and marker times.
   `scripts\combine_videos.cmd` joins the external video and the overlay at real speed.
6. Run verify-recording and review source/overlay/frame correspondence. Obtain real
   lap times and containment judgments from the footage; physical lap counting is
   not independently certified by the current dashboard.
7. Explain architecture, uncertainty, simulator truth separation, failures, tuning
   choices and AI assistance. Show offline startup and the smartphone UI separately.

Only reviewed public source/docs are pushed. Raw assignment material, references,
private photos, profiles and all other recordings stay outside Git. The owner submits the
repository link and class evidence; no submission form is filled automatically.
