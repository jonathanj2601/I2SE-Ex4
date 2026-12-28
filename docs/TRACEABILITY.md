# Implementation traceability

Statuses are evidence-based. `Planned` means no completed behavior is claimed.

| Area | Requirements | Current state | Evidence / next gate |
|---|---|---|---|
| Repository privacy | NFR05 | Implemented and checked | check-ignore confirmed; tracked-file list empty |
| Contracts | SR02, NFR02 | Implemented; six tests pass | models.py and test_contracts.py |
| Local environment | NFR01 | Installed and locally verified | 26 hash-locked distributions; imports/pip check/offline resolver and codec tests pass; reboot pending |
| Camera-only | FR06, SR05 | Implemented in working tree; physical verification pending | Five diagnostic tests pass; separate commit proposed; no physical connection performed |
| Perception | FR05, FR14–17 | Planned | Eight FPV references, negative clip, synthetic styles |
| Control and supervisor | FR01–04, SR01–04/SR06 | Planned | Mock/failure tests before any physical operation |
| Closed-loop simulation | FR07–08, NFR04 | Planned | Multiple procedural layouts, three appearances |
| Web and recording | FR09–10, NFR03 | Planned | Offline Safari network and frame/CSV checks |
| Tuning and benchmarks | FR11 | Planned | Labeled splits, closed-loop trials and latency reports |
| Physical demonstration/results | FR02–03/FR12 | Not performed | User-operated hardware progression and real evidence |
| Required documents | FR13, NFR06 | Initial README/SRS/architecture/test plan present | Remaining operational and result documents follow features |

The three newly supplied overhead photos are appearance/geometry references only.
They are not FPV calibration images, controller navigation maps or proof of the
competition layout. White, pink and decorated dark styles must be generated in tests
without copying private image pixels into public fixtures.
