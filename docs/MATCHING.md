# Can the two ARX X5 archives be paired?

**No.** This audit checks two historical archives. No head-to-head experiment was run. The target names correspond in layout order, but all six published Skydive-JSON episodes exceeded Embodive's 200-step budget. The shortest used 484 steps. The public CSV files contain episode summaries and decision timings, so they cannot establish the state at step 200.

## Reproduce the check

Run from the Embodive repository root using Python 3.10+ and existing local checkouts. Preserve original file bytes and line endings. The example assumes Skydive-RUA and RoboDojo are siblings of Embodive. The checker reads files and, for Git checkouts, checks HEAD. It never imports third-party code, loads a model, starts Isaac Sim or calls a service.

```sh
python -B -S -m tools.check_robodojo --embodive . --rua ../Skydive-RUA --dojo ../RoboDojo
python -B -S -m unittest tests.test_check_robodojo -v
```

The expected comparison exit code is **3** for intact but incompatible records. Invalid files or missing evidence give **2**. Add `--inspect` to exit **0** for intact evidence while keeping `comparison.eligible=false` in the JSON. Omitting `--dojo` skips the installed RoboDojo tree check and leaves native task identity unverified. The unit tests read this checkout's frozen X5 evidence. They do not require the upstream trees.

## What can be verified

* [Roboparty/skydive-RUA evaluation protocol](https://github.com/Roboparty/skydive-RUA/blob/bf8da46bf814eeee68ebde18b7a6bd31bfcdf2c5/docs/robodojo/README.md#L20-L38), [episodes](https://github.com/Roboparty/skydive-RUA/blob/bf8da46bf814eeee68ebde18b7a6bd31bfcdf2c5/docs/robodojo/episodes.csv) and [timings](https://github.com/Roboparty/skydive-RUA/blob/bf8da46bf814eeee68ebde18b7a6bd31bfcdf2c5/docs/robodojo/timings.csv) are pinned by SHA-256. The checker joins all 24 episode rows to 675 valid responses using configuration and layout, checks ticket uniqueness within each episode and reconciles the two counts per episode. The Skydive-JSON subset has 136 invitations, 133 valid replies and 124 executions. Its median invitation-to-reply time is 688 ms. Median source-frame-to-execution time is 1,271.59 ms for executed replies only. These intervals overlap.
* The [Embodive manifest](../evidence/x5_reference01/manifest.json) identifies nine source files under [experiments/x5](../experiments/x5/), six layout files and the X5 configuration. The audit binds each case to its protocol, observation, calibration, warmup, head image, detector output, plan and recorded result. `obs.json` contains joints and instruction. It does not establish the complete post-reset scene. The checker verifies recorded native rewards against success flags. It cannot independently recompute contacts or rewards from images.
* The inspected RoboDojo revision is `1c1755931445fa74c4ccf3a6dcd240fc9bf2f85e`. Its `task/RoboDojo/tasks/general_pickup.py` sets a 200-step limit. The task file digest in the checker describes the inspected checkout. The historical Embodive manifest did not hash this file. RUA supplies no corresponding digest. A nominal seed of 0 in both reports does not establish identical per-layout resets.

| Condition | RUA Skydive-JSON report | Embodive x5_reference01 |
|---|---|---|
| Task and rate | general_pickup, ARX X5 dual, Isaac Sim 5.1, 25 Hz | Same nominal setting |
| Step cap | 1,500 | 200 |
| Inference | Simulation continues | Simulation pauses |
| Policy observations | Head and both wrists, update every four steps | One warmed head frame |
| Actions | Incremental JSON commands, generic IK | Local detector and scripted joint sequence |
| Wall time | Control loop excluding startup and loading | Cold process plus audit, child timeout 520 s |

The local `first_action_s` ends before the motion loop. It does not timestamp a cloud reply or a control-step receipt. Neither a per-reply ratio nor a paired throughput estimate follows from these records.

## Evidence missing for a paired run

The [upstream release description](https://github.com/Roboparty/skydive-RUA/blob/bf8da46bf814eeee68ebde18b7a6bd31bfcdf2c5/README.md#L43) says the evaluation used a separate environment and executor. The included pad demo and generic action profile cannot recover that executor.

The public records lack the original runner configuration and model prompt, the exact RoboDojo revision and changes permitting 1,500 steps, and per-layout reset snapshots. A paired experiment would need to establish a common observation feed, action interface, time progression, step cap and scorer for both controllers. It would also need synchronized command and reward traces, including failed trials and consistent timing boundaries. The archive checker reports these gaps without generating a paired score.
