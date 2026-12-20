# Embodive architecture

Embodive separates interpretation from authority. The diagram below shows the
runtime boundary used by the temporal and grasp studies.

```text
task + observations
        │
        ├── local perception
        │     ├── calibrated object boxes
        │     └── feasible identity permutations
        │
        └── provider adapter
              └── bounded candidate intent
                         │
                         ▼
                 local authorization
                 ├── generation / revision
                 ├── expiry and cancellation
                 ├── identity agreement
                 ├── geometry and contact guard
                 └── WAIT on missing or conflicting fields
                         │
                         ▼
                 serialized motion controller
                         │
                 independent physical audit
```

## Boundaries

| Boundary | Input | Output | Authority |
| --- | --- | --- | --- |
| Provider adapter | text and allowed observations | candidate intent | none |
| Temporal association | metric detections and capture times | possible identity set | none |
| Authorization | candidates, identity facts and geometry facts | one expiring permit or `WAIT` | local |
| Controller | a current permit | serialized joint commands | local |
| Auditor | contacts, poses and placement state | scored evidence | read-only |

The provider never writes motion state. A new instruction invalidates an older
uncommitted plan. An expired answer is not retried automatically. A local
recovery action must complete before a new session is opened.

## Backend mailbox

`embodive/backend_mailbox.py` is the replaceable-provider boundary. One scene
epoch has at most one active call and one latest pending request. Requests are
bound locally to an epoch, observation sequence, frame digest, calibration and
deadline. Providers return semantic proposals only. Late, duplicate, stale and
cross-epoch responses remain in the trace and cannot reach the controller.

## Timing contract

All wall-clock measurements begin at the task event and include queueing,
inference, frame age, authorization and controller handoff. Simulation
frequency is reported separately from wall time. Missed control slots and
deadline failures remain in the denominator.

## Test scope

R32 evidence separates CPU contract audits from the official G1 Isaac Sim
open-loop smoke. It does not establish visual closed-loop task success,
hardware transfer or an OpenAI Skydive API guarantee. See
`research/R32.md` for the dated evidence boundary.
