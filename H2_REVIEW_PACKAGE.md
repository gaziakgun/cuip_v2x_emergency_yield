# H2 review package (for the vehicle team): what must be reviewed and signed

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved. DRAFT; not an authorization.**

- **Review baseline:** branch `feature/arch-c-native` of `cuip_v2x_emergency_yield`, at the commit that adds this
  file (`git log -1 --format=%H -- H2_REVIEW_PACKAGE.md`). Every signature below applies to that commit only.
  Any later change to a listed file needs a new signature.
- **Status:** local commits only. Not pushed, not merged, not on XM1. XM1 runs yield 638e278 (N5).
- **Deployment of the reviewed commit:** `A2_DEPLOYMENT_PLAN.md`. It is a plan; nothing in it has been done.
- **Panel side (operator GUI, observer only):** `fake_srm_ws` branch `feature/arch-c-native`, pinned exactly at
  **3e4fd59** (`3e4fd59fe40ab72f4d02d1918805c488d4b110db`), no other commit. It is reviewed with the station
  (item 2); it is not a DDS participant.
- **Vehicle team review:** completed 2026-12-21; its corrections are applied in this revision.

Sign every item **1–6** before an H2 session. The N-items in §7 must be closed or dispositioned first.

---

## 1. The profile `vehicle_hil_stop_only`

- **Paths:**
  - `config/vehicle_hil_stop_only.yaml`. History: 989be2c, 3258337, 11e72a6, f8c0cf6, b0febde, 35af4ab; its
    header comment was reworded in the review-baseline commit so that the signed file states no approval value.
  - `launch/vehicle_hil_stop_only.launch.py`, last changed in 35af4ab.
  - `cuip_v2x_emergency_yield/deployment.py`: the profile's start rules (the bench isolation, every
    approved-mode rule below, the invariants). Signed because it holds the gate logic; it holds no approval
    value.
- **Full SHA-256 of the installed files** (checked after install, `A2_DEPLOYMENT_PLAN.md` §3; paths relative
  to `install/cuip_v2x_emergency_yield`):
  - `54ca216929008045d839baffd7ae342d9633a052d2e30753a4077eae3ae82881  share/cuip_v2x_emergency_yield/config/vehicle_hil_stop_only.yaml`
  - `24d34121f61aabbd40d296e95073466dc497e9d60eeb42ace29009f4e22be0fc  share/cuip_v2x_emergency_yield/launch/vehicle_hil_stop_only.launch.py`
  - `ea29bc60c7b49f6311895b5c98f2fbd5eaa024da11cd7cadad8d624b7fcb1a15  local/lib/python3.10/dist-packages/cuip_v2x_emergency_yield/deployment.py`
- **Not covered by these hashes:**
  - `cuip_v2x_emergency_yield/vehicle_hil_approval.py`, the approval itself. It is data only, seven literal
    fields (`VEHICLE_HIL_APPROVED`, `APPROVED_DOMAIN_ID`, `APPROVED_STAGE`, `APPROVED_UNTIL`,
    `APPROVED_HOSTNAME`, `APPROVED_MACHINE_ID_SHA256`, `APPROVED_CYCLONEDDS_SHA256`), and is hashed and signed
    separately in the approval step (`A2_DEPLOYMENT_PLAN.md` §1a). As shipped here it is not approved, every
    value `None` (sha256 `c887ae49e885dd239d8e8c4298a1314ae5641051c73ea30f97ea76848fc777d4`).
  - `tools/vehicle_hil_approval_values.py`, the read-only helper that prints the values for the approval file.
    It is not a start gate: it computes the hashes with `deployment.py`'s own functions, and a wrong value in
    the approval file only makes the start check refuse.
- **Summary:** a new, separate profile; no existing profile is changed (test `test_existing_profiles_are_unchanged`).
  - **Authority:** `set_stop` only. No velocity limit, route, lateral motion or pull-over.
  - **Inputs:** only `/v2x_hil/*` with the reserved synthetic station `0xF0000001`.
  - **Arming:** explicit operator arming, window 300 s.
  - **H2 speed lock:** 0.5 m/s. It blocks new stops and releases, never a protective stop.
  - **Supervisor:** a separate supervisor with its own watchdog source (Y1, Y2), and context alarms (Y6).
  - **HIL integration mode:** an armed reserved-station encounter may start a stop without AUTONOMOUS. A release
    still needs AUTONOMOUS, so in H2 every stop is cleared by the operator.
  - **Status:** compact status only (detail off).
  - **DBW interlock:** arming refused unless the three Raptor reports show the DBW verified disabled (0.5 s max
    age). While armed, a DBW that is not disabled blocks new stops and every release, including the operator's
    R1. Protective stops are never blocked, and nothing is disarmed or removed automatically.
  - **Launch:** refuses without `authorize_hil:=vehicle_hil_stop_only` and outside its invariants.
  - **Where it may run** (`deployment.py`, values from `vehicle_hil_approval.py`; the launch, the coordinator,
    the supervisor and the station all check it, the node and supervisor against the domain actually joined):
    - not approved: only an isolated localhost bench domain in [128, 232], as `hil_stop_only`;
    - approved: every approved-mode rule must pass (decided 2026-12-19, below); each failure has its own
      message (`H2_TEST_CARD.md` §4a), and several are reported together;
    - approved with any value `None`: every start refused;
    - module missing or unloadable, a field missing, or a value of the wrong type: not approved (fails closed),
      and the refusal says why.
  - **Approved-mode rules** (`deployment.vehicle_hil_approved_refusal`):
    - **Stage:** `APPROVED_STAGE == 'H2'`. A future H2b or H3 profile must require its own stage value.
    - **Expiry and clock:** refused if today (UTC) is after `APPROVED_UNTIL`. "Clock not trustworthy" if the UTC
      date is before 2026-12-19 or more than 365 days after `APPROVED_UNTIL`, or cannot be read.
    - **Host:** `hostname` must equal `APPROVED_HOSTNAME` ("this approval is for XM1, running on …"), and the
      sha256 of `/etc/machine-id` with all whitespace removed must equal `APPROVED_MACHINE_ID_SHA256`.
    - **`ROS_LOCALHOST_ONLY`:** refused if `1` ("domain 5 spans XM1 and the control computer; localhost-only
      would hide the Raptor reports"). Unset or 0 passes.
    - **`RMW_IMPLEMENTATION`:** exactly `rmw_cyclonedds_cpp`; unset is refused (Fast DDS by default, which
      silently ignores `CYCLONEDDS_URI`). `FASTRTPS_DEFAULT_PROFILES_FILE` set: a warning only.
    - **`CYCLONEDDS_URI`:** present and inline XML (refused if empty, a file path or a URI). The sha256 of its
      normalized text must equal `APPROVED_CYCLONEDDS_SHA256`. On a mismatch the message names the found
      NetworkInterface, FragmentSize and socket buffers, and, when the approved hash is the XM1 reference's,
      the expected ones too.
    - **Domain:** `ROS_DOMAIN_ID`, and the domain actually joined, equal `APPROVED_DOMAIN_ID`.
  - **Normalization of `CYCLONEDDS_URI`** (exact, so it can be reproduced on XM1): (1) every run of whitespace
    (space, tab, line break) becomes one space, and leading and trailing whitespace is removed; (2) then every
    `> <` becomes `><`. Nothing else changes. sha256 over the UTF-8 bytes. Shell equivalent:
    `printf '%s' "$CYCLONEDDS_URI" | tr -s '[:space:]' ' ' | sed -e 's/^ //' -e 's/ $//' -e 's/> </></g' | sha256sum`.
    XM1's reported XML (2026-12-19) gives `3a43ae337e37fd121e7bc44dd208ee3500cb4da2022aea3137b7d0c78ce0d665`.
- **Questions (all decided):**
  - **DECIDED 2026-12-21 (vehicle team):**
    - **Values approved:** arming window 300 s; H2 lock 0.5 m/s; DBW report max age 0.5 s (about 40× the
      measured 0.010 s report period, item 2); Y2 heartbeat 0.1 s period / 0.2 s window.
    - **Raptor report namespace `/raptor_dbw_interface` confirmed.**
    - **Approval commit** (`A2_DEPLOYMENT_PLAN.md` §1a): author Gazi; reviewer **TO BE NAMED** (a second person,
      strongly recommended).
  - **DECIDED 2026-12-19 (vehicle team): isolation policy in approved mode.** Implemented as the approved-mode
    rules above, on the XM1 facts: the Raptor interface and CAN nodes run on a separate control computer, so
    domain 5 spans XM1 and that computer; XM1 uses `ROS_DOMAIN_ID=5`, `ROS_LOCALHOST_ONLY=0`,
    `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and an inline-XML `CYCLONEDDS_URI`.
    - `ROS_LOCALHOST_ONLY`: decided, must not be 1.
    - `CYCLONEDDS_URI`: decided, inline XML pinned by the hash of its normalized text.
    - RMW: decided, exactly `rmw_cyclonedds_cpp`; `FASTRTPS_DEFAULT_PROFILES_FILE`: decided, warning only.
    - Host binding: decided, hostname and machine-id hash. Expiry: decided, `APPROVED_UNTIL` plus the clock
      plausibility check. Stage: decided, `H2` for this profile.
  - **DECIDED 2026-12-20 (confirmed by the owner):**
    - **Clock floor 2026-12-19**, the date of this reviewed code. The approval commit's own date is not
      available at run time; the floor is a lower bound for it. The 365-day window after `APPROVED_UNTIL` is
      the vehicle team's rule of 2026-12-19 ("more than a year after").
    - **CycloneDDS mismatch hint:** "expected vs found" values are shown only when the approved hash equals the
      hash of the XML the vehicle team reported (2026-12-19). The approval stores only a hash, so for any other
      approved configuration the message lists the found values only.
    - **Bench rehearsal (card P10) runs on X, not Y.** An installation of the approval commit Y is approved for
      XM1 only and refuses the isolated bench domains by design (`A2_DEPLOYMENT_PLAN.md` §1a).
  - Any further rule is new code in `deployment.py`. It changes a signed hash and needs a new signature of this
    item; it cannot go into the two-file approval commit.

Reviewed and signed (vehicle team): ______________________  Date: ____________

## 2. `PARTICIPANTS_DOMAIN5.md`

- **Path:** `PARTICIPANTS_DOMAIN5.md`, last changed in the review-baseline commit (XM1 Raptor measurements).
- **Summary:** exactly **3 new DDS participants** in domain 5: coordinator, supervisor, and HIL test station.
  - Every topic, QoS, rate and bandwidth is listed. Measured payload (bench): about 20 KB/s idle-armed and about
    84 KB/s during an encounter.
  - **Raptor reports, measured on XM1 (2026-12-21):** brake, accelerator_pedal and steering reports at 100 Hz
    (period 0.008–0.012 s); `brake_report` 40 B, 4.01 KB/s. Received load about 25 KB/s for our 2 readers.
  - **Topology:** XM1 and the control computer (Raptor interface, CAN nodes) are connected by a **direct
    Ethernet link on `enp3s0f3`, with no other devices**.
  - Separately, ACCEPTED 2026-12-21: the vehicle team's own read-only recorder (ros2 bag), session-only, not part of the yield package, for pass
    criterion 6 (card §6a). "Exactly 3" stays the rule for the yield package's participants.
  - The station's injector publisher exists only during a test. Its service clients exist only for an operator
    command.
  - The coordinator and the station *subscribe* (best effort, depth 1) to the three Raptor reports. Nothing is
    published to any Raptor or vehicle topic.
  - The observer GUI is not a participant.
- **Questions — DECIDED 2026-12-21 (vehicle team):**
  - Raptor report rates: **measured** (above; docs/XM1_DBW_FINDINGS.md §7.1).
  - Domain-5 traffic leaves XM1 **only on `enp3s0f3`, a direct Ethernet link to the control computer**:
    accepted.
  - **Two extra readers** (coordinator and station) on the three Raptor report topics: **approved**.

Reviewed and signed (vehicle team): ______________________  Date: ____________

## 3. `GATE_MANUAL_MODE.md`

- **Path:** `GATE_MANUAL_MODE.md`, last changed in 35af4ab.
- **Summary:** a bench measurement of the real `vehicle_cmd_gate` outside AUTONOMOUS.
  - `set_stop` is accepted and our source is listed. At standstill the **gate** outputs 0 m/s / −1.5 m/s², but
    **only the 0 m/s target reaches the DBW** (D1): the deceleration is the ECU's own speed-controller profile,
    not −1.5 m/s².
  - With control disabled, the command tracks the actual state.
  - Engaging AUTONOMOUS with our stop held holds the vehicle from the first cycle.
  - XM1 answers (2026-12-19): Q1, Q2 and Q4 are answered. Q1: no physical effect while the DBW is disabled.
    Q4: no engage during H2. Q3 is answered only partly and is measured in H2b.
- **Deferred to H2b, not needed for H2** (vehicle team, 2026-12-21):
  - Q3: does the DBW hold at standstill through a MANUAL→AUTONOMOUS transition?
  - The transition filter (not exercised on the bench).

Reviewed and signed (vehicle team): ______________________  Date: ____________

## 4. `H2_TEST_CARD.md`, revision 2026-12-21 (exactly)

- **Path:** `H2_TEST_CARD.md`, **revision 2026-12-21** as in the review-baseline commit. Any later revision
  needs a new signature.
- **Summary:** H2 is a **software-integration test on the real gate, not a braking test**. The vehicle is in
  park, chocked, with the safety driver in the seat, **the DBW not enabled**, and Autoware never engaged.
  - **Preconditions:** P1–P14 (P14: the approved-mode start check passes on XM1).
  - **Pre-session briefing (§2b):** operator and safety driver are two different people; no E, hand on B; the
    DBW state read aloud before and after each scenario; the abort word "STOP"; A9/A11/A12; R3; two signatures
    and the time.
  - **Scenarios on the vehicle: S1, S2, S3, S5.** S5 kills only our own coordinator (the supervisor must place
    its stop ≤ 1 s). **Bench only: S4 (H2-5), S6 (H2-1, H2-6), S6b (H2-8)** and the Y1 stop-fault path (H2-7).
  - **Abort rules A1–A12:** A11 covers a DBW that is enabled, faulted or unknown; A12 any start refusal.
  - **Recovery:** R0–R3. R3 covers a DBW state that stays unknown. Never clear a stop with a direct-to-gate tool.
  - **Pass criteria:** 1–8. Criterion 6 is evidenced by a session rosbag on XM1, checked by
    `tools/h2_session_bag_check.py` (§6a: no `enabled: true`, no report gap > 0.5 s, no DBW fault).
  - **Bench rehearsal:** `h2_bench`, 16 checks (H2-0…H2-14). H2-0…H2-13 passed with the plant in AUTONOMOUS and
    in STOP; H2-14 (S5 as on the vehicle) passed in both (ARCH_C.md §7).
- **Questions — DECIDED 2026-12-21 (vehicle team):**
  - S5 is executed on the vehicle by killing only our own coordinator process; S4 and S6b are bench-only,
    because they would need Autoware's localization, trajectory or route interrupted on the vehicle.
  - Evidence for pass criterion 6: the session rosbag and the evaluation script (card §6a). CAN frames are
    optional.
  - The briefing record: card §2b.

Reviewed and signed (vehicle team): ______________________  Date: ____________

## 5. `XM1_DBW_FINDINGS.md`

- **Path:** `docs/XM1_DBW_FINDINGS.md`, **in this repository since 2026-12-21**, so the signed commit covers it
  (sha256 `5f77ae40f82953e98ec231574e93d635fb76a6848c72a04a6fc366252cd0d951`). It is the 2026-12-19 document plus §7, "2026-12-21 measurements" (the Raptor
  rates, the direct-Ethernet topology, N1/N2/N4), and the New Eagle status. The original 2026-12-19 file stays
  as evidence at `validation/arch_c_20261218/XM1_DBW_FINDINGS.md`, sha256
  `c5d73ce5be2c293e867a403bb06a5274ba22589a8900da2324e0d3febd381dc2`. IDs renamed 2026-12-19: D4 → D12, D5 → D13.
- **Summary:** the vehicle team's own read-only XM1 inspection.
  - The Raptor interface always forwards `control_cmd`; `raptor_dbw_can` writes to CAN only while the DBW is
    enabled. So "no physical effect" holds if and only if the DBW is disabled.
  - Mode values on XM1; the transition manager does not block engage.
  - D1, D3 confirmed; D12, D13 new; N3 resolved.
  - The H2 changes it required are implemented in items 1, 2 and 4.
  - 2026-12-21: Raptor reports at 100 Hz; direct Ethernet link on `enp3s0f3`; N1, N2, N4 closed (§7).
- **New Eagle questions: not needed for H2.** (a), the meaning of `SpeedModeDecelLim = 0` and
  `SpeedModeNegJerkLim = 0`, is needed **before H2b**; (b), whether the ECU has a command timeout independent of
  the rolling counter, is needed **before H3**.

Confirmed as the vehicle team's findings: ______________________  Date: ____________

## 6. D1 / D3 / D12 / D13 disposition for H2

- **Path:** this section (no separate file). ARCH_C.md §5 holds the full findings.
- **Summary:** the request is that the vehicle team accept these four unresolved Raptor items **for H2 only**,
  on the grounds that the DBW stays disabled for the whole session. That condition is checked before arming,
  monitored throughout, and enforced by the interlock, with A11 and R3 as backstops.

  | Item | Finding | Why it does not affect H2 with the DBW disabled | Still blocks |
  |---|---|---|---|
  | D1 | Only `speed_cmd` reaches the DBW; the decel and negative-jerk limits are sent as 0 | Nothing reaches CAN while the DBW is disabled (Q1) | H2b: the real profile must be measured; −1.5 m/s² is unvalidated |
  | D3 | The last command is republished with an advancing rolling counter; no staleness check on the ROS side | Same | H3 beyond creep speed (with D12) |
  | D12 | `/vehicle/engage` has no publisher; Autoware engage never reaches the DBW | H2 never engages; only E enables the DBW, and nobody presses E (§2a) | H3 beyond creep speed (with D3); the H2b card must put B before R1 |
  | D13 | `control_mode` can report AUTONOMOUS before the DBW is enabled | H2 never uses `control_mode`; it uses the three report `enabled` flags | H2b/H3: the DBW state must be monitored from the report `enabled` flags |

- **Disposition: ACCEPTED for H2 under the stated condition** (the DBW stays disabled for the whole session;
  vehicle team, 2026-12-21).
- **The B button** is held by the safety driver named in the briefing table (card §2b).

Disposition: ☒ accepted for H2 under the condition above (vehicle team, 2026-12-21)   ☐ not accepted
Signed (vehicle team): ______________________  Date: ____________

---

## 7. Remaining N-items (close or disposition before H2)

| Item | What | Status | Needed to close |
|---|---|---|---|
| N1 | XM1's local longitudinal-controller (PID) modification | **CLOSED** 2026-12-21 | `pid.param.yaml` has only a comment on `max_acc_cmd_diff` (value unchanged, 50.0) and an end-of-file newline on `min_pitch_rad` (value unchanged). No source change to the PID controller in `autoware_universe` |
| N2 | XM1's 3 local `autoware_launch` modifications | **CLOSED** 2026-12-21 | `pid.param.yaml` (as N1); `autoware.rviz` (display only); `behavior_velocity_planner_common.param.yaml` **`max_jerk` −1.0 → −0.5** (functional: softer planner-module stops). Nothing touches `vehicle_cmd_gate`, the transition manager or the Raptor launch. Not relevant to H2 (our stop goes via `set_stop`); recorded for the H3 margins (ARCH_C.md §8.3), e.g. the stop at a stop line |
| N4 | Raptor DBW: field consumed, and the local diff | **CLOSED** 2026-12-21 | `raptor_dbw_interface` `vehicle_interface_params.yaml` differs only by the end-of-file newline (`publish_tf: true` unchanged, the line byte-identical); `raptor-dbw-ros2` differs only in `__pycache__` `.pyc` files; the C++ sources equal HEAD. D1, D3 confirmed earlier from the source |
| N5 / A2 | XM1 runs yield 638e278; this branch is reviewed by nobody and merged nowhere | FAIL for H2 | Items 1–6 signed, then `A2_DEPLOYMENT_PLAN.md` executed by the vehicle team: review, the separately signed approval commit (§1a), merge, installation on XM1 with the three post-install checks, and a verified rollback path to 638e278 |
| N3 | Map projector on XM1 | **RESOLVED** 2026-12-19 | — |

The only other local change on XM1 (2026-12-21): `autoware_universe` perception
`object_position_filter.param.yaml` (perception only; not relevant). Source of N1, N2, N4:
docs/XM1_DBW_FINDINGS.md §7.3 (vehicle team, read-only).

Also open (no change requested for H2): F6 (per-message publisher identity; publisher identity validation is
**not** resolved) and F7 (ARCH_C.md §5).

## 8. What H2 proves and what it does not

**H2 proves (if it passes):**

- The project's software integrates with XM1's real `vehicle_cmd_gate` in domain 5. The stop request is accepted
  within 1 s, our source is listed, and ownership is confirmed within 1 s.
- Only our own sources are placed and removed, and R1/R2/R3 leave the gate clean.
- Explicit arming, Y1, Y2, Y6, the H2 lock and the DBW interlock behave as on the bench, with real Autoware
  inputs and real Raptor reports (accept path).
- Exactly 3 participants and the documented topics and bandwidth on the vehicle's DDS.

**H2 does not prove:**

- **Any physical braking effect.** The DBW is disabled, so nothing reaches CAN. Stopping distance, deceleration
  and jerk are H2b; −1.5 m/s² is unvalidated (D1).
- The interlock's refuse and block paths on the vehicle. The DBW is never enabled in H2, so those paths are bench
  evidence only (H2-9…H2-13).
- The automatic release path (H3), or any moving encounter.
- Behaviour after a gate or Autoware crash while the DBW is enabled (D3 + D12: hard H3 blocker).
- Real V2X input (synthetic station only), publisher identity (F6), or timing under the vehicle's full CPU
  load.
- H2 shows the Raptor reports are received over the two-host DDS link (XM1 ↔ control computer). It does not
  prove the stop path's timing or failure behaviour under multi-host DDS.
- **A safety acceptance.** A test that reproduces a hazard is recorded as a finding, never as a pass.
