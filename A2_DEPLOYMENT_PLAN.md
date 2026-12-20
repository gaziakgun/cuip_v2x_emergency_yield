# A2 deployment plan: review, merge and install `feature/arch-c-native` on XM1 (checklist; NOT performed)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved. This is a plan only. Nothing in it has been
done: no push, no pull request, no merge, no XM1 access.** It closes N5/A2 of `H2_REVIEW_PACKAGE.md` §7. The
vehicle team performs every XM1 step with its normal access; this project does not touch XM1 or domain 5.

## 0. Starting point (facts as of 2026-12-19)

- **Yield repository:** `github.com/gaziakgun/cuip_v2x_emergency_yield`, private. The history is linear:

  ```
  main 0e1ddf0
   └ feature/vehicle-deployment-hardening 05ccd09   (draft PR #4)
      └ feature/shadow-hypothetical-evaluation 638e278   (draft PR #5)   ← XM1 runs this today
         └ feature/hil-stop-acknowledgment 7bccd21   (draft PR #6; baseline frozen 2026-12-14)
            └ feature/arch-c-native   (local only; not pushed)
  ```

- **Panel repository:** `github.com/gaziakgun/fake_srm_ws`, private.
  - XM1 runs 2dbcc68 (`feature/vehicle-shadow-integration`, draft PR #1).
  - `feature/arch-c-native` (local only) = 0974c7a + 5 observer commits.
- **Panel commit to install on XM1: `3e4fd59fe40ab72f4d02d1918805c488d4b110db`** (3e4fd59, the HEAD of panel
  `feature/arch-c-native`). It satisfies both requirements:
  - **H2 observer:** 3e4fd59 is the commit that adds the observer's coordinator DBW block (verdict, blocking,
    last arm refusal) and the A11 banner. H2 needs 3e4fd59 or later.
  - **Shadow relay:** 572d9bf (the relay accepts yield ≥ 48912c7's latched `/v2x/emergency_yield/faults`) is an
    ancestor of 3e4fd59 (`git merge-base --is-ancestor 572d9bf 3e4fd59` succeeds). The relay code
    (`vehicle_test_tools/vehicle_shadow.py`), its test and `deployment/` are byte-identical between 572d9bf and
    3e4fd59, so the relay that was checked at 572d9bf is the relay installed.
  - 2dbcc68 (XM1 today) satisfies neither. 572d9bf alone satisfies only the relay; it has no Arch C observer.
- **XM1 paths** (from the shadow integration): Autoware workspace `/home/cav/autoware`; the repositories are in
  `/home/cav/autoware/src/external/{cuip_v2x_emergency_yield,fake_srm_ws}`.
- **Profiles:** only `vehicle_hil_stop_only` and `hil_stop_only` were added since 638e278 (config and launch).
  No existing profile changed. `config/vehicle_shadow.yaml` is byte-identical to 05ccd09, so the panel's pinned
  shadow-profile hash still matches.
- **Runtime gate:** the approval is its own data-only file, `cuip_v2x_emergency_yield/vehicle_hil_approval.py`
  (`VEHICLE_HIL_APPROVED = False`, `APPROVED_DOMAIN_ID = None` on this branch). Not approved,
  `vehicle_hil_stop_only` refuses to start anywhere except an isolated localhost bench domain. Installing this
  branch therefore does not by itself make H2 runnable in domain 5; that takes the approval commit (§1a).

## 1. Review (GitHub; by the owner and the vehicle team)

- [ ] Items 1–6 of `H2_REVIEW_PACKAGE.md` are signed against one commit of `feature/arch-c-native`; record that
      commit id here: ____________
- [ ] The owner pushes `feature/arch-c-native` (both repositories) and opens draft PRs:
  - yield `feature/arch-c-native` → base `feature/hil-stop-acknowledgment` (stacked on PR #6);
  - panel `feature/arch-c-native` → base `feature/vehicle-shadow-integration` (stacked on PR #1).
- [ ] The reviewers read the full stack, PR #4 → #5 → #6 → Arch C, not only the top PR. XM1 is at 638e278, so
      everything after it (48912c7 … HEAD) is new on the vehicle.
- [ ] CI or a reviewer's own machine runs the package tests (an isolated domain, `ROS_LOCALHOST_ONLY=1`;
      `test/test_ros_integration.py` needs `ROS_DOMAIN_ID=128`). **Never `colcon test` on XM1.**
      Expected: about 2416 passed, 1 skipped.
- [ ] The **approval commit** (§1a) is written, reviewed and signed on its own. It is not part of this branch,
      and the vehicle team decides who writes it.

## 1a. The approval commit and its signature (after items 1–6 are signed)

Two signed things, kept apart so that approving does not change a signed file:

| | Signed commit | Files and hashes | Signed in |
|---|---|---|---|
| **X**, the review | the commit that items 1–6 name | profile, launch file, `deployment.py` (sha256 in `H2_REVIEW_PACKAGE.md` item 1) | `H2_REVIEW_PACKAGE.md` |
| **Y**, the approval | a child of X | `vehicle_hil_approval.py` (sha256 recorded below) | the block below |

The approval commit Y:

- [ ] Changes exactly two files, and only these lines:
  - `cuip_v2x_emergency_yield/vehicle_hil_approval.py`: `VEHICLE_HIL_APPROVED = True` and
    `APPROVED_DOMAIN_ID = 5`;
  - `test/test_vehicle_hil_approval.py`: the value test asserts the same two values and
    `deployment.vehicle_hil_approval() == (True, 5, '')`.
- [ ] **The two-file rule:** `git diff --name-only X Y` must print exactly these two lines, and nothing else:

  ```
  cuip_v2x_emergency_yield/vehicle_hil_approval.py
  test/test_vehicle_hil_approval.py
  ```

  Anything else, including a change to any signed file, a new isolation rule or a different file layout, is
  **not** an approval commit: it needs a full review and new signatures of the affected items (item 1 for
  `deployment.py`, the profile or the launch file).
- [ ] The package tests pass at Y on a reviewer's machine (isolated domain; never on XM1). The structural test
      `test_approval_file_holds_exactly_the_allowed_literal_assignments` (unchanged by Y) confirms the approval
      file is still two literal assignments.
- [ ] Record the hash: `git show Y:cuip_v2x_emergency_yield/vehicle_hil_approval.py | sha256sum`.
      For reference, the not-approved file shipped at X has sha256 `46f959ccd3bc3f64728b3aba30dc129d511bece040dbf6e192c865dfac5b9b9c`.

**Approval signature (shipped empty; filled in by the vehicle team):**

```
Review commit X (items 1–6 signed):        ________________________________________
Approval commit Y:                         ________________________________________
git diff --name-only X Y = the two files:  ☐ yes
vehicle_hil_approval.py at Y: VEHICLE_HIL_APPROVED = True, APPROVED_DOMAIN_ID = 5   ☐ confirmed
sha256 of vehicle_hil_approval.py at Y:    ________________________________________________________________
Isolation-policy open question (H2_REVIEW_PACKAGE.md item 1): ☐ domain match only accepted for H2  ☐ other: ____
Approved by (vehicle team): ______________________   Date: ____________
Reviewed by (second person): _____________________   Date: ____________
```

## 2. Merge (after approval)

- [ ] Merge order: PR #4 → PR #5 → PR #6 → the Arch C PR → the approval commit, into `main`, fast-forward or
      merge commits as the owner prefers. Do not squash across PR boundaries: the review signatures name
      commit ids. The approval commit Y lands last and unchanged (by fast-forward; not rebased or cherry-picked), so that
      the yield tag points at Y itself.
- [ ] Tag the merged result, for example `h2-candidate-YYYYMMDD` (yield), and tag the panel the same way.
      The panel tag must point at 3e4fd59 itself, or, if the merge created new commits, at a commit that has
      3e4fd59 as an ancestor and no later change to `vehicle_test_tools` (check with
      `git merge-base --is-ancestor 3e4fd59 <tag>` and `git diff 3e4fd59 <tag> -- src/vehicle_test_tools`,
      which must be empty). Anything else needs its own review.
- [ ] Record the tag and commit ids here: yield ____________  panel ____________

## 3. Install on XM1 (vehicle team; normal access; the vehicle parked, Autoware may be down)

Pre-install:

- [ ] `cd /home/cav/autoware/src/external/cuip_v2x_emergency_yield && git rev-parse HEAD` → expect
      `638e2787fa2a279c6661618f8189bae4f30c600a`. `git status --porcelain` must be empty. Record both.
- [ ] Same for `fake_srm_ws` (expect 2dbcc68…).
- [ ] Back up the current install, for a rollback without rebuilding:
      `tar czf ~/backup_yield_638e278_$(date +%Y%m%d).tgz -C /home/cav/autoware/install cuip_v2x_emergency_yield`
      (and `vehicle_test_tools` for the panel).
- [ ] `raptor_dbw_msgs` is importable in the Autoware environment:
      `python3 -c "import raptor_dbw_msgs.msg"`. The DBW interlock fails closed without it.
- [ ] Record the Shapely `PYTHONPATH` used on XM1 for the yield node (not recorded anywhere yet).

Install:

- [ ] `git fetch origin && git checkout <yield tag>` (a detached tag is fine; no local edits).
- [ ] `git checkout <panel tag>` in `fake_srm_ws` (the tag recorded in §2, which is 3e4fd59 or satisfies the
      §2 check). The panel moves together with the yield package: yield ≥ 48912c7 adds the latched
      `/v2x/emergency_yield/faults` topic, which the 2dbcc68 shadow relay rejects, and H2 needs the 3e4fd59
      observer. Verify before building, in `fake_srm_ws`:
      `git merge-base --is-ancestor 572d9bf HEAD && git merge-base --is-ancestor 3e4fd59 HEAD && echo OK`
      must print `OK`.
- [ ] Build only these packages, with the vehicle team's usual flags, from `/home/cav/autoware`:
      `colcon build --packages-select cuip_v2x_emergency_yield vehicle_test_tools`. Do not rebuild anything else.

Post-install checks (no domain-5 participant is started by these):

The three checks below must all pass. If any fails: stop, start nothing, and roll back (§4). Compare every
hash with the **signed** copies (`H2_REVIEW_PACKAGE.md` item 1 and the §1a signature), not only with this plan.
With `--symlink-install` the installed files are links into the source tree; `sha256sum` follows them.

- [ ] **(1) The item-1 files** (signed at X; Y does not change them). From `/home/cav/autoware`:

      ```
      cd install/cuip_v2x_emergency_yield
      sha256sum -c - <<'H'
      54ca216929008045d839baffd7ae342d9633a052d2e30753a4077eae3ae82881  share/cuip_v2x_emergency_yield/config/vehicle_hil_stop_only.yaml
      24d34121f61aabbd40d296e95073466dc497e9d60eeb42ace29009f4e22be0fc  share/cuip_v2x_emergency_yield/launch/vehicle_hil_stop_only.launch.py
      a387bb52c37c1998542a2761c6729b212e9db800a958b45cdf65e0fdcc41b860  local/lib/python3.10/dist-packages/cuip_v2x_emergency_yield/deployment.py
      H
      ```

      All three lines must say `OK`. (The Python path assumes Humble's Python 3.10. If XM1's install puts the
      module elsewhere, find it with `find . -name deployment.py -path '*cuip_v2x_emergency_yield*'`; there
      must be exactly one, and its hash must match.)
- [ ] **(2) The approval file** (signed at Y). In the same directory:
      `sha256sum local/lib/python3.10/dist-packages/cuip_v2x_emergency_yield/vehicle_hil_approval.py` equals
      the hash in the §1a signature. Exactly one such file is installed.
- [ ] **(3) The source is the approval commit.** In `/home/cav/autoware/src/external/cuip_v2x_emergency_yield`:
      `git rev-parse HEAD` equals Y from the §1a signature (and `git rev-parse <yield tag>^{commit}` equals Y);
      `git status --porcelain` is empty.
- [ ] `config/vehicle_shadow.yaml` hash unchanged (the shadow procedure's pin).
- [ ] The installed `H2_TEST_CARD.md`, `PARTICIPANTS_DOMAIN5.md`, `GATE_MANUAL_MODE.md` and `ARCH_C.md` are the
      signed versions (`diff` against the tag).
- [ ] The existing shadow procedure still runs as before, as a regression check of the installed package, and
      only if the vehicle team wants it.
- [ ] Record the result and the time here: ____________

## 4. Rollback to 638e278 (any failure, or on request)

- [ ] Stop our processes (coordinator, supervisor, station) by PID only, if running. Before stopping, R1 (or R3)
      clears our stops per the card; never use a broad kill or a direct-to-gate tool.
- [ ] Fast path: restore the backup:
      `rm -rf install/cuip_v2x_emergency_yield && tar xzf ~/backup_yield_638e278_<date>.tgz -C /home/cav/autoware/install`.
      Same for `vehicle_test_tools`.
- [ ] Source path: `git checkout 638e2787fa2a279c6661618f8189bae4f30c600a` (yield) and `git checkout 2dbcc68`
      (panel). Then `rm -rf build/cuip_v2x_emergency_yield install/cuip_v2x_emergency_yield` (so no stale
      installed file of the newer revision survives) and
      `colcon build --packages-select cuip_v2x_emergency_yield vehicle_test_tools`.
- [ ] Verify: `git rev-parse HEAD` = 638e278…; the installed `vehicle_shadow.yaml` hash equals the panel's pin;
      the `vehicle_hil_stop_only` files are absent from the install share; **no `vehicle_hil_approval.py` is
      installed** (`find install/cuip_v2x_emergency_yield -name vehicle_hil_approval.py` prints nothing;
      638e278 has no such file, and an approval left behind must not survive); the shadow procedure starts as
      before.
- [ ] **Withdrawing only the approval** (keep the reviewed X installed, but not approved): `git checkout X`,
      the same clean rebuild as above, then check (1) of §3 passes and the installed `vehicle_hil_approval.py`
      has the not-approved sha256 `46f959ccd3bc3f64728b3aba30dc129d511bece040dbf6e192c865dfac5b9b9c`. The profile then refuses domain 5 again.
- [ ] Record the rollback and its reason here: ____________

## 5. Not part of A2

- Any Autoware, Raptor, CAN, DDS or network change (none is requested).
- Starting anything in domain 5. H2 itself starts only under a signed `H2_TEST_CARD.md` session.
