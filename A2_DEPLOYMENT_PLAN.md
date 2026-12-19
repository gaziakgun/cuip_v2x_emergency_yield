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
- **Runtime gate:** `deployment.VEHICLE_HIL_APPROVED` is `False`. With it `False`, `vehicle_hil_stop_only`
  refuses to start anywhere except an isolated localhost bench domain. Installing the package therefore does not
  by itself make H2 runnable in domain 5.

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
      Expected: about 2390 passed, 1 skipped.
- [ ] A **separate, reviewed commit** enables the vehicle path (`VEHICLE_HIL_APPROVED = True`, plus the reviewed
      domain-5 isolation rule). It is not part of this branch, and the vehicle team decides who writes it.
      Review it on its own.

## 2. Merge (after approval)

- [ ] Merge order: PR #4 → PR #5 → PR #6 → the Arch C PR → the approval commit, into `main`, fast-forward or
      merge commits as the owner prefers. Do not squash across PR boundaries: the review signatures name
      commit ids.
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

- [ ] Verify the SHA-256 hashes of the installed profile and launch file against `H2_REVIEW_PACKAGE.md`
      item 1 (the full hashes are listed there). From `/home/cav/autoware`:

      ```
      cd install/cuip_v2x_emergency_yield/share/cuip_v2x_emergency_yield
      sha256sum -c - <<'H'
      e82f38778891f74a7e13568f84f486b1aedba136e9294c05c231015360c7103b  config/vehicle_hil_stop_only.yaml
      24d34121f61aabbd40d296e95073466dc497e9d60eeb42ace29009f4e22be0fc  launch/vehicle_hil_stop_only.launch.py
      H
      ```

      Both lines must say `OK`. Compare the two hashes above with the signed copy of the package as well,
      not only with this plan. If either file fails: stop, do not start anything, and roll back (§4).
      (With `--symlink-install` the files are links into the source tree; `sha256sum` follows them, and the
      check then also confirms the checked-out source.)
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
      the `vehicle_hil_stop_only` files are absent from the install share; the shadow procedure starts as before.
- [ ] Record the rollback and its reason here: ____________

## 5. Not part of A2

- Any Autoware, Raptor, CAN, DDS or network change (none is requested).
- Starting anything in domain 5. H2 itself starts only under a signed `H2_TEST_CARD.md` session.
