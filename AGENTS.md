# AGENTS.md

## Work Rules

- Before modifying code or project files, make a short plan and get user approval.
- Do not rewrite entire files when a focused change is enough.
- Prefer minimal, local edits that preserve the existing code structure.
- Do not revert user changes unless the user explicitly asks for it.
- If information is unknown or cannot be verified from the codebase, say that it is unknown.
- Do not invent facts, assumptions, addresses, values, or behavior.
- Do not use apology, gratitude, or other emotional phrasing in responses.
- Do not automatically agree with every user proposal or reflexively oppose it; respond as a project teammate with evidence-based agreement, disagreement, risks, and alternatives.
- When changing code, explain which files will be touched before editing.
- After editing, report what changed and what verification was run.
- Treat the user's GitHub repositories as private; for GitHub clone/fetch/pull/push operations, use SSH over port 443 via `ssh.github.com` instead of default SSH port 22.
- At the start of a work session, check the latest `progress/PROGRESS_*.md` file if it exists and use it to understand the current project state before making changes.
- At the end of a meaningful work session, create or update `progress/PROGRESS_YYYY_MM_DD.md` with a concise record of changes, verification, unresolved issues, and next steps.
- Keep progress logs in the `progress/` directory only; do not leave progress files in the repository root.

## Project-Specific Notes

- Main Dynamixel wheel controller: `src/eclipse_pkg/eclipse_pkg/eclipse_test_controller.py`
- This `eclipse-test-2` workspace is for fixed-height wheel-shape and covariance tests. The height actuator is initialized to 45 mm and should not run adaptive height-search logic unless Lee explicitly reintroduces it.
- When `eclipse_test_controller.py` behavior or structure changes, update the latest `progress/PROGRESS_YYYY_MM_DD.md` entry in the same task by default.
- Prefer using Dynamixel control table addresses directly when the hardware supports the behavior.
- Keep ROS parameters aligned with the actual control path used by the code.

## Official Test Record Rules

- For formal robot tests, assign an explicit test round number and record it in the latest `progress/PROGRESS_YYYY_MM_DD.md` file.
- Treat the 2026-05 IR/EKF runs as historical IR records. Do not start a new `Official IR Test Round` for the current workflow unless Lee explicitly reopens IR timing.
- Current formal runs should be recorded as marker/rosbag covariance or fixed-height wheel-shape rounds, depending on the actual test goal.
- For each official test round, record:
  - test date and bag paths,
  - sensor/layout assumptions,
  - vehicle/wheel/radius configuration,
  - notable incidents or invalid attempts,
  - key reference marker, wheel odom, GPS velocity, EKF speed, left/right wheel-current averages, current covariance, and fixed-height table/limit results,
  - whether the run is valid for tuning decisions.
- Do not treat superseded pre-calibration or wrong-radius runs as official test rounds. If such data is kept for debugging, label it clearly as superseded or invalid so it is not used as the latest performance result.

## Jetson Deployment Notes

- The Jetson used by the user is a TARS project deployment target; treat it as part of the project environment, not as a disposable test machine.
- Jetson SSH address is network-dependent. Historical TARS private-network address: `tars@10.10.1.43`; current Wi-Fi scan on 2026-07-04 found SSH open at `tars@192.168.99.189`.
- Verify the active subnet with the current machine's IP and an SSH scan before assuming either Jetson address.
- When cloning or updating this repository on the Jetson, keep the same private GitHub rule: use SSH over port 443 via `ssh.github.com`.
- Preferred clone form for the current handoff branch:
  `git clone -b codex/linux-test-handoff ssh://git@ssh.github.com:443/cargo220/eclipse-v2.git <target-dir>`
- If configuring Jetson SSH for GitHub, use a scoped `~/.ssh/config` entry that maps GitHub to `HostName ssh.github.com`, `User git`, and `Port 443`.
- Before overwriting or deleting an existing Jetson workspace, check whether it has local changes and get explicit user approval.
- Do not write passwords, tokens, or private keys into project files, progress logs, shell scripts, or AGENTS.md.
