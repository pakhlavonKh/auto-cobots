# Contributing & Git Workflow Guidelines

To keep main release-ready and maintain clean traceability across milestones and tickets (AC-XX), all contributors must follow this branching and Pull Request workflow.

## 1. Branch Structure
- **main**: Protected production/milestone branch. Updated only via reviewed Pull Requests from dev.
- **dev**: Active integration branch for completed features across the current milestone.
- **Feature / Stage Branches**: Every ticket (AC-XX) or milestone stage must be developed in its own isolated branch created from dev:
  - Features: feat/ac-<ticket-number>-<short-slug> (e.g., feat/ac-30-2d-person-detector)
  - Bug fixes: fix/ac-<ticket-number>-<short-slug>
  - Documentation / Logs: docs/ac-<ticket-number>-<short-slug>

## 2. Development & Commit Rules
1. Pull the latest dev before starting a new ticket (git checkout dev && git pull origin dev && git checkout -b feat/ac-<id>-<description>).
2. Keep commits atomic and reference the tracking ID (e.g., feat(slam): add dynamic scan filter [AC-35]).
3. Ensure ./scripts/test.sh passes locally and LF line endings are preserved (.gitattributes).

## 3. Pull Request & Merge Policy
1. Push your feature branch to origin and open a Pull Request targeting **dev** (never directly to main unless performing a milestone release sync).
2. Link the corresponding GitHub Issue in the PR description using Closes #<issue-number>.
3. Request review from at least one teammate before merging into dev.
4. Once a milestone is verified on dev, open a release PR from dev to main.
