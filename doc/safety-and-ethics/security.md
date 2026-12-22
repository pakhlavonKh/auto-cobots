# Security: threat model of the safety-relevant interfaces

Security belongs in the safety analysis because an attacker who can move the robot or switch off its protections creates a safety hazard. ISO 10218:2025 and the EU Machinery Regulation 2023/1230 both ask for protection of safety functions against corruption. IEC 62443 is the usual frame for industrial networks.

## 1. Assets and attack surface

| Asset | Why it matters |
|---|---|
| Velocity path (`/cmd_vel`, `cmd_vel_*`) | moves the robot |
| Safety layer inputs (`/scan`, `/safety/estop`, `/safety/risk`) | false data can stop the robot (availability) or, in principle, hide obstacles |
| Behaviour profile service | a less cautious profile lowers margins |
| E-stop latch and reset | releasing an e-stop restarts motion |
| Run and audit data | integrity of incident investigations; privacy ([privacy.md](privacy.md)) |

| Interface | Default exposure | Authentication |
|---|---|---|
| ROS 2 DDS graph | every host on the same `ROS_DOMAIN_ID` and network | **none** (SROS2 not enabled) |
| rosbridge WebSocket :9090 | 127.0.0.1 | none; protected by the **allowlist** |
| REST API :8000 | 127.0.0.1 | bearer token for every write except pressing the e-stop |
| Control Center UI | served by the API | token held in `sessionStorage` only |

## 2. STRIDE analysis

| Threat | Example | Mitigation in place | Test | Residual / recommendation |
|---|---|---|---|---|
| **Spoofing** | a browser script pretends to be the operator | token on every write; constant-time comparison (`hmac.compare_digest`); writes disabled without a configured token | `test_import_needs_token`, `test_writes_disabled_without_token` | single shared token: use per-user accounts on a real site |
| **Tampering**, motion | a web client publishes `/cmd_vel` through rosbridge | `topics_glob` allowlist excludes `/cmd_vel*`, `/clock` and `/ground_truth/*`; empty globs are forbidden (an empty glob means "allow all") | `test_forbidden_topics_blocked`, `test_globs_match_allowlist`, smoke: "/cmd_vel from a rosbridge client is blocked by the allowlist" | **DDS itself is open**: any process on the domain can publish `/cmd_vel` → SROS2 (signed and encrypted DDS, access-control policies) and an isolated network |
| **Tampering**, safety settings | a client switches to a less cautious profile or changes parameters | profile and reset need the token; rosbridge `params_glob` exposes only read-relevant parameters, and parameter-set services are not in `services_glob` | `test_services`, `test_params_are_narrow`, `test_profile` | a profile change is logged but not confirmed by a second person |
| **Tampering**, sensors | spoofed `/scan` or `/safety/risk` | the risk input can only restrict; a missing risk input is FAULT | `test_risk_never_speeds_up_envelope`, `test_risk_missing_is_fault_when_enabled` | a spoofed `/scan` showing free space would defeat the envelope → SROS2; hardware safety scanner on a real robot |
| **Repudiation** | "I did not release the e-stop" | every command, including failed ones, is written with time and client address | `test_estop_press_needs_no_token_release_does`, `test_no_ros` | the log lives in the same DB as the data: export it to append-only storage |
| **Information disclosure** | reading camera images or positions remotely | loopback binding; images are not exposed through rosbridge (not in the allowlist) | `test_address_not_in_yaml_and_default_local` | no TLS: use a reverse proxy with TLS if the UI is exposed beyond the host |
| **Denial of service** | flooding rosbridge or the API; pressing the e-stop repeatedly | e-stop press is deliberately unauthenticated (stopping must never be blocked); `max_message_size`; local binding | `test_estop_press_needs_no_token_release_does` | a malicious local user can stop the robot. This is accepted, because a stop is the safe state |
| **Elevation of privilege** | from the UI to arbitrary ROS calls | `services_glob` allows only `/safety/set_behavior_profile` and `/safety/reset` | `test_services` | |

## 3. Design decisions

- **Stopping is never authenticated; restarting always is.** A press of the e-stop can come from any UI, without a token, so that availability of the stop is maximal. Release and reset need the token and are audited. This mirrors the physical rule that anyone may hit an e-stop button but only an authorised person resets it.
- **The browser never publishes motion.** All commands go through the REST API; the UI only subscribes. rosbridge cannot block a client from publishing to an allowed topic, so the allowlist keeps the publishable set to `/safety/estop`.
- **Local first.** Binding to 127.0.0.1 is the default for both services. Binding to 0.0.0.0 prints a warning.

## 4. Recommendations for a real deployment

1. Enable **SROS2** (DDS security): authentication, encryption and a policy allowing only the safety layer to publish `/cmd_vel`.
2. Put the robot on an **isolated network segment** (IEC 62443 zone and conduit). The Control Center reaches it through one gateway.
3. Use **TLS and per-user accounts** for the API (reverse proxy + OIDC). Use short-lived tokens instead of a shared static token.
4. Ship the audit log to **append-only storage**. Sign or hash the run bags used in incident investigations.
5. Keep dependencies patched (rosbridge, FastAPI, npm packages). CI already builds them from pinned lockfiles.
6. Repeat this threat model whenever an interface is added.
