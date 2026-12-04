# DogPilot — personal development branch

> **Please don't install this on your vehicle.**
>
> This branch is active, in-progress development for one specific car and its owner's own
> testing. It is not a release, has not been validated for anyone else's vehicle, and may change
> or break at any time without notice. If you're looking for BluePilot, please use the official
> project at [BluePilotDev/bluepilot](https://github.com/BluePilotDev/bluepilot) — that's where
> releases, support and community testing live.

## What this is

The `dogpilot-71` branch is BluePilot 7.1.0 plus a small number of experimental changes being
tried on the owner's car. Every change is a separate, clearly described commit on top of the
upstream base, so it can be reviewed or reverted on its own.

## Changes on top of BluePilot

| Change | Why | Status |
| --- | --- | --- |
| Driver-monitoring phone threshold 0.5 → 0.9 (`openpilot/selfdrive/monitoring/policy.py`) | Reduces false phone-distraction alerts for the owner. Face, gaze and eye monitoring are unchanged. | Temporary — will be reverted |
| Camera offset in the stock model runner (`openpilot/selfdrive/modeld/dogpilot_offset.py`, param `CameraOffset`, default 0) | sunnypilot's lateral camera offset, applied in the model frame so it is the same at every distance. Corrects a lateral bias without changing the driving model. | Experiment, starts at 0 |
| Curve centering in the stock model runner (`dogpilot_offset.py` `DPCurveCentering`, param `DogPilotCurveCentering`, strength 0–2, default 0 = off) | In curves the model plans a line toward the inside, roughly in proportion to lateral acceleration. Shifts the model's view toward the outside by 0.2 m per m/s² above 0.25 m/s² (at strength 1), capped at 0.35 m and 0.2 m/s, so the model's own plan sits closer to the lane centre. Fades out only in extreme curves (3.0–3.8 m/s²; it used to start at 1.8, but removing the shift at the entry of 2.4–2.8 m/s² highway curves made the car cut 0.5–0.95 m, and the tight-curve boost now covers steering shortfall); the fade is held while the curve stays above 1.5 m/s² so it can't flicker. The shift is held unchanged during lane changes (the model reacts to it moving). Off below ~20 mph and when not engaged. | Experiment, starts off |
| Curve-centering wide-lane cap (`dogpilot_offset.py`, param `DogPilotCurveWideCap`, default off) | In long moderate curves the shift sits at its 0.35 m cap. With this on, the cap follows the lane width the model sees (line centre to line centre, ~3.3–3.4 m on interstates): (width − 2.0 m car) / 2 − 0.20 m margin, between 0.20 and 0.50 m — 0.50 m at 3.4 m, 0.35 m (as today) at 3.1 m, 0.30 m at 3.0 m. It bounds the view shift; the car moves only part of it. | Experiment, starts off |
| Mid-speed factor (`opendbc_repo/opendbc/bluepilot_lateral/core/lateral_angle_ext.py` `_DP_MID_*`, param `DogPilotMidSpeedFactor`, 0 = off) | BluePilot blends one Low Speed Adjustment Factor from 30 to 60 mph, so calming 20–40 mph city steering also trims 45–60 mph curves. When set, the blend above 35 mph uses this factor instead (handing over from 25 to 35 mph); below 25 mph and from 60 mph nothing changes; lane changes cap it at 1.0. | Experiment, starts off |
| Tight-curve boost in angle mode (`opendbc_repo/opendbc/bluepilot_lateral/core/lateral_angle_ext.py` `_DP_BOOST_*`, param `DogPilotCurveBoost`, 1.0–1.5, default 1.0 = off) | Above ~2 m/s² the car delivers only 0.65–0.85 of the path angle it is sent. Scales the path angle up only for large requests: ×1 below 1.8 m/s², rising to the param's value at 2.5 m/s², faded in from 40 to 50 mph. The level rises in 0.5 s, holds through dips while the request stays above 0.8 m/s², and falls quickly after the curve: following the request frame by frame made it switch on and off every ~3 s in a long tight curve. Applied after the deviation clip, so the shadow curvature ford.h checks is unchanged; the path-angle range and rate limits still apply. Its value is also logged in modeld's `dogpilot_settings` line (`curve_boost`), so drive logs can split A/B passes by it. | Experiment, starts off |
| Camera offset by speed (`dogpilot_offset.py` `dp_offset_for_speed`, params `DogPilotOffsetBySpeed` off, `DogPilotCameraOffsetLow` −0.05 m) | With no offset the car sits left more on the highway (−0.16 to −0.22 m at 60–90 mph) than in town (−0.08 to −0.11 m), and a static offset moves it the full amount at every speed, so one value can't centre both; −0.15 also pushed 30–40 mph right curves 0.15 m further inside. With this on, `CameraOffset` applies from 65 mph and the town value up to 50 mph, blended between; the offset moves at most ~5 cm/s with speed. The comma screen draws lane lines with `CameraOffset` only (cosmetic). | Experiment, starts off |
| Curve look-ahead in angle mode (`opendbc_repo/opendbc/bluepilot_lateral/core/lateral_angle_ext.py` `_DP_LOOKAHEAD_MAX_S`, param `DogPilotLookAhead`, 0–0.30 s, default 0 = off) | On curve entry the predicted-curvature half of the angle command reads the model's yaw-rate plan only ~0.2 s ahead from 55 mph, and logged highway entries show the car turning in 0.15 s after the road in left curves. When set, the extra look-ahead is at least this value at every speed (stock's taper in tight curves and the exit blend still apply). Open-loop replay at 0.25 s over 38 drives: the command rises 0.05–0.12 s earlier at 20–90 mph, no overshoot change, straight-road command noise +1–10%. | Experiment, starts off |
| Camera offset faded in curves (`dogpilot_offset.py` `DPOffsetCurveFade`, param `DogPilotOffsetCurveFade`, 0–1, default 0 = off) | The static camera offset centres the car on straights, but in curves a rightward offset points inward in right curves (more cutting) and outward in left curves, where it stacks with curve centering's outward shift (0.44 m vs 0.04 m in right curves at −0.20). When set, the static offset is scaled by (1 − F × level); level follows the lane curvature curve centering reads (0 below 0.4 m/s², 1 above 0.9), rises at most 1/s, and falls at 0.25/s only after 1.5 s of straight road, so it holds through S-bends; held in lane changes and without lane lines. Lets the town offset centre straights without moving curves. Mac video replay (town −0.12, F 0.6): town curves and S-bends within 0.01 m/s² of today, highway left curves 0.05 m/s² more inward, right curves 0.05 more outward. | Experiment, starts off |
| Exit gain hold in angle mode (`opendbc_repo/opendbc/bluepilot_lateral/core/lateral_angle_ext.py` `_DP_EXIT_*`, param `DogPilotExitGainHold`, 0–5 s, default 0 = off) | The path-angle gain steps from the low- to the high-curvature value as the request crosses 0.0007–0.001 1/m, so every curve exit's tail gets the low gain: logged 20–60 mph exits, the car delivers 0.66–0.78 of the request there (1.11 in the curve), straightens early and drifts outside. When set, after a real curve (request > 0.6 m/s² for 1 s) the gain blend uses a peak-held |κ| that comes down by 0.001 1/m over this many seconds; full below 55 mph, none from 65 mph; never in a lane change. Acts after the deviation clip. Open-loop on 16 drives at 3 s: exit-tail command ×1.30 at 20–45 mph, ×1.24 at 45–60, highway unchanged; 0 ford.h range/rate violations. | Experiment, starts off |
| Full path-angle range for left turns (`opendbc_repo/opendbc/bluepilot_lateral/core/lateral_angle_ext.py` `FORD_HOST_PATH_ANGLE_*`) | The library clamps the path angle to ±0.5 rad; the signal `LatCtlPath_An_Actl` goes from −0.5 to +0.5235 on the wire, and the car controller sends −path_angle. Left turns get the signal's full +0.5235 again (right turns stay at −0.5), and the saturation band that slows unwinding near the limit uses the same mirrored limits. Panda's ford.h accepts the full range in angle mode; no safety limit changes. | Fix (as `7be357a9d` on the 7.0 branch) |
| Lane changes use stock low-speed gain (`opendbc_repo/opendbc/bluepilot_lateral/core/lateral_angle_ext.py` `_DP_LC_*`) | With Low Speed Adjustment Factor 1.5, a 30 mph lane change got ~1.9x the model's request, overshot and swung back. During a lane change the factor is treated as at most 1.0 (easing in over 0.5 s, out over 1.5 s). Curves and highway lane changes are unchanged. | Fix |
| Thermal reads off the deviceState path (`openpilot/system/hardware/hardwared.py` `DPThermalCache`) | A sysfs thermal-zone read occasionally blocks 6-8 s; inside hardware_thread that stopped deviceState and selfdrived raised `commIssue` ("TAKE CONTROL IMMEDIATELY"). Zones are now read on their own thread and deviceState uses the latest values; slow zones are logged by name. If no full read completes for 30 s (a read that never returns; road stalls were 5–20 s), the temperatures count as unknown: thermal status is at least overheated (no engaging, soft disable) and the fan runs at 100% until reads come back. | Fix |
| deviceState keep-alive (`openpilot/system/hardware/hardwared.py` `DPDeviceStateKeepAlive`) | The sysfs stalls hit every hardware read at once (power draw too, not just thermals), so hardware_thread can still block 5-20 s. If no real deviceState has gone out for 0.75 s, the last one is republished at 2 Hz for at most 30 s per stall; a really dead hardwared still alerts. Each stall is logged with its length. | Fix |
| CPU limit restored on going onroad (`openpilot/common/hardware/comma/hardware.py` `set_power_save`) | AGNOS's boot services race: comma.sh caps the CPU clusters at 1.69 GHz, init.qcom.sh sets 2.65 GHz, last one wins. On a 1.69 GHz boot CPU 4 (card, selfdrived, controlsd) saturates and engagement is refused (commIssue, selfdrivedLagging). Writes 2.65 GHz (init.qcom.sh's value) once on going onroad; thermal throttling still applies below it. Seen on AGNOS 18.5; not yet checked on 19.9. | Fix |
| hardwared stall diagnostics (`openpilot/system/hardware/hardwared.py`) | Dumps thread stacks to `/data/log/dogpilot_hardwared_stall.txt` on a > 3 s main-loop stall and logs slow network/modem queries. Found the blocking sysfs reads behind `commIssue`; kept to watch the fixes above. | Diagnostics |
| DogPilot items in BluePilot > lat. tuning (comma 4) | A camera-offset slider, the camera offset by speed, curve-centering strength and wide-lane cap, a tight-curve boost, a mid-speed factor, the curve look-ahead, the offset fade in curves, the exit gain hold and live steer delay, for A/B drives. | Tooling |

Removed after testing (see git history): low-speed curve anticipation (`DogPilotLowSpeedLead`), curve-centering
early mode (`DogPilotCurveEarly`), highway plan smoothing (`DogPilotPlanSmooth`; it reduced and delayed small
corrections and caused a slow ~8 s weave on the road) and give room (`DogPilotGiveRoom`; the blind-spot sensors
report too late in an overtake).

Settings-only experiments (BluePilot menu values) are tracked in the owner's DogPilot project,
not here.

## Base

Upstream: `BluePilotDev/bluepilot` tag `v7.1.0` (`259b03af6fe1d3179155126ab17dc5bdd419c28f`, AGNOS 19.9), with
`opendbc_repo` at ford-op/opendbc `dfe05a75a` and its nested `opendbc/bluepilot_lateral` at
BluePilotDev/bluepilot-lateral `fc63ddac0` (v0.2.4).

The angle-mode changes live in the lateral library (`opendbc/bluepilot_lateral`, branch `dogpilot-71`): the code in
`core/lateral_angle_ext.py`, the four settings in `params/manifest.py`, and their tests in `tests/test_dogpilot_*.py`
(adapter: `tests/dogpilot_harness.py`).

Ported from the 7.0-based `dogpilot` branch (base `bp-dev` `d27bc20a7`). Not carried over because 7.1 already has
them: the fixed-delay fix in `sunnypilot/livedelay/helpers.py` (sunnypilot#1906) and the path-angle wrap (the library's own
clamp; its ±0.5 is widened back to the full left range above).
