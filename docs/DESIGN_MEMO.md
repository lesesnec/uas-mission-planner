# Design Memo: Multi-Aircraft Search Planner

Author: Christiane Lesesne · December 2026

## 1. Problem

Operators need search plans for up to three drones over a 400 km² ocean area, and they need them fast. A plan is only useful if every aircraft can actually fly it. It has to get home with an energy reserve, stay clear of no-fly zones (a firing range, a wind farm and a port control zone), and not go out of radio contact for too long. This repo is the Mission Planning function from the system design in [`sar-uas-mbse`](https://github.com/lesesnec/sar-uas-mbse). It verifies requirements SYS-MP-001 to SYS-MP-008 and exports plans in the ICD-002 interface format that the autonomy software flies.

## 2. Key decisions

- **Split the area by equal area, not by equal strips.** The area is divided by bisection so each aircraft gets the same amount of ocean. That keeps workloads, and therefore energy use, balanced.
- **Search the lane angle, then check every constraint.** For each aircraft the planner tries 13 lane angles. It keeps the lowest-energy plan that meets *all* the requirements, not just the one that looks best on a single metric.
- **Plan the radio silence instead of avoiding it.** When legs must go beyond the 50 km link range, the planner splits them at the range circle. It declares each planned link-loss window (600 s maximum) in the plan, so the aircraft and operator know in advance.
- **Model wind.** Energy is computed with the wind triangle (ground speed, not airspeed). The prediction is within 5 % of what the autonomy simulator actually uses, and the measured error is 1.3 %.
- **Enforce a strict interface.** Every exported plan is validated against a JSON Schema for ICD-002 v1.1, so the planner can't send the aircraft something it can't parse.

## 3. Alternatives rejected

- **A fixed lane direction.** It is simpler and gives almost the same distance and coverage. Experiment 1 below shows why it is unsafe.
- **Keep every leg inside radio range.** This was option A in change proposal CP-001. It is simple, but about 4 % of the search area would never be searched.
- **Use one aircraft as a radio relay.** This was option C. It keeps full contact but gives up a third of the search capacity.

## 4. What I tested and found

- **Turning off the angle search (Experiment 1).** I added `orientation_step_deg: 0` to `scenarios/coastal_a.yaml`, so the planner only uses the default lane angle. Before the change, TERN-3 was ACCEPTED at 90°, with a longest planned link gap of 226 s. After it, TERN-3 was REJECTED: `planned link-loss window of 2668 s exceeds 600 s limit (SYS-MP-005)`. The rejected plan was slightly *better* on distance (355 km vs 359 km), but its lanes ran straight out of radio range, so the aircraft would have been silent for about 44 minutes. This is why every candidate is checked against every requirement.
- **Trade study.** A Monte Carlo study (fleet size × lane spacing, 2000 random survivor positions each) showed that the coverage requirement alone is misleading. The baseline (3 aircraft, spacing 0.8) covers 99.9 % of the area but finds only 56 % of survivors within 2 hours. Widening the spacing to 1.0 raises that to 62 % at no cost. One aircraft can't cover 400 km² with acceptable coverage at all. I raised this as change proposal CP-005.
- **Verification.** 26 automated tests, each tagged with the requirement it verifies, produce the evidence file that closes SYS-MP-001 to SYS-MP-008 in the traceability matrix.

## 5. What I'd do next

- Optimize for time-to-detect directly (search the most likely areas first), once CP-005 sets a target.
- Replan in flight when wind or no-fly zones change, instead of planning only before launch.
