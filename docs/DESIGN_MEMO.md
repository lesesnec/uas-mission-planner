### Design Memo: Search Planning for a Multi-Aircraft SAR Fleet

**Author:** Christiane Lesesne<br>
**Date:** December 2026<br>
**Repository:** uas-mission-planner (Mission Planning function)

#### 1. Problem

Before a search can start, someone has to decide which drone covers which part of the ocean and what path each one flies. For a 400 km² area and up to three aircraft, that plan needs to be ready in seconds, and it has to be flyable. Each aircraft must get home with an energy reserve, stay clear of restricted airspace (in the reference scenario, a firing range, a wind farm and a port control zone), and not spend too long out of radio contact.

This repository implements the Mission Planning function from the system design in [sar-uas-mbse](https://github.com/lesesnec/sar-uas-mbse). It verifies requirements SYS-MP-001 through SYS-MP-008. It exports plans in the ICD-002 interface format that the autonomy software reads and flies.

#### 2. Key decisions

The planner divides the search area so that each aircraft gets an equal share of searchable ocean, rather than an equal-width strip. Equal areas keep the workload, and therefore the energy use, balanced across the fleet. Within each share, the aircraft flies parallel lanes, and the planner tries 13 different lane angles. It keeps the lowest-energy option that passes every requirement check, not just the one that looks best on a single number.

Radio range was the hardest constraint. Part of the reference area lies beyond the 50 km link range, and avoiding it entirely would leave ocean unsearched. Instead, the planner splits any leg that crosses the range boundary and records each expected loss of contact in the plan, with a ten-minute limit on each one. The aircraft and the operator then know ahead of time which silences are planned and which ones signal a real problem.

Energy estimates account for wind, because a headwind leg costs far more than the same leg downwind. The prediction is held to within 5 percent of what the autonomy simulator actually uses, and it currently comes in at 1.3 percent. Every exported plan is also validated against a JSON Schema for the interface, so the planner can never hand the aircraft something it can't read.

#### 3. Alternatives considered

A fixed lane direction would have been simpler and gives nearly the same distance and coverage. The experiment in the next section shows why I didn't rely on it. For the radio-range problem, I considered two other options. Keeping every leg inside range was the simplest, but it would have left about 4 percent of the area unsearched. Using one aircraft as a radio relay would have kept everyone in contact, but at the cost of a third of the fleet's search capacity. Planned, time-limited silences preserved full coverage while keeping the operator informed.

#### 4. What I tested and found

To see what the angle search was really buying, I turned it off by setting `orientation_step_deg: 0` in the reference scenario. With the search on, the third aircraft's plan was accepted with lanes at 90 degrees, and its longest planned silence was 226 seconds. With the search off, the same aircraft got a plan that was slightly shorter (355 km instead of 359 km), but its lanes ran straight out past radio range. The longest silence grew to 2,668 seconds, about 44 minutes, and the planner rejected the plan for breaking the 600-second limit. A plan can look better on one metric and still be unsafe, which is why every candidate is checked against every requirement.

I also ran a Monte Carlo trade study across fleet size and lane spacing, placing 2,000 simulated survivors at random for each configuration. It showed that the coverage requirement alone is misleading. The baseline design covers 99.9 percent of the area but finds only 56 percent of survivors within two hours. Widening the lane spacing slightly raises that to 62 percent at no extra cost, and a single aircraft can't cover the full area acceptably at any spacing. I raised this as change proposal CP-005 in the systems baseline. Throughout, 26 automated tests tagged with requirement IDs produce the evidence that closes the planning requirements in the traceability matrix.

#### 5. Next steps

Once CP-005 sets a time-to-detect target, I would change the planner to optimize for that directly, searching the most probable areas first. I would also add in-flight replanning so the fleet can adapt when the wind shifts or a new no-fly zone appears, rather than planning only before launch.
