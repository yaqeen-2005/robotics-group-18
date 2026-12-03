# Station discovery, docking and transport validation

This note records the work on the station-discovery and camera-integration branch for the personal contribution report. See the [Webots Operator Guide](OPERATOR_GUIDE.md) for key bindings and commands.

## Implementation and fixes

| Issue or requirement | Change | Verification |
| --- | --- | --- |
| The existing automatic dispatch already had configured station coordinates. | Added an operator workflow that builds a LiDAR and odometry survey, observes station marker pairs, and transforms camera-relative measurements into map poses. The operator planner uses the observed coordinates. The simulator still confirms pickup and seating. | Discovered P01 and D03 in `compact_evaluation` and P01 and D01 in `demo_spill`, then dispatched real Webots deliveries using those IDs. |
| A low camera lost the original high marker pair when the pallet or cargo blocked the line of sight. | Mounted the docking camera below the pallet deck and added lower marker pairs at the nine delivery worlds' stations. The upper pair supplies coarse approach information and the lower pair is required for final docking. The RGB person camera and YOLO are separate. | Completed standard, wide, long and tall fragile docking trials. In those instrumented trials, the camera housing kept roughly 4 cm of minimum vertical clearance and no housing-to-pallet contact was recorded. |
| The robot sometimes kept turning outside P01 and timed out. | Added an approach alignment step for operator pickup before switching to final visual servoing. | The failed visible `demo_spill` operator case completed after the fix, followed by a `compact_evaluation` regression. |
| Small map and pose errors made the support rails look like ordinary obstacles when reversing out of P01. | Used the recently observed marker pair to express nearby range points in the dock frame. Retained the smaller chassis envelope on the support rails and full clearance checks elsewhere. | Two operator `compact_evaluation` deliveries completed after the fix, including an order reassigned from P02 to D03. |
| Parking could finish with a skewed heading, or switch repeatedly between moving and turning near the target. | Added a return leg for operator transport and required the stored start heading before declaring completion. Kept the position decision through small pose corrections, with a separate threshold for reopening position adjustment. | Verified return and heading on `demo_spill` in both modes. The parking regressions in `demo_handling` and `final_warehouse` completed after the fix. |
| Reported spills affected planning but were invisible in the live map viewer. | Saved reported spill rectangles alongside the occupancy evidence. Added a separate orange Spills layer that updates as reports change. Added map commands for targeted surveys, transport, and bounded doorway waits. | Observed the reported spill in the live map and tested layer refresh, removal and command copying. Verified a timed wait and continuation of the same order in Webots. The click-to-mark door command also has a regression test for proximity and one-time waiting. |
| The clearance demo routed smaller pallets through BULK because the measured gap in the occupancy grid was too narrow. | Adjusted and relabelled the STANDARD and BULK openings to 2.34 m and 2.68 m. The reserve remains 3.20 m. | Standard and heavy pallets used STANDARD. Wide and long pallets used BULK. A planning-envelope test checks that the fixed maximum-envelope comparator still requires RESERVE. |
| In `demo_traffic` seed 18001 a raised forklift tine contacted the carried pallet, which subsequently lost support. | Increased the simulated forklift's early-yield margin in that scenario. | Both seeds completed two deliveries after the change with zero recorded robot or pallet contacts. |
| The spill demo originally issued one order. Parallel smoke tests could also choose the same output folder. | Staged two successive standard pallets in the spill demo, and made the smoke runner allocate unique private directories. | Both B runs completed two deliveries, preserved the first pallet through recovery and stayed dry on the second route. The M-to-T session completed two deliveries after finding the spill during its empty survey. |

## Webots test coverage

B is the automatic mode. The selected acceptance run for each seed completed two distinct deliveries and both returns to parking. The observer recorded **0 robot contacts and 0 pallet contacts in all 18 accepted B runs**. Times are simulator seconds. The second clearance run staged wide and long pallets in its private trial copy so the wider route was exercised. The initial short maze trials delivered both orders but ended during the last return. Both replacement runs allowed sufficient time to complete parking.

| World | B seed 18000 | B seed 18001 |
| --- | ---: | ---: |
| `compact_control` | 399.808 s | 542.016 s |
| `compact_evaluation` | 626.688 s | 479.552 s |
| `demo_clearance` | 477.888 s | 463.872 s |
| `demo_gate` | 352.704 s | 352.704 s |
| `demo_handling` | 794.112 s | 794.112 s |
| `demo_maze` | 755.264 s | 755.264 s |
| `demo_spill` | 409.728 s | 409.728 s |
| `demo_traffic` | 570.880 s | 769.536 s |
| `final_warehouse` | 772.800 s | 853.440 s |

M-to-T was exercised in Webots on `compact_evaluation` and `demo_spill`. Compact covered marker discovery, targeted survey, `A to A`, order reassignment and a timed wait. The `demo_spill` operator round completed two distinct P01-to-D01 orders in the same session, in 552.448 simulated seconds, with both returns and zero recorded contacts. The automatic observer's loaded spill recovery rule does not apply to that operator round because the spill was discovered and recovered from during the empty survey.

The focused code suite passed 45 tests and 19 subtests. The nine-world matrix covers B. The operator scenarios were exercised on the two worlds above. Webots Recognition provides simulated marker identity and relative measurements, while human detection uses YOLO on simulated RGB images.
