# HMI study for the browser demo (23 Dec 2026)

What the page has to show, to whom, and why it looks the way it does. No user tests yet: the findings come from guidelines, published studies and a review of the Flux page. The five-person check at the end is still to do.

## Who uses it
| Who | Situation | Must be able to | Fails if |
|---|---|---|---|
| Visitor, often a recruiter | phone, one hand, under a minute | say what the robots do, and that they drive on their own | they see a 3D toy and leave |
| Robotics engineer | laptop, five minutes, sceptical | see what the robot perceives and plans, how far off it is, and what is simulated | they find a claim that isn't true |
| Owner in an interview | shared screen, talking | jump to docking, picking or a detour within 2 seconds, and pause there | they have to scrub around for it |
| Operator (a role *inside* the demo) | on the hall floor, busy | know what each robot does, whether it needs help, whether it is safe to walk up to | the screen shouts all the time |

## Findings, and what the page does about them
| Finding | Decision |
|---|---|
| People need three things from an autonomous system: what it does now, why, and what comes next (Endsley's situation awareness; Chen's SAT model builds on it) | **Now** is one sentence per robot. **Why** is in the windows. **Next** is drawn on the floor: the planned path, ending at the goal |
| More transparency is not always better; in some studies it made operators worse (SAT review) | A small set of windows open at the start, none on a phone. The rest is one tap away |
| With one interface per robot, operators lose the overall picture (ICCP 2015, AGV fleets) | One operator's screen for both robots and all boxes. Choosing a robot switches every window to that robot |
| Calm grey for normal, colour only for what needs attention (ISA-101, high-performance HMI) | Grey interface. "Driving" is normal, so it is grey. Amber: waiting or planning again. Red: fault |
| Red means danger and green safe (IEC 60073), and the robots' own lights use red for "moving, keep clear" | A visitor would read a red light as a fault. So the light is always shown with words: "Keep clear", "Safe to approach". Never colour alone |
| Showing where a robot is going makes people trust it more and cross its way faster (AMR study, 2024) | Path on the floor in the robot's own colour, visible in the 3D view and on the map |
| A plain time slider hides the interesting ten seconds in minutes of driving (review of Flux) | The timeline is cut into named steps. Tap one to jump. Driving runs fast, handling and docking slow down by themselves |
| Flux's free camera makes the visitor do the filming | Camera follows the action by itself. Touching the view hands control to the visitor; one button gives it back |
| Flux starts by playing; the visitor only watches | The visitor is the operator: they press "Empty the delivery" or "Mingle". It starts by itself after a few seconds |
| Free windows can't be dragged with a thumb | Phone: scene on top, one sheet with tabs below. Computer: windows as in Flux (drag, minimise, double-click to reset) |

## Three levels (as in ISA-101)
1. **Hall:** 3D view, one sentence per robot, timeline. Enough for the one-minute visitor.
2. **Robot:** the four windows: operator's screen, visual SLAM, path planning, ROS control.
3. **Background:** the i button: how it works, what is recorded, what is simulated, what does not work yet.

## Colour
| Meaning | Colour |
|---|---|
| Zing / Ming / Mingle (path, badge) | orange `#d9480f` / blue `#1660c4` / plum `#8f1d6e`, always with the name or letter (checked for colour blindness; violet was too close to the blue) |
| Needs attention / fault | amber / red, always with an icon or word |
| Robot light: safe to approach / keep clear | green / red, always with the words |
| Everything else | greys |

## Honesty rules
- The position error comes from the simulator's truth. The page says that the robot never sees it.
- Anything a script moves (people, operator, conveyor) is named in the i window.
- A window shows only what was recorded at that moment. Nothing is made up to fill a gap: it says "nothing yet".

## Limits to keep
Touch targets 44 px; text contrast 4.5:1; works without sound, without hover and with "reduced motion"; first picture within 3 s and under 6 MB on a phone; 30 frames a second on a mid-range phone.

## Check with five people before it goes online
Give them the link, say nothing, and ask after one minute: *What do the robots do? Who decides the way? Is that Zing allowed to be touched now? Show me where they lock together.* Four of five right on each, or change the page.

## Sources
- Endsley's levels and SAT: Chen et al., [ARL-TR-6905](https://apps.dtic.mil/sti/pdfs/ADA600351.pdf), [2018 review](https://stars.library.ucf.edu/scopus2015/9247)
- AGV fleets, one interface per robot: [ICCP 2015](https://iris.unimore.it/retrieve/e31e124c-8d37-987f-e053-3705fe0a095a/ICCP15_hmi.pdf)
- Robots showing their intent at a warehouse crossing: [2024 study](https://www.pubmed.gov/38350296/)
- Grey first: [ISA, The High Performance HMI](https://blog.isa.org/the-high-performance-hmi)
- Colour meanings: [IEC 60073](https://webstore.iec.ch/publication/587); read through [a supplier's summary](https://viox.com/iec-60073-color-code-push-button-indicator/), not the standard itself

These were read as search summaries, not in full; check the papers before quoting numbers.
