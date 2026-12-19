# Product

<!-- impeccable:product-schema 1 -->

## Platform

web

## Users
Primary: recruiters and interviewers skimming a team member's portfolio, often during or before a job interview; they decide in seconds whether the project is impressive and real. Secondary: EECS 106A course staff grading the final report against its seven required sections (Introduction, Design, Implementation, Results, Conclusion, Team, Additional materials).

## Product Purpose
The final-report website for "Pick and Place Battery Hotswap", EECS 106A (Fall 2026) Team 35 project. It shows that a UR7e arm swaps a TurtleBot3's battery pack while the TurtleBot keeps driving, explains how, and proves it works. Success: a recruiter understands the feat and believes it within one viewport; a grader finds every required section complete.

## Positioning
The handoff happens on a moving robot: the arm tracks the TurtleBot by one ArUco tag and visually servos (lab 7 workspace PID, with the TurtleBot's known 3.5 cm/s as a feedforward) to place a charged pack and pull the dead one, with no stop. A stop-and-swap mode also works. Most class pick-and-place projects pick from a static table.

## Operating Context
Hosted on GitHub Pages (repo NathanJim17/battery-hotswap, static HTML/CSS, no build step), linked from resumes and submitted to Gradescope. Code lives in the public repo NathanJim17/106a-final-proj (ROS 2 Humble packages battery_swap, amr, sorter_sim, planning, perception, ros2_aruco). A MuJoCo sim mirrors the lab setup.

## Capabilities and Constraints
- Hardware: UR7e, Robotiq Hand-E gripper, wrist Intel RealSense, TurtleBot3 Burger with its own Intel RealSense, 3D-printed two-pocket battery plate (133 x 150.5 mm), 3D-printed dummy packs (101.6 x 31.75 x 31.75 mm), charging rack, ArUco tag DICT_5X5_250 id 2.
- Handshake states: REQUEST, READY, ARRIVING, SWAPPING, CLEAR, DONE (plus STOPPED in stop mode, FAILED on a miss).
- Packs are dummies and the battery is virtual (drains with time and distance, refills on DONE).
- Confirmed results: the full pipeline works end to end on the real robots; moving mode swaps both packs while the TurtleBot drives past at 3.5 cm/s; stop-and-swap also works.
- Undecided / not yet measured: success rates, time per swap. Do not invent numbers.
- The page must keep all seven required report sections.

## Brand Commitments
- Name: "Pick and Place Battery Hotswap". Team 35: Nicole Chu, Nathan Jimenez, Anit Padalkar, Aditya Pawar.
- A hand-drawn apple mascot (the TurtleBot is named "Apple") appears in the slides and the dashboard GUI. On the site: small touches only, never a theme.
- Pack color meaning, used in slides, sim and GUI: green = charged, red = dead/low.

## Evidence on Hand
- Sim still: assets/img/sim_scene.png. CAD renders: assets/img/plate.png, battery.png, plate_with_packs.png.
- Mascot: assets/img/m_walk.gif (more in the code repo: m_low.gif, m_party.gif).
- Real robots (from the team's phone clips): assets/video/moving_swap_overhead_2x.mp4, moving_swap_closeup.mp4; stills key_*.jpg, hw_*.jpg, build_plate_fitting.jpg. Live demo on YouTube (TeL2dlZTN6s, 39:23).
- Stop-and-swap is cut from the site (the team's call): show only the moving swap.
- No trial counts or success rates were recorded: do not fabricate them. Timings on the site come from the videos.

## Product Principles
1. Prove, don't claim: show the moving handoff happening before explaining it.
2. Every claim traces to the real system; unmeasured numbers stay marked as missing.
3. A recruiter gets it in one viewport; a grader finds every required section.
4. Credit the whole team.
