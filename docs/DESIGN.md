---
name: Battery Hotswap
description: The team's engineering pad. Green quad-ruled paper, graphite ink, blue-pencil robot drawings, footage taped in as prints.
colors:
  paper: "#dde8d3"
  paper-hi: "#e8efe1"
  rule: "#c9d9bf"
  rule-major: "#b6caa9"
  ink: "#1f2b23"
  ink-2: "#3f5045"
  pencil: "#1f4fa0"
  margin-red: "#cf4a3f"
  charged: "#2fae66"
  dead: "#d8443c"
  dead-ink: "#8f2a24"
  frame-x: "#d8443c"
  frame-y: "#2fae66"
  frame-z: "#2c62c9"
  print: "#f5f6f0"
  cell-head: "#d3e0c8"
typography:
  display:
    fontFamily: Barlow Condensed
    fontWeight: 700
    fontSize: clamp(3rem, 6.2vw, 5.6rem)
    lineHeight: 0.92
    textTransform: uppercase
  sheet-title:
    fontFamily: Barlow Condensed
    fontWeight: 700
    fontSize: 1.9rem
    textTransform: uppercase
  heading:
    fontFamily: Barlow Condensed
    fontWeight: 700
    fontSize: 1.65rem
    textTransform: uppercase
  field-label:
    fontFamily: Barlow Condensed
    fontWeight: 400
    fontSize: 0.8rem
    letterSpacing: 0.1em
    textTransform: uppercase
  body:
    fontFamily: Source Sans 3
    fontWeight: 400
    fontSize: 1.125rem
    lineHeight: 1.6
rounded:
  none: 0px
spacing:
  gutter: clamp(1.25rem, 4vw, 3rem)
  sheet-top: 3.5rem
  heading-above: 3rem
components:
  stamp-primary:
    backgroundColor: "{colors.ink}"
    textColor: "{colors.paper-hi}"
    typography: "{typography.heading}"
    padding: 0.55rem 1.1rem
  stamp-primary-hover:
    backgroundColor: "{colors.pencil}"
    textColor: "#ffffff"
  header-block:
    backgroundColor: "{colors.paper-hi}"
    textColor: "{colors.ink}"
---

# Design System: Battery Hotswap

## Overview
The site is the team's engineering computation pad, sheets 01 to 07. Every section is a sheet with a printed header block (Team, Title, Subsystem, Sheet). The robots are drawn on the pad in blue pencil as kinematic sketches. Footage and renders are taped-in prints. It avoids both the dark neon robotics hero and the white startup template.

## Colors
### Primary
Ink on green paper. Pencil blue is for drawings, callouts and links only.
### Named Rules
- **Pack state:** `charged` green and `dead` red are only for battery state (packs, the handshake strip).
- **Frame triads:** coordinate axes use x `frame-x`, y `frame-y`, z `frame-z`, never for decoration.
- **Margin rule:** one fixed red margin line at the left; nothing else uses `margin-red`.
- Unlit states and secondary text tint from the green paper (`ink-2`, #47603f), never neutral gray.

## Typography
Barlow Condensed is the drafting lettering: always uppercase, for titles, field labels, callouts, stamps and table heads. Source Sans 3 is for reading text (68ch measure). Both are self-hosted in `assets/fonts`. Math uses a serif math face in pencil blue.
### Hierarchy
Display (cover only) > sheet title in the header block > section heading > sub-heading (ink-2) > body.

## Layout
Each sheet has a header block, then content in an asymmetric two-column split (1.05fr / 1fr, flipped on alternate sheets). It collapses to one column under 960px. Sheets are separated by a dashed rule. Content stays right of the margin rule. On phones the cover puts headline and actions before the clip.

## Elevation & Depth
Flat paper. Only prints lift: a soft offset shadow plus two translucent tape strips, rotated about 1 degree. No other shadows.

## Shapes
Square corners and ruled borders (2px ink) everywhere. Dashed borders mean "not yet" (unlit states, TO ADD notes).

## Components
- **Header block:** 4-cell ruled grid. The title cell holds the h2 with no label above it.
- **Stamp:** a bordered uppercase action. Primary is filled ink; hover turns pencil blue.
- **Print:** an off-white photo print with a caption, tape and a slight tilt.
- **Drawing:** inline SVG in blue pencil with drafting labels, joint circles, a toothed gear ring at the joints, and frame triads. Captions say "sketch, not to scale".
- **Handshake strip:** seven states on the lane rule. The TurtleBot glyph drives to the lit state; TurtleBot states light red, arm states green. Static under reduced motion.
- **Ruled tables:** for parts, packages, Given/Find/Solution, team and references.
- **TO ADD note:** red dashed box on pale yellow, for missing content only.

## Do's and Don'ts
- Do draw robots and hardware as pencil line diagrams; gears only as detail on joints.
- Do mark every missing fact as TO ADD instead of inventing numbers.
- Don't add labels or eyebrows above headings.
- Don't use monospace except for code names.
- Don't use rounded cards, gradients, or glow.
