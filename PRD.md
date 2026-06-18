# Product Requirements Document

**Project:** Wood Plank Detector
**Version:** 0.1
**Status:** Draft
**Date:** 2026-06-17

---

## 1. Problem Statement

> Salvageable wood planks on a worktable need to be located and measured so a robot arm can pick them up without manual coordinate entry.

---

## 2. Solution Overview

> A webcam + ArUco marker pipeline captures the worktable, detects planks via a Roboflow model, measures each plank in mm, and exports robot-ready XYZ + angle coordinates to CSV for downstream Grasshopper / robot control.

---

## 3. Core Features

- [x] ArUco-based perspective warp to mm workspace
- [x] Roboflow inference for plank detection
- [x] minAreaRect measurement (length, width, angle)
- [x] Workspace-to-robot homography transform
- [x] CSV export with robot pick-up coordinates
- [ ] Live overlay of detected planks on captured frame
- [ ] Multi-frame averaging to reduce detection noise
- [ ] Grasshopper script that reads CSV and drives robot

---

## 4. Out of Scope (v1)

- [ ] 3D height sensing (Z is fixed constant)
- [ ] Plank species / material classification
- [ ] Web dashboard for results

---

## 5. Open Questions

- [ ] What camera index should be default (currently hardcoded to `1`)?
- [ ] Should CSV be appended per session or overwritten each capture?
- [ ] Grasshopper file naming convention for shared contributions?
