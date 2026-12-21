# Tilt-Rotor VTOL UAV Hover-to-Cruise Transition Control

A modular **MATLAB** framework for modeling and controlling a **tilt-rotor Vertical Take-Off and Landing (VTOL) UAV** during the critical **hover-to-forward-cruise transition corridor**.

---

## 1. Technical Overview

A tilt-rotor VTOL transitions from rotor-borne hover ($\alpha = 0^\circ$) to wing-borne fixed-wing cruise ($\alpha = 90^\circ$). During transition, aerodynamic wing lift $L(V)$ grows quadratically with airspeed while vertical rotor thrust decreases smoothly. This repository implements a **smooth tilt-angle scheduler** and **altitude-hold + airspeed-tracking controller** across the full corridor.

---

## 2. Module & I/O Specification

| Module | File | Method / Formulation | Inputs (`in`) | Outputs (`out`) |
| :--- | :--- | :--- | :--- | :--- |
| **Transition Scheduler** | `src/vtol_scheduler.m` | Smooth cosine tilt profile $\alpha(t) \in [0, \pi/2]$ | Time $t$, transition $[t_1, t_2]$ | Tilt angle $\alpha$ (rad) |
| **VTOL Dynamics** | `src/vtol_transition_dynamics.m` | Rotor thrust projection + wing lift/drag | State $[V, z, v_z]^T$, thrust $T$, $\alpha$ | Derivative $[\dot{V}, \dot{z}, \dot{v}_z]^T$ |
| **Transition Demo** | `scripts/run_vtol_transition.m` | Hover $\to$ Transition $\to$ Cruise flight | — | Airspeed, altitude & tilt plots |

---

## 3. Run Command (MATLAB)

```matlab
run('scripts/run_vtol_transition.m')
```

## License
MIT License — **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam)).
