# Furuta pendulum

Ain Shams University, MCT411 Hybrid Control Systems, Team 4.

A geared motor rotates an arm carrying a free pendulum. A Stateflow supervisor switches from energy-based swing-up to LQR, pole placement or PID balance. The MATLAB dashboard renders the two joint angles on the CAD assembly.

## Offline demonstration

Use MATLAB R2023a with Simulink and the project's Simscape Multibody, Stateflow and Control System Toolbox dependencies. Set the current folder to the repository root. Keep the CAD directory names unchanged.

~~~matlab
Run_Furuta('demo')  % Numerical model
Run_Furuta('cad')   % Replay the earlier four-second PID trace
~~~

Run one command at a time. The dashboard launcher does not flash a board. The tuning script can update running models and save gains. Review its settings before use.

## Project map

- Model/Furuta_Hold_Sim_3Ctrl.slx contains the three-controller simulation.
- Model/Furuta_Hold_PID_ESP32.slx is the 500 Hz ESP32 target. The unwrapped arm has no automatic travel cutoff.
- Model/Furuta_Hold_PID.slx is the CAD simulation. Separate 2021 exports are included where available.
- Tune_Furuta_Controllers.m contains the gain design and stability checks.
- The seven STEP parts and Furuta_STEP_meshes.mat provide the geometry used by the digital twin.
- Simscape_PID_15deg.csv records a separate speed-feedback PID test.

## Evidence and estimates

Results/report_traces.mat contains the simulation histories. Load sw_data for the hanging start, tb_data for the 15 degree release with a torque pulse and ol_data for open loop. The historical summary in report_metrics.json uses its original analysis windows. The accompanying report recomputes the two full hardware holds from the raw CSV.

Results/autozero_20261219_202842_458.csv is an earlier hardware recording attributed to LQR by the team. The two holds are part of one run. The team reported partial success with PID and similar performance from pole placement and LQR.

The three estimate CSVs are model outputs only. Reproduce them with Python 3 and NumPy by running python Results/estimate_response.py. The nonlinear model uses a 15 degree release from rest, 2 ms controller updates and 0.5 ms integration steps. It stops at 3.9 s, before the disturbance, or upon leaving the balance region. Columns give time in seconds, tilt in degrees, arm angle in degrees and signed PWM-equivalent volts.
