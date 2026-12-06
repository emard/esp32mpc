# ESP32 MPC Model Prediction Control

Example code for Model Prediction Control
of a heater with second order parameters
that have linear dependence on process y value.

Process x value is time in minutes.

Model shows very good precision, stability and
tolerance when MPC parameters are guessed
and slightly different than simulated "real"
plant parameters.

Code plots process y value, target y value,
difference between process and target y
and the heater power.

When matplotlib is removed code works on
esp32s3 micropython at a rate of 1 step every
6 seconds which is acceptable for real time
control.

Code is only tested "dry" as a simulation.
It has not yet been tested on any real plant.
# esp32mpc
